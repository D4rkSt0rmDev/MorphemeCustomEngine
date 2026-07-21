#include "GetUpController.h"

#include "EphCharacterSystem.h"

#include "epinephrine/rig/RigPhysX.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Vector3.h"

#include "PxPhysicsAPI.h"

#include <cstdio>
#include <cstdlib>

namespace CustomEngine
{

namespace
{

// Joint indices in RigPhysXDef order (epinephrine/src/rig/RigPhysX.cpp,
// RigPhysXDef::RigPhysXDef): joint j connects part (j+1) to its parent, so joint index = part
// index - 1 for every non-root part. Part order there: 0 Hips, 1 Spine, 2 Spine1, 3 Spine2,
// 4 Head, 5-8 left arm, 9-12 right arm, 13-15 left leg, 16-18 right leg.
enum JointIndex
{
  kJointSpine = 0,
  kJointSpine1 = 1,
  kJointSpine2 = 2,
  kJointLeftUpLeg = 12,
  kJointLeftLeg = 13,
  kJointRightUpLeg = 15,
  kJointRightLeg = 16,
};

const int kPelvisPartIndex = 0;

// Pose targets: a single rotation about each joint's local X (twist) axis. RigPhysXDef's
// comment explains that for legs and spine (both built along the Y axis, unlike the arms) twist
// is the forward/back bend, not a rotation "along the limb". Signs were derived from the
// bind-pose geometry (feet point +Z, legs extend -Y, spine extends +Y): negative hip twist =
// thigh swings forward/up (flexion), positive knee twist = shin folds backward under the thigh
// (flexion), positive spine twist = chest curls forward (flexion). All kept a little inside the
// authored hard limits (hip [-1.60, 0.50], knee [-0.05, 2.20], spine [-0.30, 0.30] each, see
// RigPhysXDef::RigPhysXDef) to avoid the drive fighting the limit and jittering.
const float kHipFlexAngle = -1.25f;
const float kKneeFlexAngle = 1.85f;
const float kSpineCurlAngle = 0.26f;

// Drive strength: the same critical-damped-spring conversion LimbControl::reinit uses
// (strength = stiffness^2, damping = 2 * dampingRatio * stiffness - see LimbControl.cpp), with a
// stiffness a little above the network's normal standing value (16, see
// MyNetwork.cpp::data.normalStiffness) since get-up has to move limbs decisively against gravity
// from awkward, high-leverage configurations.
const float kGetUpStiffness = 22.0f;
const float kGetUpDampingRatio = 1.0f; // critical damping: no overshoot/oscillation

// Pelvis "upright assist": a continuous angular acceleration (PxForceMode::eACCELERATION, so it
// is independent of the pelvis part's own - fairly small - moment of inertia) nudging the
// pelvis's local up axis toward world up while get-up is driving. This is the same kind of
// simplification the reference calls a "cheat torque" (see FreeFallManagement.h's dropped
// wrench-impulse deviation note, and PROGRESO.md) - without it there is no reliable way to roll
// off the back/side using joint drives alone, since none of the tucked joints touch the ground
// directly. A kinematic-pelvis version of this roll (puppeting the pelvis pose directly instead
// of using a torque) was tried and reliably crashed inside PhysX's
// Scb::Body::setKinematicTarget/BodySim::calculateKinematicVelocity, so this stays dynamics-only.
const float kUprightAccelKp = 45.0f; // rad/s^2 per rad of (sin-weighted) axis error
const float kUprightAccelKd = 13.0f; // rad/s^2 per rad/s of pelvis angular velocity

// Ground friction on every part is temporarily reduced during Tuck (restored once Extend
// begins). Rolling from lying-flat onto the knees inherently needs some sliding contact
// (shoulders/hips dragging across the ground); at full authored friction the ragdoll was
// observed to lock into a stable resting orientation that the upright-assist alone could not
// turn it out of.
const float kTuckFrictionScale = 0.2f;

// Extend-phase lift assist: a direct vertical spring force on the pelvis towards standing
// height, alongside the leg/spine extension and the upright-assist torque. Without full
// contact-aware foot placement the leg-extend alone frequently has no solid ground reaction to
// push against (driving hips/knees to identity from a still-mostly-on-its-side pelvis just kicks
// the legs out without lifting anything), so this is what actually gets the pelvis back up to a
// height Balance can take over from - the joint drives still matter for ending up in a plausible
// standing pose once there.
//
// Known limitation (honest about scope here): from a starting orientation close to fully flat on
// the back, this dynamics-only roll does not reliably reach a fully upright pelvis before the
// lift kicks in, so a single attempt often only partially recovers (rises, tips, settles again)
// rather than reaching a clean stand on the first try. GetUpController retries automatically
// (Idle re-triggers whenever the character is still down and settled), so the character keeps
// visibly attempting recovery rather than lying there forever; getting a single attempt to
// reliably finish standing from any starting orientation would need proper contact-aware foot/
// hand placement (a substantially bigger feature) rather than just more tuning of this approach.
const float kLiftForceKp = 2500.0f; // N per m of (target - current) pelvis height
const float kLiftForceKd = 350.0f;  // N per m/s of pelvis vertical velocity (damping)

const float kFallenPelvisHeight = 0.55f; // below this and unbalanced => candidate for get-up
const float kStandPelvisHeight = 0.75f;  // above this during Extend => early success, hand off
const float kSettleLinSpeed = 0.45f;     // m/s
const float kSettleAngSpeed = 1.2f;      // rad/s
const float kSettleDuration = 0.4f;      // s the above must hold, while Idle, before triggering
// Tuck holds the crouch pose until the pelvis is upright enough for a leg-extend to actually push
// against the ground (dot(localUp, worldUp) past kTuckUprightDot) rather than kick out sideways -
// or until kTuckMaxDuration elapses regardless, so a stuck attempt still hands off to
// Extend/Cooldown instead of holding forever.
const float kTuckUprightDot = 0.55f; // ~56 degrees off vertical
const float kTuckMaxDuration = 2.5f; // s
const float kExtendDuration = 0.7f;  // s
const float kCooldownDuration = 1.0f; // s

void driveJoint(eph::RigPhysX& rig, int jointIndex, const eph::Quat& target)
{
  eph::RigJoint* joint = rig.getJoint((uint32_t)jointIndex);
  if (!joint)
    return;
  joint->setStrength(kGetUpStiffness * kGetUpStiffness);
  joint->setDamping(2.0f * kGetUpDampingRatio * kGetUpStiffness);
  joint->setTargetOrientation(target);
}

void setAllFriction(eph::RigPhysX& rig, float scale)
{
  for (uint32_t i = 0; i < rig.getNumParts(); ++i)
  {
    rig.scaleFrictionOnPart((int32_t)i, scale);
  }
}

} // namespace

//----------------------------------------------------------------------------------------------------------------------
void GetUpController::enterPhase(Phase phase)
{
  m_phase = phase;
  m_phaseTimer = 0.0f;
}

//----------------------------------------------------------------------------------------------------------------------
void GetUpController::update(float timeStep, EphCharacterSystem& character)
{
  eph::RigPhysX* rig = character.getRig();
  physx::PxRigidDynamic* pelvis = character.getPartActor((uint32_t)kPelvisPartIndex);
  if (!rig || !pelvis)
    return;

  const float pelvisHeight = character.getPelvisHeight();
  const bool debug = std::getenv("CE_DEBUG_GETUP") != nullptr;

  if (m_phase == Phase::Idle)
  {
    const physx::PxVec3 linVel = pelvis->getLinearVelocity();
    const physx::PxVec3 angVel = pelvis->getAngularVelocity();
    const bool fallen = pelvisHeight < kFallenPelvisHeight && character.balanceAmount() <= 0.0f;
    const bool settled = linVel.magnitude() < kSettleLinSpeed && angVel.magnitude() < kSettleAngSpeed;

    if (fallen && settled)
    {
      m_settleTimer += timeStep;
      if (m_settleTimer >= kSettleDuration)
      {
        m_settleTimer = 0.0f;
        enterPhase(Phase::Tuck);
        setAllFriction(*rig, kTuckFrictionScale);
        if (debug)
          std::printf("[GetUpDbg] triggered: pelvisY=%.2f\n", (double)pelvisHeight);
      }
    }
    else
    {
      m_settleTimer = 0.0f;
    }
    return;
  }

  if (m_phase == Phase::Cooldown)
  {
    m_phaseTimer += timeStep;
    if (m_phaseTimer >= kCooldownDuration)
      enterPhase(Phase::Idle);
    return;
  }

  // Tuck / Extend: drive hips, knees and spine towards this phase's target pose each frame.
  const bool tuck = (m_phase == Phase::Tuck);
  const eph::Quat hipTarget = tuck ? eph::Quat(eph::Vector3XAxis(), kHipFlexAngle) : eph::QuatIdentity();
  const eph::Quat kneeTarget = tuck ? eph::Quat(eph::Vector3XAxis(), kKneeFlexAngle) : eph::QuatIdentity();
  const eph::Quat spineTarget = tuck ? eph::Quat(eph::Vector3XAxis(), kSpineCurlAngle) : eph::QuatIdentity();

  driveJoint(*rig, kJointLeftUpLeg, hipTarget);
  driveJoint(*rig, kJointRightUpLeg, hipTarget);
  driveJoint(*rig, kJointLeftLeg, kneeTarget);
  driveJoint(*rig, kJointRightLeg, kneeTarget);
  driveJoint(*rig, kJointSpine, spineTarget);
  driveJoint(*rig, kJointSpine1, spineTarget);
  driveJoint(*rig, kJointSpine2, spineTarget);

  // Upright-assist: nudge the pelvis's local up axis towards world up.
  const physx::PxQuat pelvisQ = pelvis->getGlobalPose().q;
  const physx::PxVec3 localUp = pelvisQ.rotate(physx::PxVec3(0.0f, 1.0f, 0.0f));
  const physx::PxVec3 worldUp(0.0f, 1.0f, 0.0f);
  const float uprightDot = localUp.dot(worldUp);
  {
    const physx::PxVec3 errorAxis = localUp.cross(worldUp); // ~sin(angle) * rotation axis
    const physx::PxVec3 angVel = pelvis->getAngularVelocity();
    const physx::PxVec3 angAccel = errorAxis * kUprightAccelKp - angVel * kUprightAccelKd;
    pelvis->addTorque(angAccel, physx::PxForceMode::eACCELERATION);
  }

  // Extend-phase lift assist (see kLiftForceKp comment above).
  if (!tuck)
  {
    const float heightError = kStandPelvisHeight - pelvisHeight;
    const float velY = pelvis->getLinearVelocity().y;
    const float liftForce = kLiftForceKp * heightError - kLiftForceKd * velY;
    if (liftForce > 0.0f)
      pelvis->addForce(physx::PxVec3(0.0f, liftForce, 0.0f), physx::PxForceMode::eFORCE);
  }

  m_phaseTimer += timeStep;
  ++m_debugFrame;
  if (debug && (m_debugFrame % 6 == 0))
  {
    std::printf("[GetUpDbg] phase=%s t=%.2f pelvisY=%.2f balance=%.2f uprightDot=%.2f\n",
      tuck ? "Tuck" : "Extend", (double)m_phaseTimer, (double)pelvisHeight, (double)character.balanceAmount(),
      (double)uprightDot);
  }

  if (tuck)
  {
    if (uprightDot >= kTuckUprightDot || m_phaseTimer >= kTuckMaxDuration)
    {
      enterPhase(Phase::Extend);
      setAllFriction(*rig, 1.0f); // restore authored friction so the feet can grip and push
    }
  }
  else
  {
    if (pelvisHeight >= kStandPelvisHeight || m_phaseTimer >= kExtendDuration)
      enterPhase(Phase::Cooldown);
  }
}

} // namespace CustomEngine
