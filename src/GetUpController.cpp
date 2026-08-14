#include "GetUpController.h"

#include "EphCharacterSystem.h"

#include "epinephrine/HumanoidCharacterDef.h"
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

// The joints driven during Tuck/Extend (hips, knees and the 3 spine joints) plus the pelvis
// part are resolved from the character def's limb tables at first update, so this works for any
// rig the eph character was built on (the default 19-part rig or a retargeted one - see
// eph::createHumanoidCharacterDefFromRig): hips/knees are the leg limbs' chain joints 0/1, the
// spine curls are the spine limb's chain joints, and the pelvis is the spine limb's root part.
//
// Pose targets: a single rotation about each joint's local X (twist) axis. RigPhysXDef's
// comment explains that for legs and spine (both built along the Y axis, unlike the arms) twist
// is the forward/back bend, not a rotation "along the limb". Signs were derived from the
// default rig's bind-pose geometry (feet point +Z, legs extend -Y, spine extends +Y): negative
// hip twist = thigh swings forward/up (flexion), positive knee twist = shin folds backward
// under the thigh (flexion), positive spine twist = chest curls forward (flexion). Both rigs
// share that convention (identity part frames, twist about world X at the bind pose), so the
// *signs* below are rig-agnostic.
//
// The *magnitudes* are not: they used to be Fred's authored hard limits minus a margin, which on
// a retargeted rig asked for angles the joint cannot reach (AnimMan's .t3d knee flexes 60
// degrees, against Fred's 126) - the drive then just leans on the hard limit, jittering and
// wasting authority. Each target is now clamped into that rig's own live limits with
// kJointLimitMargin to spare (see clampToJointTwist), so the tuck is "as curled as this rig
// allows" on any rig.
const float kHipFlexAngle = -1.25f;
const float kKneeFlexAngle = 1.85f;
const float kSpineCurlAngle = 0.26f;
const float kJointLimitMargin = 0.10f; // rad kept clear of the hard limit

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
// Applied as a real torque scaled by each torso part's mass, not as an angular *acceleration* on
// the pelvis: eACCELERATION scales the torque by that one part's own moment of inertia (~0.15
// kg m^2 for the pelvis), so the old kUprightAccelKp=45 produced under 10 Nm - against roughly
// 100 Nm of gravity moment from a 40kg torso pitched forward over the knees. It lost every time
// (measured: uprightDot peaking at +0.09 and then sliding back to -0.5 every attempt).
const float kUprightTorquePerKg = 9.0f; // Nm per kg of torso, per unit of (sin-weighted) error
const float kUprightDampPerKg = 2.5f;   // Nm per kg per rad/s of that part's angular velocity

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
const float kTuckLiftScale = 0.45f; // fraction of the above applied during the tuck

// Heights are fractions of *this* character's own standing pelvis height, which the controller
// samples the first time it sees the character balanced (see m_standingPelvisHeight). The
// absolute numbers they replace were the default rig's, and on a shorter retargeted rig they
// meant the lift assist aimed below standing and gave up early. kDefaultStandingPelvisHeight is
// only used if the controller never saw the character upright (spawned already fallen).
const float kDefaultStandingPelvisHeight = 0.93f;
const float kFallenHeightFraction = 0.59f; // below this and unbalanced => candidate for get-up
const float kStandHeightFraction = 0.97f;  // lift assist target: just under standing
const float kHandOffHeightFraction = 0.82f; // reached during Extend => Balance can take it from here
const float kSettleLinSpeed = 0.45f;     // m/s
const float kSettleAngSpeed = 1.2f;      // rad/s
const float kSettleDuration = 0.4f;      // s the above must hold, while Idle, before triggering
// Tuck holds the crouch pose until the pelvis is upright enough for a leg-extend to actually push
// against the ground (dot(localUp, worldUp) past kTuckUprightDot) rather than kick out sideways -
// or until kTuckMaxDuration elapses regardless, so a stuck attempt still hands off to
// Extend/Cooldown instead of holding forever.
const float kTuckUprightDot = 0.55f; // ~56 degrees off vertical
const float kTuckMaxDuration = 1.4f; // s
const float kTuckDoneHeightFraction = 0.42f; // hips off the ground => knees are under the body
const float kRiseMaxDuration = 1.4f; // s
// Lunge: fractions of the tuck angles, so this scales with whatever range the rig's own limits
// allowed (a rig with a 60-degree knee gets a shallower lunge, which is the right answer).
const float kLungeFrontHipScale = 0.75f;  // hip stays flexed: thigh forward
const float kLungeFrontKneeScale = 0.35f; // knee opens: shin swings forward, foot plants
const float kLungeDuration = 0.6f;   // s
const float kExtendDuration = 2.5f;  // s - the drives have to carry the body all the way up
const float kCooldownDuration = 1.0f; // s

// Roll phase (see GetUpController.h): a knocked-down ragdoll settles supine far more often than
// not, and from flat on the back the upright assist is a sit-up about a horizontal axis - it has
// to lift the whole body's centre of mass and reliably stalls (measured: uprightDot pinned at
// -0.31 for the entire tuck, the character just wriggling). Rolling about the body's own
// head-to-toe axis instead barely moves the centre of mass, so it succeeds where the sit-up
// cannot, and once face down the tuck/extend sequence has the arms and knees under the body.
//
// The torque is applied to the pelvis *and* the chest: driving only the pelvis twists it against
// the spine limits instead of rolling the torso as one piece.
const float kRollAccelKp = 30.0f;      // rad/s^2 per unit of (sin-weighted) roll error
const float kRollAccelKd = 6.0f;       // rad/s^2 per rad/s about the roll axis
const float kRollProneDot = 0.5f;      // dot(bodyFront, -worldUp) past which we count as face down
const float kRollMaxDuration = 2.0f;   // s
// Supine is an unstable equilibrium for the error term below (front and target antiparallel, so
// their cross product vanishes): nudge it off with a fixed sign to get the roll started.
const float kRollDegenerateError = 0.25f;

// The requested twist angle, clamped into this joint's own live twist range (with
// kJointLimitMargin to spare). Returns `angle` unchanged if the joint can't be resolved.
float clampToJointTwist(eph::RigPhysX& rig, int jointIndex, float angle)
{
  const eph::RigJoint* joint = (jointIndex >= 0) ? rig.getJoint((uint32_t)jointIndex) : nullptr;
  if (!joint)
    return angle;
  const eph::SixDOFJointModifiableLimits& limits = joint->getModifiableLimits();
  float low = limits.getTwistLimitLow();
  float high = limits.getTwistLimitHigh();
  // Degenerate/locked joint: aim at the middle of whatever range there is rather than at a
  // limit the drive would fight.
  if (high - low < 2.0f * kJointLimitMargin)
    return (low + high) * 0.5f;
  low += kJointLimitMargin;
  high -= kJointLimitMargin;
  return angle < low ? low : (angle > high ? high : angle);
}

void driveJoint(eph::RigPhysX& rig, int jointIndex, const eph::Quat& target)
{
  eph::RigJoint* joint = (jointIndex >= 0) ? rig.getJoint((uint32_t)jointIndex) : nullptr;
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

  // Resolve the joint/part indices once from the character def's limb tables (see the comment
  // at the top of this file): leg chain joints 0/1 = hip/knee, spine chain joints = the 3 spine
  // curls, spine limb root part = pelvis.
  if (m_pelvisPartIndex < 0)
  {
    const eph::HumanoidCharacterDef* def = character.getDef();
    if (!def)
      return;
    const eph::LimbDef& legL = def->limbDefs[eph::HumanoidCharacterDef::kLeftLeg];
    const eph::LimbDef& legR = def->limbDefs[eph::HumanoidCharacterDef::kRightLeg];
    const eph::LimbDef& spine = def->limbDefs[eph::HumanoidCharacterDef::kSpine];
    m_jointHipL = legL.m_physicsRigJointIndices[0];
    m_jointKneeL = legL.m_physicsRigJointIndices[1];
    m_jointHipR = legR.m_physicsRigJointIndices[0];
    m_jointKneeR = legR.m_physicsRigJointIndices[1];
    for (int i = 0; i < 3; ++i)
      m_jointSpine[i] = spine.m_physicsRigJointIndices[i];
    m_pelvisPartIndex = spine.m_rootIndex;
    m_chestPartIndex = spine.m_endIndex;
    // Every part of the spine chain, for the roll: torquing the pelvis alone (and even
    // pelvis+chest) only rolled *those* parts - the shoulders stayed flat on the ground and the
    // "prone" test passed on a pelvis that had rotated over a still-supine torso, which the lift
    // assist then pushed into a shoulder stand. The whole chain has to turn together.
    m_numTorsoParts = 0;
    for (uint32_t i = 0; i < spine.m_numPartsInChain && m_numTorsoParts < kMaxTorsoParts; ++i)
    {
      const int part = spine.m_physicsRigPartIndices[i];
      if (part >= 0)
        m_torsoParts[m_numTorsoParts++] = part;
    }
  }

  physx::PxRigidDynamic* pelvis = character.getPartActor((uint32_t)m_pelvisPartIndex);
  if (!rig || !pelvis)
    return;

  const float pelvisHeight = character.getPelvisHeight();
  const bool debug = std::getenv("CE_DEBUG_GETUP") != nullptr;

  // Learn this rig's standing pelvis height from the character itself, while it is still up.
  if (character.balanceAmount() > 0.9f && pelvisHeight > m_standingPelvisHeight)
    m_standingPelvisHeight = pelvisHeight;
  const float standingHeight =
    m_standingPelvisHeight > 0.0f ? m_standingPelvisHeight : kDefaultStandingPelvisHeight;
  const float fallenHeight = standingHeight * kFallenHeightFraction;
  const float liftTargetHeight = standingHeight * kStandHeightFraction;
  const float handOffHeight = standingHeight * kHandOffHeightFraction;

  if (m_phase == Phase::Idle)
  {
    const physx::PxVec3 linVel = pelvis->getLinearVelocity();
    const physx::PxVec3 angVel = pelvis->getAngularVelocity();
    const bool fallen = pelvisHeight < fallenHeight && character.balanceAmount() <= 0.0f;
    const bool settled = linVel.magnitude() < kSettleLinSpeed && angVel.magnitude() < kSettleAngSpeed;

    if (fallen && settled)
    {
      m_settleTimer += timeStep;
      if (m_settleTimer >= kSettleDuration)
      {
        m_settleTimer = 0.0f;
        enterPhase(Phase::Roll);
        setAllFriction(*rig, kTuckFrictionScale);
        // Let Balance plant and push with the hands for the whole attempt.
        m_savedSupportWithArms = character.balanceParams().supportWithArms;
        character.balanceParams().supportWithArms = true;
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

  // Roll / Tuck / Rise / Lunge / Extend: drive hips, knees and spine towards this phase's target
  // pose each frame. The angles are clamped into each joint's own limits once (they don't change
  // at runtime) - see clampToJointTwist.
  if (!m_tuckAnglesResolved)
  {
    m_hipFlex = clampToJointTwist(*rig, m_jointHipL, kHipFlexAngle);
    m_kneeFlex = clampToJointTwist(*rig, m_jointKneeL, kKneeFlexAngle);
    for (int i = 0; i < 3; ++i)
      m_spineCurl[i] = clampToJointTwist(*rig, m_jointSpine[i], kSpineCurlAngle);
    m_tuckAnglesResolved = true;
    if (debug)
    {
      std::printf("[GetUpDbg] tuck angles for this rig: hip=%.2f knee=%.2f spine=%.2f/%.2f/%.2f "
        "(asked %.2f/%.2f/%.2f)\n",
        (double)m_hipFlex, (double)m_kneeFlex,
        (double)m_spineCurl[0], (double)m_spineCurl[1], (double)m_spineCurl[2],
        (double)kHipFlexAngle, (double)kKneeFlexAngle, (double)kSpineCurlAngle);
    }
  }

  const bool roll = (m_phase == Phase::Roll);
  const bool tuck = (m_phase == Phase::Tuck);
  const bool rise = (m_phase == Phase::Rise);
  const bool lunge = (m_phase == Phase::Lunge);
  // Curl the legs during the roll too: a tucked body is a shorter lever and rolls more readily
  // than a spread-eagled one. During Rise the hips extend but the knees stay folded, so the body
  // pivots up over its own knees instead of pushing them out from under itself.
  const bool curl = roll || tuck;
  const eph::Quat hipTarget = curl ? eph::Quat(eph::Vector3XAxis(), m_hipFlex) : eph::QuatIdentity();
  const eph::Quat kneeTarget = (curl || rise)
    ? eph::Quat(eph::Vector3XAxis(), m_kneeFlex) : eph::QuatIdentity();

  if (lunge)
  {
    // Front leg: hip still flexed but the knee opening, which swings that shin forward and puts
    // the foot on the ground ahead of the body. Back leg: hip extended, knee folded (kneeling).
    const eph::Quat frontHip(eph::Vector3XAxis(), m_hipFlex * kLungeFrontHipScale);
    const eph::Quat frontKnee(eph::Vector3XAxis(), m_kneeFlex * kLungeFrontKneeScale);
    const eph::Quat backKnee(eph::Vector3XAxis(), m_kneeFlex);
    driveJoint(*rig, m_jointHipL, frontHip);
    driveJoint(*rig, m_jointKneeL, frontKnee);
    driveJoint(*rig, m_jointHipR, eph::QuatIdentity());
    driveJoint(*rig, m_jointKneeR, backKnee);
  }
  else
  {
    driveJoint(*rig, m_jointHipL, hipTarget);
    driveJoint(*rig, m_jointHipR, hipTarget);
    driveJoint(*rig, m_jointKneeL, kneeTarget);
    driveJoint(*rig, m_jointKneeR, kneeTarget);
  }
  for (int i = 0; i < 3; ++i)
  {
    driveJoint(*rig, m_jointSpine[i],
      curl ? eph::Quat(eph::Vector3XAxis(), m_spineCurl[i]) : eph::QuatIdentity());
  }

  const physx::PxQuat pelvisQ = pelvis->getGlobalPose().q;
  const physx::PxVec3 localUp = pelvisQ.rotate(physx::PxVec3(0.0f, 1.0f, 0.0f));
  const physx::PxVec3 worldUp(0.0f, 1.0f, 0.0f);
  const float uprightDot = localUp.dot(worldUp);
  const physx::PxVec3 bodyFront = pelvisQ.rotate(physx::PxVec3(0.0f, 0.0f, 1.0f));
  // "Face down" has to hold for the whole torso, not just the pelvis - see the m_torsoParts
  // comment. The weakest link is what decides.
  float proneDot = bodyFront.dot(-worldUp);
  if (physx::PxRigidDynamic* chestActor = character.getPartActor((uint32_t)m_chestPartIndex))
  {
    const physx::PxVec3 chestFront =
      chestActor->getGlobalPose().q.rotate(physx::PxVec3(0.0f, 0.0f, 1.0f));
    proneDot = physx::PxMin(proneDot, chestFront.dot(-worldUp));
  }

  if (roll)
  {
    // Roll about the body's own head-to-toe axis until face down (see kRollAccelKp). One shared
    // axis, but each torso part is torqued by *its own* orientation error, so a part that is
    // already face down stops pulling while the ones still supine keep turning.
    physx::PxVec3 rollAxis = localUp - worldUp * uprightDot; // horizontal part of head->toe
    if (rollAxis.normalize() < 1e-3f)
      rollAxis = physx::PxVec3(1.0f, 0.0f, 0.0f); // body is vertical: any axis will do, it'll exit
    for (int i = 0; i < m_numTorsoParts; ++i)
    {
      physx::PxRigidDynamic* part = character.getPartActor((uint32_t)m_torsoParts[i]);
      if (!part)
        continue;
      const physx::PxVec3 partFront = part->getGlobalPose().q.rotate(physx::PxVec3(0.0f, 0.0f, 1.0f));
      float error = partFront.cross(-worldUp).dot(rollAxis);
      if (physx::PxAbs(error) < kRollDegenerateError && partFront.dot(-worldUp) < 0.0f)
        error = kRollDegenerateError; // supine: unstable equilibrium, pick a direction
      const physx::PxVec3 angVel = part->getAngularVelocity();
      part->addTorque(
        rollAxis * (kRollAccelKp * error - kRollAccelKd * angVel.dot(rollAxis)),
        physx::PxForceMode::eACCELERATION);
    }
  }
  else
  {
    // Upright-assist: turn each torso part's own up axis towards world up, as a mass-scaled
    // torque (see kUprightTorquePerKg). Pelvis-only, in acceleration mode, was nowhere near
    // strong enough to hold a torso up over the knees.
    for (int i = 0; i < m_numTorsoParts; ++i)
    {
      physx::PxRigidDynamic* part = character.getPartActor((uint32_t)m_torsoParts[i]);
      if (!part)
        continue;
      const physx::PxVec3 partUp = part->getGlobalPose().q.rotate(physx::PxVec3(0.0f, 1.0f, 0.0f));
      const physx::PxVec3 errorAxis = partUp.cross(worldUp); // ~sin(angle) * rotation axis
      const float mass = part->getMass();
      part->addTorque(
        errorAxis * (kUprightTorquePerKg * mass) -
          part->getAngularVelocity() * (kUprightDampPerKg * mass),
        physx::PxForceMode::eFORCE);
    }
  }

  // Lift assist (see kLiftForceKp comment above). Applied from the tuck onwards, at a fraction of
  // the strength during the tuck: from prone with the knees tucked under, the joint drives alone
  // leave the hips pinned to the ground - the tuck ends up a frog pose rather than a kneel. The
  // tuck lift only has to unweight the hips enough for the knees to take the load.
  // Gated on the torso being face down: lifting the pelvis of a *supine* body just bridges it
  // into a shoulder stand (observed, with the pelvis reading "prone" while the shoulders were
  // still flat on the ground).
  if (!roll && proneDot >= 0.0f)
  {
    const float heightError = liftTargetHeight - pelvisHeight;
    const float velY = pelvis->getLinearVelocity().y;
    const float scale = tuck ? kTuckLiftScale : 1.0f;
    const float liftForce = scale * (kLiftForceKp * heightError - kLiftForceKd * velY);
    if (liftForce > 0.0f)
    {
      // Spread over the whole torso by mass rather than all on the pelvis: 600N on a 9kg pelvis
      // while the shoulders hang forward is a pitching moment, and it was pushing the character
      // onto its face as fast as the upright assist could raise it.
      float torsoMass = 0.0f;
      for (int i = 0; i < m_numTorsoParts; ++i)
      {
        if (physx::PxRigidDynamic* part = character.getPartActor((uint32_t)m_torsoParts[i]))
          torsoMass += part->getMass();
      }
      if (torsoMass > 0.0f)
      {
        for (int i = 0; i < m_numTorsoParts; ++i)
        {
          physx::PxRigidDynamic* part = character.getPartActor((uint32_t)m_torsoParts[i]);
          if (!part)
            continue;
          part->addForce(physx::PxVec3(0.0f, liftForce * (part->getMass() / torsoMass), 0.0f),
                         physx::PxForceMode::eFORCE);
        }
      }
    }
  }

  m_phaseTimer += timeStep;
  ++m_debugFrame;
  if (debug && (m_debugFrame % 6 == 0))
  {
    std::printf("[GetUpDbg] phase=%s t=%.2f pelvisY=%.2f balance=%.2f uprightDot=%.2f proneDot=%.2f\n",
      roll ? "Roll" : (tuck ? "Tuck" : (rise ? "Rise" : (lunge ? "Lunge" : "Extend"))),
      (double)m_phaseTimer, (double)pelvisHeight,
      (double)character.balanceAmount(), (double)uprightDot, (double)proneDot);
  }

  if (roll)
  {
    // Face down (or already sitting up past the tuck's own exit condition, which happens if the
    // knock-down left the body half upright and there is nothing to roll).
    if (proneDot >= kRollProneDot || uprightDot >= kTuckUprightDot ||
        m_phaseTimer >= kRollMaxDuration)
    {
      enterPhase(Phase::Tuck);
    }
  }
  else if (tuck)
  {
    // The knees are under the body once the hips have come off the ground; from there it is the
    // hip *extension* of the Rise phase that lifts the torso, not more tucking.
    if (pelvisHeight >= standingHeight * kTuckDoneHeightFraction || uprightDot >= kTuckUprightDot ||
        m_phaseTimer >= kTuckMaxDuration)
    {
      enterPhase(Phase::Rise);
      setAllFriction(*rig, 1.0f); // restore authored friction so knees and feet can grip and push
    }
  }
  else if (rise)
  {
    if (uprightDot >= kTuckUprightDot || m_phaseTimer >= kRiseMaxDuration)
      enterPhase(Phase::Lunge);
  }
  else
  {
    // Hand back to Balance as soon as the character is high enough *and* upright enough for it to
    // hold - checked from the lunge on, not only during Extend: the lunge itself often crosses
    // the hand-off height on the way through (measured, pelvis peaking at 0.82 of a 0.95
    // standing height mid-lunge), and carrying on driving from there only pushes it back down.
    const bool recovered = pelvisHeight >= handOffHeight && uprightDot >= kTuckUprightDot;
    const bool timedOut = lunge ? (m_phaseTimer >= kLungeDuration && !recovered)
                                : (m_phaseTimer >= kExtendDuration);
    if (recovered || (!lunge && timedOut))
    {
      enterPhase(Phase::Cooldown);
      character.balanceParams().supportWithArms = m_savedSupportWithArms;
      if (debug)
        std::printf("[GetUpDbg] handing back to Balance: pelvisY=%.2f upright=%.2f\n",
          (double)pelvisHeight, (double)uprightDot);
    }
    else if (lunge && timedOut)
    {
      enterPhase(Phase::Extend);
    }
  }
}

} // namespace CustomEngine
