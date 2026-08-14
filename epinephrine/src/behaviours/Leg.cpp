// Leg module implementation (ported from LegImpl.cpp).

#include "epinephrine/behaviours/Leg.h"

#include "epinephrine/behaviours/LimbContact.h"
#include "epinephrine/behaviours/LimbSharedState.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/Junction.h"

#define SCALING_SOURCE data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
Leg::Leg(ModuleCon* moduleCon) :
  Module(moduleCon),
  m_pose(moduleCon),
  m_brace(moduleCon),
  m_standingSupport(moduleCon),
  m_step(moduleCon),
  m_writhe(moduleCon),
  m_spin(moduleCon),
  m_owner(0),
  m_controlJunction(0)
{
}

//----------------------------------------------------------------------------------------------------------------------
Leg::~Leg()
{
  if (m_controlJunction)
  {
    m_controlJunction->destroy();
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Leg::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
  m_pose.create(this, childIndex);
  m_brace.create(this, childIndex);
  m_standingSupport.create(this, childIndex);
  m_step.create(this, childIndex);
  m_writhe.create(this, childIndex);
  m_spin.create(this, childIndex);

  // out.control = priority(pose.controlLowImp, spin.control, brace.control,
  // standingSupport.control, step.control, writhe.control, pose.controlHighImp) (spin takes
  // the wtaSpinSwing slot of the original junction; the remaining priority sources are other
  // leg child modules, ported in later stages)
  m_controlJunction = Junction::create(7, Junction::priority);
  m_controlJunction->getEdges()[0].reinit((const char*)&m_pose.out.controlLowImp, &m_pose.out.controlLowImpImportance);
  m_controlJunction->getEdges()[1].reinit((const char*)&m_spin.out.control, &m_spin.out.controlImportance);
  m_controlJunction->getEdges()[2].reinit((const char*)&m_brace.out.control, &m_brace.out.controlImportance);
  m_controlJunction->getEdges()[3].reinit(
    (const char*)&m_standingSupport.out.control, &m_standingSupport.out.controlImportance);
  m_controlJunction->getEdges()[4].reinit((const char*)&m_step.out.control, &m_step.out.controlImportance);
  m_controlJunction->getEdges()[5].reinit((const char*)&m_writhe.out.control, &m_writhe.out.controlImportance);
  m_controlJunction->getEdges()[6].reinit((const char*)&m_pose.out.controlHighImp, &m_pose.out.controlHighImpImportance);
}

//----------------------------------------------------------------------------------------------------------------------
void Leg::clearAllData()
{
  data = Data();
  out = Outputs();
  feedOut = FeedbackOutputs();
}

//----------------------------------------------------------------------------------------------------------------------
Module* Leg::getChild(int32_t index) const
{
  EPH_ASSERT(index >= 0 && index < 6);
  switch (index)
  {
  case 0: return (Module*)&m_pose;
  case 1: return (Module*)&m_brace;
  case 2: return (Module*)&m_standingSupport;
  case 3: return (Module*)&m_step;
  case 4: return (Module*)&m_writhe;
  default: return (Module*)&m_spin;
  }
}

//----------------------------------------------------------------------------------------------------------------------
const char* Leg::getChildName(int32_t index) const
{
  static const char* names[6] = { "pose", "brace", "standingSupport", "step", "writhe", "spin" };
  EPH_ASSERT(index >= 0 && index < 6);
  return names[index];
}

//----------------------------------------------------------------------------------------------------------------------
bool Leg::canReachPoint(const Vector3& position, bool& canReach) const
{
  const ArmAndLegLimbSharedState& legLimbState = m_owner->data.legLimbSharedStates[data.childIndex];

  const ReachLimit& reachLimit = legLimbState.m_reachLimit;
  Vector3 reachDirection = vNormalise(position - reachLimit.m_transform.translation());
  float reachDirProj = reachDirection.dot(legLimbState.m_reachLimit.getReachConeDir());
  // hysteresis
  const float hysteresisMax = 1.4f;
  float maxBraceAngle = canReach ? legLimbState.m_reachLimit.m_angle * hysteresisMax :
    legLimbState.m_reachLimit.m_angle;
  if (reachDirProj > cosf(maxBraceAngle))
  {
    canReach = true;
  }
  else
  {
    canReach = false;
  }
  return canReach;
}

//----------------------------------------------------------------------------------------------------------------------
void Leg::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  // Hierarchically define stiffness parameters based on local data and on total stiffness of the
  // larger entity (the network)
  const float stiffnessMult = 1.0f - in.limbStiffnessReduction;
  const float dampingRatioMult = 1.0f - in.limbDampingRatioReduction;
  const float driveCompensationMult = 1.0f - in.limbControlCompensationReduction;
  data.normalStiffness = stiffnessMult * m_owner->data.normalStiffness;
  data.normalDampingRatio = dampingRatioMult * m_owner->data.normalDampingRatio;
  // Compensation used to make balance a bit worse so it might be worth checking if this is better
  // at an intermediate value like 0.5. However, pelvis control during stepping should be better
  // with it higher.
  data.normalDriveCompensation = driveCompensationMult * m_owner->data.normalDriveCompensation;

  // Set default (disabled) endConstraint
  EndConstraintControl constraint;
  constraint.initialise(data.dimensionalScaling);
  out.endConstraint = constraint;
  out.endConstraintImportance = 0.0f;

  // Child module updates (standing support, step and pose) followed by combining of the limb control
  // output.
  m_pose.update(timeStep, pDebugDrawInst);
  m_brace.update(timeStep, pDebugDrawInst);
  m_standingSupport.update(timeStep, pDebugDrawInst);
  m_step.update(timeStep, pDebugDrawInst);
  m_writhe.update(timeStep, pDebugDrawInst);
  m_spin.update(timeStep, pDebugDrawInst);
  out.controlImportance = m_controlJunction->combinePriority(&out.control);

  // out.useFullAnkleRange = winnerTakesAll(step.useFullEndJointRange, standingSupport.useFullEndJointRange)
  {
    const float impStep = m_step.out.useFullEndJointRangeImportance;
    const float impSS = m_standingSupport.out.useFullEndJointRangeImportance;
    out.useFullAnkleRange =
      (impSS >= impStep) ? m_standingSupport.out.useFullEndJointRange : m_step.out.useFullEndJointRange;
  }

  if (pDebugDrawInst)
  {
    // Debug drawing
    const ArmAndLegLimbSharedState& legLimbState = m_owner->data.legLimbSharedStates[data.childIndex];
    Matrix34 tm = legLimbState.m_endTM;
    pDebugDrawInst->drawMatrix(tm, SCALE_DIST(0.2f));
    tm = legLimbState.m_rootTM;
    pDebugDrawInst->drawMatrix(tm, SCALE_DIST(0.2f));
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Leg::feedback(float timeStep, DebugInterface* pDebugDrawInst)
{
  const ArmAndLegLimbSharedState& legLimbState = m_owner->data.legLimbSharedStates[data.childIndex];

  // Update and output the contact/colliding time feedouts
  //
  bool isColliding = legLimbState.m_mainPartIsColliding;
  // If we were previously supported externally (e.g. using partial/full body HK) then we probably
  // weren't receiving any collision info. That would mean on the first update that follows we
  // wouldn't know about the ground, and would do a one-frame swing, which looks terrible. It's
  // better to assume that we are on the ground, which at its worst will enable the balancer and
  // prevent immediate swing etc.
  if (data.previousExternalSupportAmount > 0.0f)
    isColliding = true;
  data.previousExternalSupportAmount = legLimbState.m_externalSupportAmount;
  feedOut.inContact = isColliding;
  updateLimbCollidingTime(isColliding, timeStep, data.collidingTime);
  feedOut.collidingTime = data.collidingTime;
  feedOut.limbBarEndIsColliding = legLimbState.m_limbBarEndIsColliding;

  // (updateLimbEndContactFeedback)
  updateLimbGroundContactFeedback(
    legLimbState.m_endContact, m_owner->data.up,
    data.previousExternalSupportAmount > 0.0f,
    timeStep, m_owner->data.collidingSupportTime, m_owner->data.cosMaxSlopeForGround,
    data.endGroundCollidingTime, data.endOnGroundAmount, pDebugDrawInst);

  // If we're not touching the ground then reduce the ground contact amount if we're moving away
  // from the ground
  if (data.endGroundCollidingTime <= 0.0f)
  {
    // Note that ideally we'd use the EA sweep info to find out what the real ground velocity is.
    // However, that's a huge overhead for very little benefit above just assuming it's stationary!
    // We need to reduce the on ground amount very quickly when we're flying away from the ground so
    // that things like fly-through-air kick in quickly. Reduce the on ground amount if we're off
    // the ground and going up so fast that gravity won't bring us back
    const float upwardsRootVelRelGround = legLimbState.m_rootData.velocity.dot(m_owner->data.up);
    // If the relative velocity is such that gravity would take longer than this to stop the
    // separation, then we would start to say we're not even near the floor
    const float speedForReducingOutput = 0.5f * m_owner->data.gravityMagnitude * m_owner->data.collidingSupportTime;
    const float speedForZeroOutput = m_owner->data.gravityMagnitude * m_owner->data.collidingSupportTime;
    if (speedForZeroOutput > speedForReducingOutput && upwardsRootVelRelGround > speedForReducingOutput)
    {
      float reduction = (upwardsRootVelRelGround - speedForReducingOutput) / (speedForZeroOutput - speedForReducingOutput);
      data.endOnGroundAmount = clampValue(data.endOnGroundAmount - reduction, 0.0f, 1.0f);
    }
  }

  feedOut.endOnGroundAmount = data.endOnGroundAmount;

  // Limb geometry
  data.length = m_owner->data.baseToEndLength[data.limbNetworkIndex];
  feedOut.hipPosition = legLimbState.m_basePosition;

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(legLimbState.m_dynamicState.getPosition(), SCALE_DIST(0.5f), Vector3(1.0f, 1.0f, 0.0f));
  }

  // Child module feedbacks (after the leg's own state is updated, since they read it).
  m_standingSupport.feedback(timeStep, pDebugDrawInst);
  // feedOut.supportedByConstraint = standingSupport.feedOut.supportedByConstraint (direct)
  feedOut.supportedByConstraint = m_standingSupport.feedOut.supportedByConstraint;
  m_step.feedback(timeStep, pDebugDrawInst);
  m_brace.feedback(timeStep, pDebugDrawInst);
  m_spin.feedback(timeStep, pDebugDrawInst);
}

//----------------------------------------------------------------------------------------------------------------------
void Leg::entry()
{
  data.limbNetworkIndex = MyNetworkData::firstLegNetworkIndex + getChildIndex();
  data.limbRigIndex = m_owner->data.firstLegRigIndex + getChildIndex();
  data.childIndex = getChildIndex();
  data.dimensionalScaling = m_owner->data.dimensionalScaling;
  data.endOnGroundAmount = 0.0f;
  data.collidingTime = SCALE_TIME(-100000.0f);
  data.endGroundCollidingTime = 0.0f;
  data.previousExternalSupportAmount = 0.0f;
}


//----------------------------------------------------------------------------------------------------------------------
const Module* Leg::getOwner() const
{
  return m_owner;
}

} // namespace eph
