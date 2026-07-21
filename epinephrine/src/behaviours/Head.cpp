// Head module implementation (ported from HeadImpl.cpp).

#include "epinephrine/behaviours/Head.h"

#include "epinephrine/behaviours/LimbSharedState.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/Junction.h"

#define SCALING_SOURCE data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
Head::Head(ModuleCon* moduleCon) :
  Module(moduleCon),
  m_pose(moduleCon),
  m_support(moduleCon),
  m_eyes(moduleCon),
  m_point(moduleCon),
  m_owner(0),
  m_controlJunction(0)
{
}

//----------------------------------------------------------------------------------------------------------------------
Head::~Head()
{
  if (m_controlJunction)
  {
    m_controlJunction->destroy();
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Head::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
  m_pose.create(this, childIndex);
  m_support.create(this, childIndex);
  m_eyes.create(this, childIndex);
  m_point.create(this, childIndex);

  // out.control = priority(pose.controlLowImp, support.control, average(point.control, dodge.control,
  // avoid.control), aim.control, pose.controlHighImp) in the reference. dodge/avoid/aim aren't ported
  // (Brace/Cushion/Aim behaviours), so point stands in directly for that average slot.
  m_controlJunction = Junction::create(4, Junction::priority);
  m_controlJunction->getEdges()[0].reinit((const char*)&m_pose.out.controlLowImp, &m_pose.out.controlLowImpImportance);
  m_controlJunction->getEdges()[1].reinit((const char*)&m_support.out.control, &m_support.out.controlImportance);
  m_controlJunction->getEdges()[2].reinit((const char*)&m_point.out.control, &m_point.out.controlImportance);
  m_controlJunction->getEdges()[3].reinit((const char*)&m_pose.out.controlHighImp, &m_pose.out.controlHighImpImportance);
}

//----------------------------------------------------------------------------------------------------------------------
void Head::clearAllData()
{
  data = Data();
  out = Outputs();
  feedOut = FeedbackOutputs();
}

//----------------------------------------------------------------------------------------------------------------------
Module* Head::getChild(int32_t index) const
{
  EPH_ASSERT(index >= 0 && index < 4);
  switch (index)
  {
  case 0: return (Module*)&m_pose;
  case 1: return (Module*)&m_support;
  case 2: return (Module*)&m_eyes;
  default: return (Module*)&m_point;
  }
}

//----------------------------------------------------------------------------------------------------------------------
const char* Head::getChildName(int32_t index) const
{
  EPH_ASSERT(index >= 0 && index < 4);
  switch (index)
  {
  case 0: return "pose";
  case 1: return "support";
  case 2: return "eyes";
  default: return "point";
  }
}

//----------------------------------------------------------------------------------------------------------------------
bool Head::canReachPointTarget(const Vector3& position, bool& canReach, float lookOutOfRangeWeight) const
{
  // returns if the head can reach to look at the specified position
  // it uses hysteresis to prevent flip-flopping
  const HeadLimbSharedState& headLimbState = m_owner->data.headLimbSharedStates[data.childIndex];
  Vector3 reachDirection = vNormalise(position - headLimbState.m_endTM.translation());
  float cosReachDirection = -reachDirection.dot(headLimbState.m_reachLimit.getReachConeDir());
  float maxBraceAngleFarSide = headLimbState.m_reachLimit.m_angle * (1.0f - lookOutOfRangeWeight);
  // this simply compares the outside angle to maxBraceFarSide, using hysteresis
  const float hysteresisAngleScale = 1.4f;
  if ((canReach && cosReachDirection < cosf(maxBraceAngleFarSide)) ||
      (!canReach && cosReachDirection < cosf(maxBraceAngleFarSide * hysteresisAngleScale)))
    canReach = true;
  else
    canReach = false;
  return canReach;
}

//----------------------------------------------------------------------------------------------------------------------
void Head::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  // hierarchically define stiffness parameters based on local data and on total stiffness of the
  // larger entity (the network)
  const float stiffnessMult = 1.0f - in.limbStiffnessReduction;
  const float dampingRatioMult = 1.0f - in.limbDampingRatioReduction;
  const float driveCompensationMult = 1.0f - in.limbControlCompensationReduction;
  data.normalStiffness = stiffnessMult * m_owner->data.normalStiffness;
  data.normalDampingRatio = dampingRatioMult * m_owner->data.normalDampingRatio;
  data.normalDriveCompensation = driveCompensationMult * m_owner->data.normalDriveCompensation;

  // Child module updates (head pose, head support, then eyes -> point, which forwards its
  // processed target into point) followed by combining of the limb control output.
  m_pose.update(timeStep, pDebugDrawInst);
  m_support.update(timeStep, pDebugDrawInst);

  m_eyes.in.target = in.lookTarget;
  m_eyes.in.targetImportance = in.lookTargetImportance;
  m_eyes.update(timeStep, pDebugDrawInst);

  m_point.in.target = m_eyes.out.lookTarget;
  m_point.in.targetImportance = m_eyes.out.lookTargetImportance;
  m_point.update(timeStep, pDebugDrawInst);

  out.controlImportance = m_controlJunction->combinePriority(&out.control);

  if (pDebugDrawInst)
  {
    const HeadLimbSharedState& headLimbState = m_owner->data.headLimbSharedStates[data.childIndex];
    pDebugDrawInst->drawMatrix(headLimbState.m_rootTM, SCALE_DIST(0.1f));
    pDebugDrawInst->drawMatrix(headLimbState.m_endTM, SCALE_DIST(0.1f));
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Head::feedback(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  const HeadLimbSharedState& headLimbState = m_owner->data.headLimbSharedStates[data.childIndex];

  data.contactForceScalarSqr = headLimbState.m_endContact.lastForce.magnitudeSquared();
  data.headInContact = headLimbState.m_endContact.inContact;
  data.chestInContact = headLimbState.m_limbBarEndIsColliding;

  // (TODO** remove these following three - this may not be entirely trivial depending on what dependencies and
  // and processing is happening downstream)
  //
  // feedIn to feedOut pass through
  feedOut.currEndPartPosition = headLimbState.m_endTM.translation();
  // get length of limb for use by child modules
  data.length = m_owner->data.baseToEndLength[data.limbNetworkIndex];
  // calculate whether limb is colliding
  bool isColliding = headLimbState.m_mainPartIsColliding;
  feedOut.inContact = isColliding;

  m_eyes.feedback(timeStep, pDebugDrawInst);
  m_point.feedback(timeStep, pDebugDrawInst);
  // NOTE: m_point.feedOut.rootRotationRequest ("help me look" pelvis/spine rotation request) is not
  // yet consumed anywhere - wiring it into the spine's rotation-request combiner is a follow-up.

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(headLimbState.m_dynamicState.getPosition(), SCALE_DIST(0.5f), Vector3(1.0f, 1.0f, 0.0f));
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Head::entry()
{
  data.limbNetworkIndex = MyNetworkData::firstHeadNetworkIndex + getChildIndex();
  data.limbRigIndex = m_owner->data.firstHeadRigIndex + getChildIndex();
  // NOTE: the reference implementation relies on the module data block being zeroed (childIndex 0);
  // here we set it explicitly like the other limb modules do.
  data.childIndex = getChildIndex();
  data.dimensionalScaling = m_owner->data.dimensionalScaling;
}


//----------------------------------------------------------------------------------------------------------------------
const Module* Head::getOwner() const
{
  return m_owner;
}

} // namespace eph
