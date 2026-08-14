// Arm module implementation (ported from ArmImpl.cpp).

#include "epinephrine/behaviours/Arm.h"

#include "epinephrine/behaviours/Helpers.h"
#include "epinephrine/behaviours/LimbContact.h"
#include "epinephrine/behaviours/LimbSharedState.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/behaviours/Reach.h"
#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/Junction.h"

#define SCALING_SOURCE data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
Arm::Arm(ModuleCon* moduleCon) :
  Module(moduleCon),
  m_pose(moduleCon),
  m_brace(moduleCon),
  m_standingSupport(moduleCon),
  m_step(moduleCon),
  m_writhe(moduleCon),
  m_spin(moduleCon),
  m_reachForWorld(moduleCon),
  m_owner(0),
  m_controlJunction(0)
{
}

//----------------------------------------------------------------------------------------------------------------------
Arm::~Arm()
{
  if (m_controlJunction)
  {
    m_controlJunction->destroy();
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Arm::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
  m_pose.create(this, childIndex);
  m_brace.create(this, childIndex);
  m_standingSupport.create(this, childIndex);
  m_step.create(this, childIndex);
  m_writhe.create(this, childIndex);
  m_spin.create(this, childIndex);
  m_reachForWorld.create(this, childIndex);

  // out.control = priority(pose.controlLowImp, spin.control, brace.control,
  // standingSupport.control, step.control, reachForWorld.control, writhe.control,
  // pose.controlHighImp) (spin takes the wtaSpinSwing slot of the original junction,
  // standingSupport takes the wtaSittingStepStandingSupport slot, brace takes the
  // wtaBracePlacementSitting slot; the remaining priority sources are other arm child modules,
  // ported in later stages)
  m_controlJunction = Junction::create(8, Junction::priority);
  m_controlJunction->getEdges()[0].reinit((const char*)&m_pose.out.controlLowImp, &m_pose.out.controlLowImpImportance);
  m_controlJunction->getEdges()[1].reinit((const char*)&m_spin.out.control, &m_spin.out.controlImportance);
  m_controlJunction->getEdges()[2].reinit((const char*)&m_brace.out.control, &m_brace.out.controlImportance);
  m_controlJunction->getEdges()[3].reinit(
    (const char*)&m_standingSupport.out.control, &m_standingSupport.out.controlImportance);
  m_controlJunction->getEdges()[4].reinit((const char*)&m_step.out.control, &m_step.out.controlImportance);
  m_controlJunction->getEdges()[5].reinit((const char*)&m_reachForWorld.out.control, &m_reachForWorld.out.controlImportance);
  m_controlJunction->getEdges()[6].reinit((const char*)&m_writhe.out.control, &m_writhe.out.controlImportance);
  m_controlJunction->getEdges()[7].reinit((const char*)&m_pose.out.controlHighImp, &m_pose.out.controlHighImpImportance);
}

//----------------------------------------------------------------------------------------------------------------------
void Arm::clearAllData()
{
  data = Data();
  out = Outputs();
  feedOut = FeedbackOutputs();
}

//----------------------------------------------------------------------------------------------------------------------
Module* Arm::getChild(int32_t index) const
{
  EPH_ASSERT(index >= 0 && index < 7);
  switch (index)
  {
  case 0: return (Module*)&m_pose;
  case 1: return (Module*)&m_brace;
  case 2: return (Module*)&m_standingSupport;
  case 3: return (Module*)&m_step;
  case 4: return (Module*)&m_writhe;
  case 5: return (Module*)&m_spin;
  default: return (Module*)&m_reachForWorld;
  }
}

//----------------------------------------------------------------------------------------------------------------------
const char* Arm::getChildName(int32_t index) const
{
  static const char* names[7] = { "pose", "brace", "standingSupport", "step", "writhe", "spin", "reachForWorld" };
  EPH_ASSERT(index >= 0 && index < 7);
  return names[index];
}

//----------------------------------------------------------------------------------------------------------------------
// Draw a square on the palm of the hand to indicate which way round it is
//----------------------------------------------------------------------------------------------------------------------
static void drawTopSurface(const Arm* arm, DebugInterface* pDebugDrawInst)
{
  const ArmAndLegLimbSharedState& armLimbState = arm->m_owner->data.armLimbSharedStates[arm->data.childIndex];
  const float size  = 0.05f;
  Vector3 pointDir = armLimbState.m_endTM.pointDirection() * size;
  Vector3 leftDir = armLimbState.m_endTM.leftDirection() * size;
  Vector3 white(1.0f, 1.0f, 1.0f);
  Vector3 corner = armLimbState.m_endTM.translation() - (pointDir / 2.0f) - (leftDir / 2.0f);

  // white outside patch
  pDebugDrawInst->drawLine(corner, corner + pointDir, white);
  pDebugDrawInst->drawLine(corner + pointDir, corner + leftDir + pointDir, white);
  pDebugDrawInst->drawLine(corner + leftDir + pointDir, corner + leftDir, white);
  pDebugDrawInst->drawLine(corner + leftDir, corner, white);

  // dark inside patch
  corner += 0.0001f * armLimbState.m_endTM.normalDirection().getNormalised();
  Vector3 black(0.0f, 0.0f, 0.0f);
  pDebugDrawInst->drawLine(corner, corner + pointDir, black);
  pDebugDrawInst->drawLine(corner + pointDir, corner + leftDir + pointDir, black);
  pDebugDrawInst->drawLine(corner + leftDir + pointDir, corner + leftDir, black);
  pDebugDrawInst->drawLine(corner + leftDir, corner, black);
}

//----------------------------------------------------------------------------------------------------------------------
// An adjustment that moves the placement down when placing behind the character
float Arm::lowerTargetWhenBehindBack(
  const Vector3& worldTarget,
  Vector3& desiredPosition,
  const Vector3& shoulderOffset,
  DebugInterface* pDebugDrawInst) const
{
  const ArmAndLegLimbSharedState& armLimbState = m_owner->data.armLimbSharedStates[data.childIndex];

  // Find out how far behind the character the target is
  Vector3 targetToChestDir = vNormalise(in.centreOfShoulders - worldTarget);
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(worldTarget, targetToChestDir, Vector3(0.0f, 1.0f, 0.0f));
  }
  float behindness = targetToChestDir.dot(armLimbState.m_rootTM.frontDirection());

  // Ramp up to full drop when mainly trying to place behind
  float drop = clampValue(0.5f + behindness * 2.0f, 0.0f, 1.0f);
  desiredPosition -=
    drop * SCALE_DIST(0.35f) * (armLimbState.m_rootTM.upDirection() - 0.15f * armLimbState.m_rootTM.frontDirection());

  // If behind then should make arms aim wider apart.
  desiredPosition += shoulderOffset * drop * 2.0f;
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(desiredPosition, SCALE_DIST(0.05f), Vector3(0.0f, 0.0f, 0.5f));
  }
  return drop;
}

//----------------------------------------------------------------------------------------------------------------------
// This only checks against the angular reach limit, not the distance.
bool Arm::canReachPoint(
  const Vector3& position, bool& canReach, float lookOutOfRangeWeight,
  DebugInterface* pDebugDrawInst) const
{
  const ArmAndLegLimbSharedState& armLimbState = m_owner->data.armLimbSharedStates[data.childIndex];
  const ReachLimit& reachLimit = armLimbState.m_reachLimit;

  // get angular proximity of position to reach cone centre
  Vector3 reachLimitTranslation = reachLimit.m_transform.translation();
  Vector3 reachDirection = vNormalise(position - reachLimitTranslation);

  float reachDirProj = reachDirection.dot(reachLimit.getReachConeDir());
  float reachAngle = fastArccos(reachDirProj);

  // if lookOutOfRangeWeight is high he can try and reach further because far side brace angle reduces
  float maxBraceAngleFarSide = reachLimit.m_angle * (1.0f - lookOutOfRangeWeight);

  // hysteresis prevents bouncing between two states, in this case when dot is close to cos(maxBraceAngleFarSide)
  const float hysteresisMax = 1.4f;
  if ((canReach  && (reachAngle < maxBraceAngleFarSide)) ||
      (!canReach && (reachAngle < (maxBraceAngleFarSide * hysteresisMax))))
  {
    canReach = true;
  }
  else
  {
    canReach = false;
  }

  if (pDebugDrawInst)
  {
    Vector3 colour = canReach ? Vector3(0.0f, 1.0f, 0.0f) : Vector3(1.0f, 0.0f, 0.0f);
    pDebugDrawInst->drawPoint(position, SCALE_DIST(0.15f), colour);
    pDebugDrawInst->drawLine(reachLimitTranslation, reachLimitTranslation + reachDirection, Vector3(1.0f, 1.0f, 0.0f));
  }

  return canReach;
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 Arm::avoidSpineUsingAngleCoefficient(
  const Vector3& target,
  const Vector3& pelvisPos,
  float slackAngle,
  DebugInterface* pDebugDrawInst,
  float* angularOffset,
  Vector3* adjustedApproach) const
{
  const ArmAndLegLimbSharedState& armLimbState = m_owner->data.armLimbSharedStates[data.childIndex];

  // Compile inputs for target angle adjustment
  //
  Vector3 result;
  const Vector3 effector = armLimbState.m_endTM.translation();              // Current effector position.
  const Vector3 reachOrg = armLimbState.m_rootTM.translation();             // Origin (e.g. shoulder or chest).
  const Vector3 reachUp  = armLimbState.m_rootTM.translation() - pelvisPos; // Up direction (eg. spine or chest up).
  const Vector3 reachForward = armLimbState.m_reachLimit.getReachConeDir(); // Forward direction
  // Results
  Vector3 targetApproach; // New approach vector after angle adjustment
  float angularError;                  // Total angle between effector and target

  // Swings the target about the torso.
  result = calcAngleLimitedTarget(
    target, effector,
    m_owner->data.selfAvoidanceRadius, slackAngle,
    targetApproach, angularError,
    reachOrg, reachUp, reachForward, pDebugDrawInst, data.dimensionalScaling);

  // Feed back these results if required by caller.
  //
  if (angularOffset != 0)
  {
    *angularOffset = angularError;
  }
  if (adjustedApproach != 0)
  {
    *adjustedApproach = targetApproach;
  }

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(target, SCALE_DIST(0.07f), Vector3(1.0f, 1.0f, 1.0f));
    pDebugDrawInst->drawVector(target, result - target, Vector3(1.0f, 1.0f, 0.0f));
    pDebugDrawInst->drawPoint(result, SCALE_DIST(0.07f), Vector3(1.0f, 1.0f, 0.0f));
  }

  return result;
}

//----------------------------------------------------------------------------------------------------------------------
void Arm::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  // hierarchically define stiffness parameters based on local data and on total stiffness of the
  // larger entity (the network)
  const float stiffnessMult = 1.0f - in.limbStiffnessReduction;
  const float dampingRatioMult = 1.0f - in.limbDampingRatioReduction;
  const float driveCompensationMult = 1.0f - in.limbControlCompensationReduction;
  data.normalStiffness         = stiffnessMult * m_owner->data.normalStiffness;
  data.normalDampingRatio      = dampingRatioMult * m_owner->data.normalDampingRatio;
  data.normalDriveCompensation = driveCompensationMult * m_owner->data.normalDriveCompensation;

  // Child module updates (standing support, step and pose) followed by combining of the limb control
  // output.
  m_pose.update(timeStep, pDebugDrawInst);
  m_brace.update(timeStep, pDebugDrawInst);
  m_standingSupport.update(timeStep, pDebugDrawInst);
  m_step.update(timeStep, pDebugDrawInst);
  m_writhe.update(timeStep, pDebugDrawInst);
  m_spin.update(timeStep, pDebugDrawInst);
  m_reachForWorld.update(timeStep, pDebugDrawInst);
  out.controlImportance = m_controlJunction->combinePriority(&out.control);

  if (pDebugDrawInst)
  {
    const ArmAndLegLimbSharedState& armLimbState = m_owner->data.armLimbSharedStates[data.childIndex];
    // Debug drawing
    Matrix34 endTM = armLimbState.m_endTM;
    pDebugDrawInst->drawMatrix(endTM, SCALE_DIST(0.2f));

    Matrix34 rootTM = armLimbState.m_rootTM;
    pDebugDrawInst->drawMatrix(rootTM, SCALE_DIST(0.2f));
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Arm::feedback(float timeStep, DebugInterface* pDebugDrawInst)
{
  const ArmAndLegLimbSharedState& armLimbState = m_owner->data.armLimbSharedStates[data.childIndex];
  if (pDebugDrawInst)
  {
    drawTopSurface(this, pDebugDrawInst);
  }

  // **TODO follow this and remove downstream references
  feedOut.basePosition = armLimbState.m_basePosition;

  data.length = m_owner->data.baseToEndLength[data.limbNetworkIndex];

  const bool isColliding = armLimbState.m_mainPartIsColliding;

  updateLimbCollidingTime(isColliding, timeStep, data.collidingTime);
  // (updateLimbEndContactFeedback)
  updateLimbGroundContactFeedback(
    armLimbState.m_endContact, m_owner->data.up, false,
    timeStep, m_owner->data.collidingSupportTime, m_owner->data.cosMaxSlopeForGround,
    data.endGroundCollidingTime, data.endOnGroundAmount, pDebugDrawInst);

  feedOut.inContact = isColliding;
  feedOut.endOnGroundAmount = data.endOnGroundAmount;
  feedOut.endGroundCollidingTime = data.endGroundCollidingTime;

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(armLimbState.m_dynamicState.getPosition(), SCALE_DIST(0.5f), Vector3(1.0f, 1.0f, 0.0f));
  }

  // Child module feedbacks (after the arm's own state is updated, since they read it).
  m_standingSupport.feedback(timeStep, pDebugDrawInst);
  // feedOut.supportedByConstraint = isBoolSet(holdingSupport [not ported], standingSupport.feedOut.supportedByConstraint)
  feedOut.supportedByConstraint = m_standingSupport.feedOut.supportedByConstraint;
  m_step.feedback(timeStep, pDebugDrawInst);
  m_brace.feedback(timeStep, pDebugDrawInst);
  m_spin.feedback(timeStep, pDebugDrawInst);
  m_reachForWorld.feedback(timeStep, pDebugDrawInst);
  // NOTE: m_brace.feedOut.rootRotationRequest ("help me brace, twist the torso") is consumed by
  // the upperBody feedIn.rotationRequest junction (MyNetwork::combineFeedbackInputs).
}

//----------------------------------------------------------------------------------------------------------------------
void Arm::entry()
{
  data.limbNetworkIndex = MyNetworkData::firstArmNetworkIndex + getChildIndex();
  data.limbRigIndex = m_owner->data.firstArmRigIndex + getChildIndex();
  data.childIndex = getChildIndex();
  data.dimensionalScaling = m_owner->data.dimensionalScaling;
  data.endOnGroundAmount = 0.0f;
  data.collidingTime = SCALE_TIME(-100000.0f);
  data.endGroundCollidingTime = 0.0f;
}


//----------------------------------------------------------------------------------------------------------------------
const Module* Arm::getOwner() const
{
  return m_owner;
}

} // namespace eph
