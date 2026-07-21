// Spine module implementation (ported from SpineImpl.cpp).

#include "epinephrine/behaviours/Spine.h"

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
Spine::Spine(ModuleCon* moduleCon) :
  Module(moduleCon),
  m_support(moduleCon),
  m_pose(moduleCon),
  m_control(moduleCon),
  m_writhe(moduleCon),
  m_owner(0),
  m_controlJunction(0)
{
}

//----------------------------------------------------------------------------------------------------------------------
Spine::~Spine()
{
  if (m_controlJunction)
  {
    m_controlJunction->destroy();
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Spine::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
  m_support.create(this, childIndex);
  m_pose.create(this, childIndex);
  m_control.create(this, childIndex);
  m_writhe.create(this, childIndex);

  // out.control = priority(pose.controlLowImp, control.control, writhe.control, pose.controlHighImp)
  // (the remaining priority sources - aim/reachReaction - are ported in later stages)
  m_controlJunction = Junction::create(4, Junction::priority);
  m_controlJunction->getEdges()[0].reinit((const char*)&m_pose.out.controlLowImp, &m_pose.out.controlLowImpImportance);
  m_controlJunction->getEdges()[1].reinit((const char*)&m_control.out.control, &m_control.out.controlImportance);
  m_controlJunction->getEdges()[2].reinit((const char*)&m_writhe.out.control, &m_writhe.out.controlImportance);
  m_controlJunction->getEdges()[3].reinit((const char*)&m_pose.out.controlHighImp, &m_pose.out.controlHighImpImportance);
}

//----------------------------------------------------------------------------------------------------------------------
void Spine::clearAllData()
{
  data = Data();
  out = Outputs();
  feedOut = FeedbackOutputs();
}

//----------------------------------------------------------------------------------------------------------------------
Module* Spine::getChild(int32_t index) const
{
  EPH_ASSERT(index >= 0 && index < 4);
  switch (index)
  {
  case 0: return (Module*)&m_support;
  case 1: return (Module*)&m_pose;
  case 2: return (Module*)&m_control;
  default: return (Module*)&m_writhe;
  }
}

//----------------------------------------------------------------------------------------------------------------------
const char* Spine::getChildName(int32_t index) const
{
  static const char* names[4] = { "support", "pose", "control", "writhe" };
  EPH_ASSERT(index >= 0 && index < 4);
  return names[index];
}

//----------------------------------------------------------------------------------------------------------------------
void Spine::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  const SpineLimbSharedState& spineLimbState = m_owner->data.spineLimbSharedStates[data.childIndex];

  // hierarchically define stiffness parameters based on local data and on total stiffness of the
  // larger entity (the network)
  const float stiffnessMult = 1.0f - in.limbStiffnessReduction;
  const float dampingRatioMult = 1.0f - in.limbDampingRatioReduction;
  const float driveCompensationMult = 1.0f - in.limbControlCompensationReduction;
  data.normalStiffness = stiffnessMult * m_owner->data.normalStiffness;
  data.normalDampingRatio = dampingRatioMult * m_owner->data.normalDampingRatio;
  data.normalDriveCompensation = driveCompensationMult * m_owner->data.normalDriveCompensation;
  // While stepping loosen the spine to absorb wobble because the pelvis is not staying as stable
  // as it should. Gradually ramp the compensation up after stepping.
  if (in.isStepping)
  {
    data.timeSinceStep = 0.0f;
  }
  else
  {
    data.timeSinceStep += timeStep;
  }

  // This code ramps up the drive compensation after stepping stops
  float stepLoosenessTime = SCALE_TIME(1.0f);
  float frac = clampValue(data.timeSinceStep / stepLoosenessTime, 0.0f, 1.0f);
  data.normalDriveCompensation *= frac;

  // Stiffness actually slower/weaker then normalStiffnes because feet are on
  // the ground... he's not floating in space
  float stiffness = data.normalStiffness / 1.5f;

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(
      spineLimbState.m_endTM.translation(),
      in.endRotationRequest.rotation,
      convertControlAmountsToDefaultColour(in.endRotationRequest.debugControlAmounts));
    pDebugDrawInst->drawVector(
      spineLimbState.m_endTM.translation(),
      in.endTranslationRequest.translation,
      convertControlAmountsToDefaultColour(in.endTranslationRequest.debugControlAmounts));
  }

  // here we convert these requests into a post-processed format, passed through spine pose onto spine control.
  data.upperRotationRequest = in.endRotationRequest;
  data.upperRotationRequestImp = data.processEndRotation.processRequest(
    in.endRotationRequestImportance,
    in.endRotationRequest.imminence,
    stiffness,
    in.endRotationRequest.passOnAmount,
    0, stiffness * in.endRotationRequest.stiffnessScale);

  data.lowerRotationRequest = in.rootRotationRequest;
  data.lowerRotationRequestImp = data.processRootRotation.processRequest(
    in.rootRotationRequestImportance,
    in.rootRotationRequest.imminence,
    stiffness,
    in.rootRotationRequest.passOnAmount,
    0, stiffness * in.rootRotationRequest.stiffnessScale);

  // this code reduces estimated flexibility if translation is in-line with
  // spine length.. since you can't really compress or stretch spine
  Vector3 spineDir = vNormalise(spineLimbState.m_endTM.translation() - spineLimbState.m_rootTM.translation());
  Vector3 translationDir = vNormalise(
    in.endTranslationRequest.translation - in.rootTranslationRequest.translation);

  float translationInSpineDir = vDot(translationDir, spineDir);
  const float epsilon = 1e-5f;
  float spineTranslateWeight = 1.0f + epsilon - fabsf(translationInSpineDir); // 0 to 1 range
  // based on spine translation weight, calculate importance of each request
  // based on its imminence and stiffness of spine
  data.upperTranslationRequest = in.endTranslationRequest;
  data.upperTranslationRequestImp = data.processEndTranslation.processRequest(
    in.endTranslationRequestImportance,
    in.endTranslationRequest.imminence,
    stiffness,
    in.endTranslationRequest.passOnAmount / spineTranslateWeight,
    0, stiffness * in.endTranslationRequest.stiffnessScale);
  data.lowerTranslationRequest = in.rootTranslationRequest;
  data.lowerTranslationRequestImp = data.processRootTranslation.processRequest(
    in.rootTranslationRequestImportance,
    in.rootTranslationRequest.imminence,
    stiffness,
    in.rootTranslationRequest.passOnAmount / spineTranslateWeight,
    0, stiffness * in.rootTranslationRequest.stiffnessScale);

  // Child module updates: the support computes the posture requests, the control turns them into
  // spine limb control, the pose applies any pose requests, then the control output is combined.
  m_support.update(timeStep, pDebugDrawInst);

  // SpineControl inputs = priority(support.out.*Local, support.out.*World)
  {
    // (2-edge priority combiner, matching the junction semantics)
    struct Combine
    {
      static void priority(RotationRequest& result, float& resultImp,
        const RotationRequest& a, float impA, const RotationRequest& b, float impB)
      {
        if (impB >= 0.999f) { result = b; resultImp = impB; return; }
        if (impB <= 0.0f) { result = a; resultImp = impA; return; }
        result = a * impA;
        result *= 1.0f - impB;
        result += b * impB;
        resultImp = impA + impB * (1.0f - impA);
        result *= 1.0f / resultImp;
      }
      static void priority(TranslationRequest& result, float& resultImp,
        const TranslationRequest& a, float impA, const TranslationRequest& b, float impB)
      {
        if (impB >= 0.999f) { result = b; resultImp = impB; return; }
        if (impB <= 0.0f) { result = a; resultImp = impA; return; }
        result = a * impA;
        result *= 1.0f - impB;
        result += b * impB;
        resultImp = impA + impB * (1.0f - impA);
        result *= 1.0f / resultImp;
      }
    };
    Combine::priority(m_control.in.endRotationRequest, m_control.in.endRotationRequestImportance,
      m_support.out.upperRotationRequestLocal, m_support.out.upperRotationRequestLocalImportance,
      m_support.out.upperRotationRequestWorld, m_support.out.upperRotationRequestWorldImportance);
    Combine::priority(m_control.in.rootRotationRequest, m_control.in.rootRotationRequestImportance,
      m_support.out.lowerRotationRequestLocal, m_support.out.lowerRotationRequestLocalImportance,
      m_support.out.lowerRotationRequestWorld, m_support.out.lowerRotationRequestWorldImportance);
    Combine::priority(m_control.in.endTranslationRequest, m_control.in.endTranslationRequestImportance,
      m_support.out.upperTranslationRequestLocal, m_support.out.upperTranslationRequestLocalImportance,
      m_support.out.upperTranslationRequestWorld, m_support.out.upperTranslationRequestWorldImportance);
    Combine::priority(m_control.in.rootTranslationRequest, m_control.in.rootTranslationRequestImportance,
      m_support.out.lowerTranslationRequestLocal, m_support.out.lowerTranslationRequestLocalImportance,
      m_support.out.lowerTranslationRequestWorld, m_support.out.lowerTranslationRequestWorldImportance);
  }

  m_control.update(timeStep, pDebugDrawInst);
  m_pose.update(timeStep, pDebugDrawInst);
  // Isolation experiment: CE_NO_SPINE_CTRL=1 drops the SpineControl contribution so the spine
  // runs on pose alone (used to bisect torso instabilities).
  if (::getenv("CE_NO_SPINE_CTRL"))
  {
    m_control.out.controlImportance = 0.0f;
  }
  m_writhe.update(timeStep, pDebugDrawInst);
  out.controlImportance = m_controlJunction->combinePriority(&out.control);

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawMatrix(spineLimbState.m_endTM, SCALE_DIST(0.2f));
    pDebugDrawInst->drawMatrix(spineLimbState.m_rootTM, SCALE_DIST(0.2f));
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Spine::feedback(float timeStep, DebugInterface* pDebugDrawInst)
{
  const SpineLimbSharedState& spineLimbState = m_owner->data.spineLimbSharedStates[data.childIndex];

  // pass up the spine's default pose for use by the spine support in blending with static balance and shield desired
  // poses
  feedOut.desiredEndRotationRelRoot =
    m_owner->data.defaultPoseEndsRelativeToRoot[data.limbNetworkIndex].toQuat();
  feedOut.desiredEndRotationRelRootImportance = in.defaultPoseWeight;
  feedOut.desiredEndTranslationRelRoot =
    m_owner->data.defaultPoseEndsRelativeToRoot[data.limbNetworkIndex].translation();
  feedOut.desiredEndTranslationRelRootImportance = in.defaultPoseWeight;
  // The spine adjusts whether the lower and upper are seen as supporting by whether the spine is constrained
  feedOut.pelvisControlledAmount =
    minimum(in.pelvisControlledAmount + spineLimbState.m_externalSupportAmount, 1.0f);
  feedOut.chestControlledAmount =
    minimum(in.chestControlledAmount + spineLimbState.m_externalSupportAmount, 1.0f);
  feedOut.externalSupportAmount = spineLimbState.m_externalSupportAmount;

  // Set state of the chest for use in higher level modules.
  {
    State& chest = feedOut.chestState;
    chest.matrix = spineLimbState.m_endTM;
    chest.velocity = spineLimbState.m_endData.velocity;
    chest.angularVelocity = spineLimbState.m_endData.angularVelocity;
  }

  // calculate length of spine
  data.spineLength = m_owner->data.defaultPoseLimbLengths[data.limbNetworkIndex];
  Vector3 pelvisToChestDir
    = vNormalise(spineLimbState.m_endTM.translation() - spineLimbState.m_rootTM.translation());

  // update spine contact feedback.
  bool isColliding = spineLimbState.m_mainPartIsColliding;

  updateLimbCollidingTime(isColliding, timeStep, data.collidingTime);
  // (updateLimbEndContactFeedback)
  updateLimbGroundContactFeedback(
    spineLimbState.m_endContact, m_owner->data.up, false,
    timeStep, m_owner->data.collidingSupportTime, m_owner->data.cosMaxSlopeForGround,
    data.endGroundCollidingTime, data.endOnGroundAmount, pDebugDrawInst);
  // (updateLimbRootContactFeedback)
  updateLimbGroundContactFeedback(
    spineLimbState.m_rootContact, m_owner->data.up, false,
    timeStep, m_owner->data.collidingSupportTime, m_owner->data.cosMaxSlopeForGround,
    data.rootGroundCollidingTime, data.rootOnGroundAmount, pDebugDrawInst);

  feedOut.inContact = isColliding;
  feedOut.endOnGroundAmount = data.endOnGroundAmount;
  feedOut.rootOnGroundAmount = data.rootOnGroundAmount;

  // we are intentionally swapping around here
  Vector3 rootTargetRotation = in.endRotationRequest.rotation;
  Vector3 rootTargetTranslation = in.endTranslationRequest.translation;
  Vector3 endTargetRotation = in.rootRotationRequest.rotation;
  Vector3 endTargetTranslation = in.rootTranslationRequest.translation;

  // here we convert rotations on one end to requests at the other end of the
  // spine, so forwarding these requests on
  {
    // rotation for upper just matches that for lower...
    RotationRequest urRequest(endTargetRotation, data.dimensionalScaling);
    urRequest.stiffnessScale = in.rootRotationRequest.stiffnessScale;
    urRequest.imminence = data.processRootRotation.imminence;
    urRequest.debugControlAmounts = in.rootRotationRequest.debugControlAmounts;
    urRequest.passOnAmount = in.rootRotationRequest.passOnAmount;
    feedOut.upstreamOnlyRotationRequest = urRequest;
    feedOut.upstreamOnlyRotationRequestImportance = data.processRootRotation.importance;

    // rotation for lower just matches that for upper...
    RotationRequest drRequest(rootTargetRotation, data.dimensionalScaling);
    drRequest.stiffnessScale = in.endRotationRequest.stiffnessScale;
    drRequest.imminence = data.processEndRotation.imminence;
    drRequest.debugControlAmounts = in.endRotationRequest.debugControlAmounts;
    drRequest.passOnAmount = in.endRotationRequest.passOnAmount;
    feedOut.downstreamOnlyRotationRequest = drRequest;
    feedOut.downstreamOnlyRotationRequestImportance = data.processEndRotation.importance;
  }

  // Here we convert position on one end to requests at the other end of the
  // spine. Currently just applies the necessary shifts, but possibly there is
  // some combination of pos and rotation to give better results
  {
    // position shift for upper is converted across to a shift on the upper
    TranslationRequest upRequest(endTargetTranslation, data.dimensionalScaling);
    upRequest.imminence = data.processRootTranslation.imminence;
    upRequest.stiffnessScale = in.rootTranslationRequest.stiffnessScale;
    upRequest.debugControlAmounts = in.rootTranslationRequest.debugControlAmounts;
    upRequest.passOnAmount = in.rootTranslationRequest.passOnAmount;
    feedOut.upstreamOnlyTranslationRequest = upRequest;
    feedOut.upstreamOnlyTranslationRequestImportance = data.processRootTranslation.importance;

    // Here I double the translation request that is in the spine direction. This is because the spine cannot
    // move in this direction so more work needs to be done by the legs (in crouching basically)
    // I can't do this by increasing the importance for the root request, because it may also include lateral motion
    if (data.processEndTranslation.importance > 0.0f)
    {
      float alongSpine = rootTargetTranslation.dot(pelvisToChestDir);
      rootTargetTranslation += pelvisToChestDir * alongSpine;
    }
    // rotation for lower just matches that for upper...
    TranslationRequest dpRequest(rootTargetTranslation, data.dimensionalScaling);
    dpRequest.debugControlAmounts = in.endTranslationRequest.debugControlAmounts;
    dpRequest.stiffnessScale = in.endTranslationRequest.stiffnessScale;
    dpRequest.imminence = data.processEndTranslation.imminence;
    dpRequest.passOnAmount = in.endTranslationRequest.passOnAmount;
    feedOut.downstreamOnlyTranslationRequest = dpRequest;
    feedOut.downstreamOnlyTranslationRequestImportance = data.processEndTranslation.importance;
  }

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(
      spineLimbState.m_dynamicState.getPosition(), SCALE_DIST(0.5f), Vector3(1.0f, 1.0f, 0.0f));
  }

  // Child module feedback (the spine root support point for the support polygon).
  m_support.feedback(timeStep, pDebugDrawInst);
}

//----------------------------------------------------------------------------------------------------------------------
void Spine::entry()
{
  data.limbNetworkIndex = MyNetworkData::firstSpineNetworkIndex + getChildIndex();
  data.limbRigIndex = m_owner->data.firstSpineRigIndex + getChildIndex();
  data.childIndex = getChildIndex();
  data.dimensionalScaling = m_owner->data.dimensionalScaling;
  data.timeSinceStep = SCALE_TIME(100.0f);
}


//----------------------------------------------------------------------------------------------------------------------
const Module* Spine::getOwner() const
{
  return m_owner;
}

} // namespace eph
