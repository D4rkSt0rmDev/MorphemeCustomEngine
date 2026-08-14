// ShieldActionBehaviourInterface module implementation (ported, in simplified
// form, from ShieldActionBehaviourInterfaceImpl.cpp - see
// ShieldActionBehaviourInterface.h for the scope-reduction notes).

#include "epinephrine/behaviours/ShieldActionBehaviourInterface.h"

#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
static void outputLimbTargets(
  ShieldActionBehaviourInterface& sbi,
  const BodyPoseData& bp,
  const float upperBodyImp,
  const float lowerBodyImp)
{
  PoseData poseData;
  poseData.stiffnessScale = 1.0f;
  poseData.driveCompensationScale = 1.0f;

  // Here we assume that the incoming data is in the order arms, heads, spine, legs.
  // Also... note that the poses and the weights use the network indexing.
  // arms
  for (uint32_t i = 0; i < sbi.m_owner->data.numArms; ++i)
  {
    const uint32_t index = MyNetworkData::firstArmNetworkIndex + i;
    poseData.poseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
    sbi.out.armPose[i] = poseData;
    sbi.out.armPoseImportance[i] = upperBodyImp * bp.m_poseWeights[index];
  }
  // heads
  for (uint32_t i = 0; i < sbi.m_owner->data.numHeads; ++i)
  {
    const uint32_t index = MyNetworkData::firstHeadNetworkIndex + i;
    poseData.poseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
    sbi.out.headPose[i] = poseData;
    sbi.out.headPoseImportance[i] = upperBodyImp * bp.m_poseWeights[index];
  }
  // legs
  for (uint32_t i = 0; i < sbi.m_owner->data.numLegs; ++i)
  {
    const uint32_t index = MyNetworkData::firstLegNetworkIndex + i;
    poseData.poseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
    sbi.out.legPose[i] = poseData;
    sbi.out.legPoseImportance[i] = lowerBodyImp * bp.m_poseWeights[index];
  }
  // spine
  for (uint32_t i = 0; i < sbi.m_owner->data.numSpines; ++i)
  {
    const uint32_t index = MyNetworkData::firstSpineNetworkIndex + i;
    poseData.poseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
    sbi.out.spinePose[i] = poseData;
    sbi.out.spinePoseImportance[i] = lowerBodyImp * bp.m_poseWeights[index];
  }
}

//----------------------------------------------------------------------------------------------------------------------
// Note that if cached, then it must be a single pose so the velocity is zero (ported from
// Animate::cacheLimbTargets with driveCompensationScale and stiffnessScale both 1.0f).
static void cacheLimbTargets(ShieldActionBehaviourInterface& sbi)
{
  const BodyPoseData& bp = sbi.params.shieldPose;

  // Here we assume that the incoming data is in the order arms, heads, spine, legs.
  // arms
  for (uint32_t i = 0; i < sbi.m_owner->data.numArms; ++i)
  {
    const uint32_t index = MyNetworkData::firstArmNetworkIndex + i;
    PoseData poseData;
    poseData.poseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
    poseData.driveCompensationScale = 1.0f;
    poseData.stiffnessScale = 1.0f;
    sbi.data.cachedPose[index] = poseData;
    sbi.data.cachedPoseImportance[index] = bp.m_poseWeights[index];
  }
  // heads
  for (uint32_t i = 0; i < sbi.m_owner->data.numHeads; ++i)
  {
    const uint32_t index = MyNetworkData::firstHeadNetworkIndex + i;
    PoseData poseData;
    poseData.poseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
    poseData.driveCompensationScale = 1.0f;
    poseData.stiffnessScale = 1.0f;
    sbi.data.cachedPose[index] = poseData;
    sbi.data.cachedPoseImportance[index] = bp.m_poseWeights[index];
  }
  // legs
  for (uint32_t i = 0; i < sbi.m_owner->data.numLegs; ++i)
  {
    const uint32_t index = MyNetworkData::firstLegNetworkIndex + i;
    PoseData poseData;
    poseData.poseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
    poseData.driveCompensationScale = 1.0f;
    poseData.stiffnessScale = 1.0f;
    sbi.data.cachedPose[index] = poseData;
    sbi.data.cachedPoseImportance[index] = bp.m_poseWeights[index];
  }
  // spine
  for (uint32_t i = 0; i < sbi.m_owner->data.numSpines; ++i)
  {
    const uint32_t index = MyNetworkData::firstSpineNetworkIndex + i;
    PoseData poseData;
    poseData.poseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
    poseData.driveCompensationScale = 1.0f;
    poseData.stiffnessScale = 1.0f;
    sbi.data.cachedPose[index] = poseData;
    sbi.data.cachedPoseImportance[index] = bp.m_poseWeights[index];
  }
}

//----------------------------------------------------------------------------------------------------------------------
static void outputCachedLimbTargets(
  ShieldActionBehaviourInterface& sbi,
  const float upperBodyImp,
  const float lowerBodyImp)
{
  // Here we assume that the incoming data is in the order arms, heads, spine, legs.
  // arms
  for (uint32_t i = 0; i < sbi.m_owner->data.numArms; ++i)
  {
    const uint32_t index = MyNetworkData::firstArmNetworkIndex + i;
    sbi.out.armPose[i] = sbi.data.cachedPose[index];
    sbi.out.armPoseImportance[i] = upperBodyImp * sbi.data.cachedPoseImportance[index];
  }
  // heads
  for (uint32_t i = 0; i < sbi.m_owner->data.numHeads; ++i)
  {
    const uint32_t index = MyNetworkData::firstHeadNetworkIndex + i;
    sbi.out.headPose[i] = sbi.data.cachedPose[index];
    sbi.out.headPoseImportance[i] = upperBodyImp * sbi.data.cachedPoseImportance[index];
  }
  // legs
  for (uint32_t i = 0; i < sbi.m_owner->data.numLegs; ++i)
  {
    const uint32_t index = MyNetworkData::firstLegNetworkIndex + i;
    sbi.out.legPose[i] = sbi.data.cachedPose[index];
    sbi.out.legPoseImportance[i] = lowerBodyImp * sbi.data.cachedPoseImportance[index];
  }
  // spine
  for (uint32_t i = 0; i < sbi.m_owner->data.numSpines; ++i)
  {
    const uint32_t index = MyNetworkData::firstSpineNetworkIndex + i;
    sbi.out.spinePose[i] = sbi.data.cachedPose[index];
    sbi.out.spinePoseImportance[i] = lowerBodyImp * sbi.data.cachedPoseImportance[index];
  }
}

//----------------------------------------------------------------------------------------------------------------------
void ShieldActionBehaviourInterface::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* ShieldActionBehaviourInterface::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void ShieldActionBehaviourInterface::entry()
{
  // Reset this in case it was previously set to false (doesn't get cleared).
  data.enablePoseInput_ShieldPose = true;
}

//----------------------------------------------------------------------------------------------------------------------
void ShieldActionBehaviourInterface::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  // Outputs are recomputed every frame.
  out = Outputs();

  // On the first frame only, cache the shield pose if so desired. Deviation: the reference calls
  // the cache again inside the output branch below, but that second call is unreachable (the
  // enable flag is already false by then), so only this one is ported.
  if (params.useSingleFrameForShieldPose)
  {
    if (data.enablePoseInput_ShieldPose)
    {
      cacheLimbTargets(*this);
      data.enablePoseInput_ShieldPose = false;
    }
  }

  float importance = clampValue(params.importance, 0.0f, 1.0f);
  if (importance == 0.0f)
  {
    return;
  }

  out.smoothReturnTP = SCALE_TIME(params.smoothReturnTimePeriod);
  out.smoothReturnTPImportance = importance;
  out.turnAwayScale = params.turnAwayScale;
  out.turnAwayScaleImportance = importance;
  out.isRunning = true;

  const float upperBodyImp = feedIn.doShieldWithUpperBody * importance;
  const float lowerBodyImp = feedIn.doShieldWithLowerBody * importance;

  // Work out the direction of the hazard from the position.
  const Vector3 hazardPosWS = params.hazardPos;
  Vector3 shieldActionDirectionToHazardWS = hazardPosWS - feedIn.currPelvisPartTM.translation();
  shieldActionDirectionToHazardWS.fastNormalise();
  // Not 1.0f so ShieldManagement can tell a forced shield apart from a decided one.
  out.shieldActionDirectionToHazard = shieldActionDirectionToHazardWS;
  out.shieldActionDirectionToHazardImportance = importance * 0.999f;

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(hazardPosWS, SCALE_DIST(0.5f) * importance, Vector3(0.0f, 0.0f, 0.0f));
  }

  if (params.useSingleFrameForShieldPose)
  {
    outputCachedLimbTargets(*this, upperBodyImp, lowerBodyImp);
  }
  else
  {
    if (!data.enablePoseInput_ShieldPose)
    {
      // Re-enable the pose input and wait a frame for the application to refresh it.
      data.enablePoseInput_ShieldPose = true;
      return;
    }
    outputLimbTargets(*this, params.shieldPose, upperBodyImp, lowerBodyImp);
  }

  // Send the parameters to do a default pitch.
  BalancePoseParameters poseParameters;
  poseParameters.pitch = degreesToRadians(params.defaultPitchAngle);
  poseParameters.pelvisMultiplier = 0.3f; // use a bit of pelvis
  poseParameters.spineMultiplier = 1.0f;  // most of the pitch from the spine
  poseParameters.headMultiplier = 0.0f;   // head is animated
  poseParameters.crouchAmount = params.crouchAmount;

  importance *= feedIn.hazardAngleImportance;
  out.poseParameters = poseParameters;
  out.poseParametersImportance = importance;
}

//----------------------------------------------------------------------------------------------------------------------
void ShieldActionBehaviourInterface::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  // In the reference this is written back to the behaviour node as the hazardAngle OCP.
  feedOut.hazardAngleDegrees = radiansToDegrees(feedIn.hazardAngle);
}

} // namespace eph
