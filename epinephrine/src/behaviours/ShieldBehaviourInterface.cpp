// ShieldBehaviourInterface module implementation (ported, in simplified form,
// from ShieldBehaviourInterfaceImpl.cpp - see ShieldBehaviourInterface.h for
// the scope-reduction notes).

#include "epinephrine/behaviours/ShieldBehaviourInterface.h"

#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
static void outputLimbTargets(
  ShieldBehaviourInterface& sbi,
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
static void cacheLimbTargets(ShieldBehaviourInterface& sbi)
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
    sbi.data.shieldPoseCache[index] = poseData;
    sbi.data.shieldPoseCacheImportance[index] = bp.m_poseWeights[index];
  }
  // heads
  for (uint32_t i = 0; i < sbi.m_owner->data.numHeads; ++i)
  {
    const uint32_t index = MyNetworkData::firstHeadNetworkIndex + i;
    PoseData poseData;
    poseData.poseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
    poseData.driveCompensationScale = 1.0f;
    poseData.stiffnessScale = 1.0f;
    sbi.data.shieldPoseCache[index] = poseData;
    sbi.data.shieldPoseCacheImportance[index] = bp.m_poseWeights[index];
  }
  // legs
  for (uint32_t i = 0; i < sbi.m_owner->data.numLegs; ++i)
  {
    const uint32_t index = MyNetworkData::firstLegNetworkIndex + i;
    PoseData poseData;
    poseData.poseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
    poseData.driveCompensationScale = 1.0f;
    poseData.stiffnessScale = 1.0f;
    sbi.data.shieldPoseCache[index] = poseData;
    sbi.data.shieldPoseCacheImportance[index] = bp.m_poseWeights[index];
  }
  // spine
  for (uint32_t i = 0; i < sbi.m_owner->data.numSpines; ++i)
  {
    const uint32_t index = MyNetworkData::firstSpineNetworkIndex + i;
    PoseData poseData;
    poseData.poseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
    poseData.driveCompensationScale = 1.0f;
    poseData.stiffnessScale = 1.0f;
    sbi.data.shieldPoseCache[index] = poseData;
    sbi.data.shieldPoseCacheImportance[index] = bp.m_poseWeights[index];
  }
}

//----------------------------------------------------------------------------------------------------------------------
static void outputCachedLimbTargets(
  ShieldBehaviourInterface& sbi,
  const float upperBodyImp,
  const float lowerBodyImp)
{
  // Here we assume that the incoming data is in the order arms, heads, spine, legs.
  // arms
  for (uint32_t i = 0; i < sbi.m_owner->data.numArms; ++i)
  {
    const uint32_t index = MyNetworkData::firstArmNetworkIndex + i;
    sbi.out.armPose[i] = sbi.data.shieldPoseCache[index];
    sbi.out.armPoseImportance[i] = upperBodyImp * sbi.data.shieldPoseCacheImportance[index];
  }
  // heads
  for (uint32_t i = 0; i < sbi.m_owner->data.numHeads; ++i)
  {
    const uint32_t index = MyNetworkData::firstHeadNetworkIndex + i;
    sbi.out.headPose[i] = sbi.data.shieldPoseCache[index];
    sbi.out.headPoseImportance[i] = upperBodyImp * sbi.data.shieldPoseCacheImportance[index];
  }
  // legs
  for (uint32_t i = 0; i < sbi.m_owner->data.numLegs; ++i)
  {
    const uint32_t index = MyNetworkData::firstLegNetworkIndex + i;
    sbi.out.legPose[i] = sbi.data.shieldPoseCache[index];
    sbi.out.legPoseImportance[i] = lowerBodyImp * sbi.data.shieldPoseCacheImportance[index];
  }
  // spine
  for (uint32_t i = 0; i < sbi.m_owner->data.numSpines; ++i)
  {
    const uint32_t index = MyNetworkData::firstSpineNetworkIndex + i;
    sbi.out.spinePose[i] = sbi.data.shieldPoseCache[index];
    sbi.out.spinePoseImportance[i] = lowerBodyImp * sbi.data.shieldPoseCacheImportance[index];
  }
}

//----------------------------------------------------------------------------------------------------------------------
void ShieldBehaviourInterface::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* ShieldBehaviourInterface::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void ShieldBehaviourInterface::entry()
{
  // Reset this in case it was previously set to false (doesn't get cleared).
  data.enablePoseInput_ShieldPose = true;
}

//----------------------------------------------------------------------------------------------------------------------
void ShieldBehaviourInterface::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  // Outputs are recomputed every frame.
  out = Outputs();

  // Suppress the shield if feedIn.suppress is set or an arm is constrained.
  if (feedIn.suppress)
  {
    return;
  }
  for (uint32_t i = 0; i < m_owner->data.numArms; ++i)
  {
    if (m_owner->data.armLimbSharedStates[i].m_isConstrained)
    {
      return;
    }
  }

  // Send the shield thresholds.
  const float revsToRadians = 2.0f * PI;
  ShieldParameters shieldParameters;
  shieldParameters.impactResponseSpeedForShield = SCALE_VEL(params.impactResponseForShield);
  shieldParameters.angularSpeedForShield = SCALE_ANGVEL(params.angularSpeedForShield * revsToRadians);
  shieldParameters.tangentialSpeedForShield = SCALE_VEL(params.tangentialSpeedForShield);
  out.shieldParameters = shieldParameters;
  out.shieldParametersImportance = 1.0f;

  out.smoothReturnTP = SCALE_TIME(params.smoothReturnTimePeriod);
  out.smoothReturnTPImportance = 1.0f;

  // If the character is supported, the importance of the animation for the lower body will always
  // be 0 (ShieldManagement only feeds doShieldWithLowerBody back when not supported).
  const float upperBodyImp = feedIn.doShieldWithUpperBody;
  const float lowerBodyImp = feedIn.doShieldWithLowerBody;

  const bool hazardous = feedIn.yawAngleImportance > 0.0f;

  // Build the parameters to do a default pitch, divided between pelvis, spine and head. Note: the
  // reference also copies feedIn.driveCompensationScale into a local PoseData here, but that local
  // is never output (the shield poses go out with driveCompensationScale 1.0f) - not ported.
  BalancePoseParameters poseParameters;
  poseParameters.pitch = degreesToRadians(params.defaultPitchAngle);
  poseParameters.pelvisMultiplier = 1.0f;
  poseParameters.spineMultiplier = 1.0f;
  poseParameters.headMultiplier = 1.0f;
  poseParameters.crouchAmount = params.crouchAmount;

  // On the first frame only, cache the shield pose if so desired. The enable flag tells the
  // application whether or not to keep updating the pose input.
  if (params.useSingleFrameForShieldPoses)
  {
    if (data.enablePoseInput_ShieldPose)
    {
      cacheLimbTargets(*this);
      data.enablePoseInput_ShieldPose = false;
    }
  }

  if (hazardous)
  {
    if (params.useSingleFrameForShieldPoses)
    {
      outputCachedLimbTargets(*this, upperBodyImp, lowerBodyImp);
    }
    else
    {
      outputLimbTargets(*this, params.shieldPose, upperBodyImp, lowerBodyImp);
    }
    out.turnAwayScale = params.turnAwayScale;
    out.turnAwayScaleImportance = 1.0f;
    out.poseParameters = poseParameters;
    out.poseParametersImportance = 1.0f;
  }
}

//----------------------------------------------------------------------------------------------------------------------
void ShieldBehaviourInterface::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  const bool isShielding = feedIn.yawAngleImportance > 0.0f;
  feedOut.isShielding = isShielding;
  // In the reference this is written back to the behaviour node as the hazardAngle OCP.
  feedOut.hazardAngleDegrees = radiansToDegrees(feedIn.hazardAngle);
}

} // namespace eph
