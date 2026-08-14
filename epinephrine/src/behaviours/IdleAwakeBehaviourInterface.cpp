// IdleAwakeBehaviourInterface module implementation (ported from
// IdleAwakeBehaviourInterfaceImpl.cpp). The behaviour parameters are owned by
// the module (Params struct) instead of being read from a runtime behaviour
// node.

#include "epinephrine/behaviours/IdleAwakeBehaviourInterface.h"

#include "epinephrine/behaviours/MyNetwork.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void IdleAwakeBehaviourInterface::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* IdleAwakeBehaviourInterface::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void IdleAwakeBehaviourInterface::update(float timeStep, DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  // Outputs are recomputed every frame.
  out = Outputs();

  // Opt-in behaviour (see Params::enabled).
  if (!params.enabled)
    return;

  // We behave differently depending on whether we're standing/supported, or if we've fallen.
  bool isSupported = true;
  if (feedIn.supportAmount == 0.0f && feedIn.legsInContact && feedIn.armOrLegSupportAmount == 0.0f &&
    (feedIn.spineInContact || feedIn.headsInContact || feedIn.armsInContact))
    isSupported = false;

  // Looking
  float lookAmount = 0.0f;
  if (isSupported)
    lookAmount = params.lookStrengthWhenSupported;
  else
    lookAmount = params.lookStrengthWhenUnsupported;

  if (lookAmount > 0.0f)
  {
    RandomLookParameters randomLookParameters;
    randomLookParameters.lookAmount = lookAmount;
    randomLookParameters.lookRangeSideways = degreesToRadians(params.lookRangeSideways);
    randomLookParameters.lookRangeUpDown = degreesToRadians(params.lookRangeUpDown);
    randomLookParameters.lookTimescale = params.lookTimescale;
    randomLookParameters.lookWithWholeBody = params.wholeBodyLook;
    randomLookParameters.lookTransitionTime = SCALE_TIME(params.lookTransitionTime);
    randomLookParameters.lookFocusDistance = SCALE_DIST(params.lookFocusDistance);
    randomLookParameters.lookVerticalOffset = SCALE_DIST(params.lookVerticalOffset);
    out.randomLookParameters = randomLookParameters;
    out.randomLookParametersImportance = 1.0f;
  }

  // Modify the standing stance over time
  if (params.stanceChangeTime > 0.0f)
  {
    if (feedIn.isStepping)
    {
      data.balanceOffsetFwd = 0.0f;
      data.balanceOffsetRight = 0.0f;
      data.balanceOffsetFwdRate = 0.0f;
      data.balanceOffsetRightRate = 0.0f;
      data.timeSinceLastOffsetTarget = 0.0f;
      data.balanceOffsetFwdTarget = 0.0f;
      data.balanceOffsetRightTarget = 0.0f;
    }
    else
    {
      float driftTime = SCALE_TIME(params.stanceChangeTime);
      if (data.timeSinceLastOffsetTarget > driftTime)
      {
        float fwd = SCALE_DIST(params.fwdRange);
        float back = SCALE_DIST(params.backRange);
        float left = SCALE_DIST(params.leftRange);
        float right = SCALE_DIST(params.rightRange);

        data.balanceOffsetFwdTarget = data.rng.genFloat(-back, fwd);
        data.balanceOffsetRightTarget = data.rng.genFloat(-left, right);

        data.timeSinceLastOffsetTarget = 0.0f;
      }
      data.timeSinceLastOffsetTarget += timeStep;

      // Rather arbitrary scaling here, to make the change in pose happen faster than the change in pose target
      float smoothTime = SCALE_TIME(params.poseAdjustTime);
      SmoothCD(
        data.balanceOffsetFwd, data.balanceOffsetFwdRate, timeStep, data.balanceOffsetFwdTarget, smoothTime);
      SmoothCD(
        data.balanceOffsetRight, data.balanceOffsetRightRate, timeStep, data.balanceOffsetRightTarget, smoothTime);

      out.balanceOffsetFwd = data.balanceOffsetFwd;
      out.balanceOffsetFwdImportance = 1.0f;
      out.balanceOffsetRight = data.balanceOffsetRight;
      out.balanceOffsetRightImportance = 1.0f;
    }
  }

  // Pose when fallen
  const BodyPoseData* bp = &params.fallenPose;
  if (!isSupported && bp->m_poseWeight != 0.0f)
  {
    // basically lying down - get into a sensible pose
    if (!data.enablePoseInput_FallenPose)
    {
      data.enablePoseInput_FallenPose = true;
      // wait until the next update before using it
    }
    else
    {
      PoseData poseData;
      poseData.dampingRatioScale = 2.0f; // reduce floppiness

      // apply some pose control
      // Here we assume that the incoming data is in the order arms, heads, spine,
      // legs. Also... note that the poses and the weights use the network indexing.
      float importance = 1.0f;
      // arms
      for (uint32_t i = 0; i < m_owner->data.numArms; ++i)
      {
        uint32_t index = MyNetworkData::firstArmNetworkIndex + i;
        if (bp->m_poseWeights[index] > 0.0f)
        {
          poseData.poseEndRelativeToRoot = bp->m_poseEndRelativeToRoots[index];
          poseData.stiffnessScale = bp->m_poseWeights[index];
          poseData.driveCompensationScale = bp->m_poseWeights[index]; // reduce any artefacts at low strength
          out.armPose[i] = poseData;
          out.armPoseImportance[i] = importance;
        }
      }
      // heads
      for (uint32_t i = 0; i < m_owner->data.numHeads; ++i)
      {
        uint32_t index = MyNetworkData::firstHeadNetworkIndex + i;
        if (bp->m_poseWeights[index] > 0.0f)
        {
          poseData.poseEndRelativeToRoot = bp->m_poseEndRelativeToRoots[index];
          poseData.stiffnessScale = bp->m_poseWeights[index];
          poseData.driveCompensationScale = bp->m_poseWeights[index]; // reduce any artefacts at low strength
          out.headPose[i] = poseData;
          out.headPoseImportance[i] = importance;
        }
      }
      // legs
      for (uint32_t i = 0; i < m_owner->data.numLegs; ++i)
      {
        uint32_t index = MyNetworkData::firstLegNetworkIndex + i;
        if (bp->m_poseWeights[index] > 0.0f)
        {
          poseData.poseEndRelativeToRoot = bp->m_poseEndRelativeToRoots[index];
          poseData.stiffnessScale = bp->m_poseWeights[index];
          poseData.driveCompensationScale = bp->m_poseWeights[index]; // reduce any artefacts at low strength
          out.legPose[i] = poseData;
          out.legPoseImportance[i] = importance;
        }
      }
      // spine
      for (uint32_t i = 0; i < m_owner->data.numSpines; ++i)
      {
        uint32_t index = MyNetworkData::firstSpineNetworkIndex + i;
        if (bp->m_poseWeights[index] > 0.0f)
        {
          poseData.poseEndRelativeToRoot = bp->m_poseEndRelativeToRoots[index];
          poseData.stiffnessScale = bp->m_poseWeights[index];
          poseData.driveCompensationScale = bp->m_poseWeights[index]; // reduce any artefacts at low strength
          out.spinePose[i] = poseData;
          out.spinePoseImportance[i] = importance;
        }
      }
    }
  }
  else
  {
    data.enablePoseInput_FallenPose = false;

    if (feedIn.legsInContact || feedIn.spineInContact ||
      feedIn.armsInContact || feedIn.headsInContact)
    {
      // If supported and in some kind of contact - don't go completely limp
      out.useSpineDefaultPose = 1.0f;
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void IdleAwakeBehaviourInterface::entry()
{
  data.enablePoseInput_FallenPose = false;

  data.balanceOffsetFwd = 0.0f;
  data.balanceOffsetRight = 0.0f;
  data.balanceOffsetFwdRate = 0.0f;
  data.balanceOffsetRightRate = 0.0f;
  data.timeSinceLastOffsetTarget = 0.0f;
  data.balanceOffsetFwdTarget = 0.0f;
  data.balanceOffsetRightTarget = 0.0f;
  data.rng.setSeed(m_owner->getAndBumpNetworkRandomSeed());
}

} // namespace eph
