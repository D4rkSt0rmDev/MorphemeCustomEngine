// WritheBehaviourInterface module implementation (ported from
// WritheBehaviourInterfaceImpl.cpp).

#include "epinephrine/behaviours/WritheBehaviourInterface.h"

#include "epinephrine/behaviours/MyNetwork.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void WritheBehaviourInterface::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* WritheBehaviourInterface::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void WritheBehaviourInterface::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  const BodyPoseData& bp = params.defaultPose;

  // Note: the incoming data is in network limb-index order (arms, heads, legs, spine).
  for (uint32_t i = 0; i < m_owner->data.numArms; ++i)
  {
    const uint32_t index = MyNetworkData::firstArmNetworkIndex + i;
    out.armsParamsImportance[i] = 0.0f;
    if (bp.m_poseWeights[index] > 0.0f)
    {
      WritheParameters& wp = out.armsParams[i];
      wp.basedOnDefaultPose = params.armsBasedOnDefaultPose[i];
      if (wp.basedOnDefaultPose)
      {
        wp.defaultPoseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
      }
      wp.amplitudeScale = params.armsAmplitudeScale[i];
      wp.stiffnessScale = params.importanceArm[i];
      wp.driveCompensationScale = params.armsDriveCompensationScale[i];
      EPH_ASSERT(params.armsFrequency[i] > 0.0f);
      wp.resetTargetTP = SCALE_TIME(1.0f / params.armsFrequency[i]);
      out.armsParamsImportance[i] = clampValue(params.importanceArm[i], 0.0f, 1.0f);
    }
  }

  for (uint32_t i = 0; i < m_owner->data.numLegs; ++i)
  {
    const uint32_t index = MyNetworkData::firstLegNetworkIndex + i;
    out.legsParamsImportance[i] = 0.0f;
    if (bp.m_poseWeights[index] > 0.0f)
    {
      WritheParameters& wp = out.legsParams[i];
      wp.basedOnDefaultPose = params.legsBasedOnDefaultPose[i];
      if (wp.basedOnDefaultPose)
      {
        wp.defaultPoseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
      }
      wp.amplitudeScale = params.legsAmplitudeScale[i];
      wp.stiffnessScale = params.importanceLeg[i];
      wp.driveCompensationScale = params.legsDriveCompensationScale[i];
      EPH_ASSERT(params.legsFrequency[i] > 0.0f);
      wp.resetTargetTP = SCALE_TIME(1.0f / params.legsFrequency[i]);
      out.legsParamsImportance[i] = clampValue(params.importanceLeg[i], 0.0f, 1.0f);
    }
  }

  for (uint32_t i = 0; i < m_owner->data.numSpines; ++i)
  {
    const uint32_t index = MyNetworkData::firstSpineNetworkIndex + i;
    out.spinesParamsImportance[i] = 0.0f;
    if (bp.m_poseWeights[index] > 0.0f)
    {
      WritheParameters& wp = out.spinesParams[i];
      wp.basedOnDefaultPose = params.spinesBasedOnDefaultPose[i];
      if (wp.basedOnDefaultPose)
      {
        wp.defaultPoseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
      }
      wp.amplitudeScale = params.spinesAmplitudeScale[i];
      wp.stiffnessScale = params.importanceSpine[i];
      wp.driveCompensationScale = params.spinesDriveCompensationScale[i];
      EPH_ASSERT(params.spinesFrequency[i] > 0.0f);
      wp.resetTargetTP = SCALE_TIME(1.0f / params.spinesFrequency[i]);
      out.spinesParamsImportance[i] = clampValue(params.importanceSpine[i], 0.0f, 1.0f);
    }
  }

  // Head writhe = random glances (the reference drives this through the RandomLook module,
  // gated on the head's default-pose weight). The behaviour interfaces pre-scale times and
  // distances with the network's dimensional scaling before sending them.
  out.randomLookParametersImportance = 0.0f;
  for (uint32_t i = 0; i < m_owner->data.numHeads; ++i)
  {
    const uint32_t index = MyNetworkData::firstHeadNetworkIndex + i;
    if (bp.m_poseWeights[index] > 0.0f)
    {
      RandomLook::Params& rp = out.randomLookParameters;
      rp.lookFocusDistance = SCALE_DIST(rp.lookFocusDistance);
      rp.lookVerticalOffset = SCALE_DIST(rp.lookVerticalOffset);
      rp.lookTransitionTime = SCALE_TIME(rp.lookTransitionTime);
      out.randomLookParametersImportance = clampValue(params.importanceHead[i], 0.0f, 1.0f);
      break; // single head in this network (as in the reference's writhe wiring)
    }
  }
}

} // namespace eph
