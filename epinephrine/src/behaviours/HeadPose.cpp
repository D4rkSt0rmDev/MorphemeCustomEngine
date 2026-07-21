// HeadPose module implementation (ported from HeadPoseImpl.cpp).

#include "epinephrine/behaviours/HeadPose.h"

#include "epinephrine/behaviours/Head.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void HeadPose::create(Head* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
void HeadPose::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  const HeadLimbSharedState& headLimbState = m_owner->m_owner->data.headLimbSharedStates[m_owner->data.childIndex];

  // Outputs are recomputed every frame.
  out.controlHighImpImportance = 0.0f;
  out.controlLowImpImportance = 0.0f;

  float poseHIImp = in.poseHighImpImportance;
  if (poseHIImp > 0.0f)
  {
    PoseData poseData = in.poseHighImp;
    // Set control limb.
    LimbControl& control = out.controlHighImp;

    control.reinit(
      m_owner->data.normalStiffness * poseData.stiffnessScale,
      m_owner->data.normalDampingRatio * poseData.dampingRatioScale,
      m_owner->data.normalDriveCompensation * poseData.driveCompensationScale);

    control.setStrengthReductionTowardsEnd(poseData.strengthReductionTowardsEnd);
    control.setControlAmount(poseControl, 1.0f);

    // Compute target translation and orientation in world space.
    Matrix34 TM(poseData.poseEndRelativeToRoot);
    TM.multiply(headLimbState.m_rootTM);
    Vector3 vel = headLimbState.m_rootTM.getRotatedVector(poseData.poseEndRelativeToRootVelocity);
    Vector3 angVel = headLimbState.m_rootTM.getRotatedVector(poseData.poseEndRelativeToRootAngularVelocity);
    control.setTargetPos(TM.translation(), 1.0f, vel);
    control.setTargetOrientation(TM, 1.0f, angVel);
    control.setGravityCompensation(poseData.gravityCompensation);
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawMatrix(TM, SCALE_DIST(0.5f));
    }

    out.controlHighImpImportance = poseHIImp;
  }
  float poseLIImp = in.poseLowImpImportance;
  // No need to set the low importance if the high imp is 1.0 as it's a priority junction.
  if (poseHIImp < 1.0f && poseLIImp > 0.0f)
  {
    PoseData poseData = in.poseLowImp;
    // Set control limb.
    LimbControl& control = out.controlLowImp;

    control.reinit(
      m_owner->data.normalStiffness * poseData.stiffnessScale,
      m_owner->data.normalDampingRatio * poseData.dampingRatioScale,
      m_owner->data.normalDriveCompensation * poseData.driveCompensationScale);

    control.setStrengthReductionTowardsEnd(poseData.strengthReductionTowardsEnd);
    control.setControlAmount(animateControl, 1.0f);

    // Compute target translation and orientation in world space.
    Matrix34 TM(poseData.poseEndRelativeToRoot);
    TM.multiply(headLimbState.m_rootTM);
    Vector3 vel = headLimbState.m_rootTM.getRotatedVector(poseData.poseEndRelativeToRootVelocity);
    Vector3 angVel = headLimbState.m_rootTM.getRotatedVector(poseData.poseEndRelativeToRootAngularVelocity);
    control.setTargetPos(TM.translation(), 1.0f, vel);
    control.setTargetOrientation(TM, 1.0f, angVel);
    control.setGravityCompensation(poseData.gravityCompensation);
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawMatrix(TM, SCALE_DIST(0.5f));
    }

    out.controlLowImpImportance = poseLIImp;
  }
}


//----------------------------------------------------------------------------------------------------------------------
const Module* HeadPose::getOwner() const
{
  return m_owner;
}

} // namespace eph
