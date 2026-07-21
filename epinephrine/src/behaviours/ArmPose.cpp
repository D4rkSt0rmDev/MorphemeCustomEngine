// ArmPose module implementation (ported from ArmPoseImpl.cpp).

#include "epinephrine/behaviours/ArmPose.h"

#include "epinephrine/behaviours/Arm.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void ArmPose::create(Arm* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
void ArmPose::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  const ArmAndLegLimbSharedState& armLimbState = m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex];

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
    TM.multiply(armLimbState.m_rootTM);
    Vector3 vel = armLimbState.m_rootTM.getRotatedVector(poseData.poseEndRelativeToRootVelocity);
    Vector3 angVel = armLimbState.m_rootTM.getRotatedVector(poseData.poseEndRelativeToRootAngularVelocity);
    control.setTargetPos(TM.translation(), 1.0f, vel);
    control.setTargetOrientation(TM, 1.0f, angVel);
    control.setGravityCompensation(poseData.gravityCompensation);
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawMatrix(TM, SCALE_DIST(0.5f));
      pDebugDrawInst->drawVector(TM.translation(), vel, Vector3(1.0f, 1.0f, 1.0f));
    }

    out.controlHighImpImportance = poseHIImp;
  }
  float poseLIImp = in.poseLowImpImportance;
  if (poseHIImp < 1.0f && poseLIImp > 0.0f)
  {
    PoseData poseData = in.poseLowImp;
    // Compute target translation and orientation in world space.
    Matrix34 TM(poseData.poseEndRelativeToRoot);
    TM.multiply(armLimbState.m_rootTM);

    // Set control limb.
    LimbControl& control = out.controlLowImp;

// The control here gives the arms higher damping when they are far from their target
// this means that loose arms will still be controlled as they transition from a previous position
// they won't simply swing down limply, the will move down slowly, but stay loose when they are close to their target.
// TODO: make this more data driven, e.g. on a flag, if it works.
#define STABILISED_POSE
#if defined(STABILISED_POSE)
    float distanceToTarget = vDistanceBetween(TM.translation(), armLimbState.m_endTM.translation());
    float error = distanceToTarget / m_owner->data.length;
    // scaled so that dampingRatio is less affected if poseData.stiffnessScale is close to 1
    // TODO: rather than this line below, we should add a flag and parameters in order to control this dampingRatio scale.
    error *= maximum(0.0f, 1.0f - poseData.stiffnessScale) / 0.7f;
    error = clampValue(error, 0.0f, 1.0f);
    // blend damping ratio
    const float maxDampingRatio = 8.0f; // for when arm is far from target
    float dampingRatio = maxDampingRatio * error + (m_owner->data.normalDampingRatio * poseData.dampingRatioScale) * (1.0f - error);
    control.reinit(
      m_owner->data.normalStiffness * poseData.stiffnessScale,
      dampingRatio,
      m_owner->data.normalDriveCompensation * poseData.driveCompensationScale);
#else
    control.reinit(
      m_owner->data.normalStiffness * poseData.stiffnessScale,
      m_owner->data.normalDampingRatio * poseData.dampingRatioScale,
      m_owner->data.normalDriveCompensation * poseData.driveCompensationScale);
#endif
    control.setStrengthReductionTowardsEnd(poseData.strengthReductionTowardsEnd);
    control.setControlAmount(animateControl, 1.0f);

    Vector3 vel = armLimbState.m_rootTM.getRotatedVector(poseData.poseEndRelativeToRootVelocity);
    Vector3 angVel = armLimbState.m_rootTM.getRotatedVector(poseData.poseEndRelativeToRootAngularVelocity);
    control.setTargetPos(TM.translation(), 1.0f, vel);
    control.setTargetOrientation(TM, 1.0f, angVel);
    control.setGravityCompensation(poseData.gravityCompensation);
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawMatrix(TM, SCALE_DIST(0.5f));
      pDebugDrawInst->drawVector(TM.translation(), vel, Vector3(1.0f, 1.0f, 1.0f));
    }

    out.controlLowImpImportance = poseLIImp;
  }
}


//----------------------------------------------------------------------------------------------------------------------
const Module* ArmPose::getOwner() const
{
  return m_owner;
}

} // namespace eph
