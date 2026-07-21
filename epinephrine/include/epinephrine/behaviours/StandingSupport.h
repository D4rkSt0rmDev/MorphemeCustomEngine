#pragma once

// Standing support helpers: shared update/feedback logic for the arm and leg
// standing support modules (ported from Helpers/StandingSupport.h +
// StandingSupport.inl). The shared in/out/data structs are used by both
// ArmStandingSupport and LegStandingSupport.
//
// Deviation note: the SCALE_* dimensional scaling macros are replaced by
// direct DimensionalScaling member calls, since these are header templates.

#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/behaviours/BalanceParameters.h"
#include "epinephrine/behaviours/LimbControl.h"
#include "epinephrine/behaviours/LimbSharedState.h"
#include "epinephrine/math/MathUtils.h"

namespace eph
{

// Some globals that may get accessed during testing/tuning (defined in LegStandingSupport.cpp).
extern float g_supportForceMultipler;
extern float g_supportImplicitStiffness;

//----------------------------------------------------------------------------------------------------------------------
struct StandingSupportData
{
  /// Used to make support more keen to claim that it is supporting on the first update/feedback - so
  /// that there isn't one frame of unsupported (which would result in other behaviours trying to run)
  bool hasFeedbackRun = false;

  /// Used to differentiate between landing after a step and landing after a fall.
  bool lostContactWithGround = false;
};

//----------------------------------------------------------------------------------------------------------------------
struct StandingSupportUpdateInputs
{
  LimbTransform rootDesiredTM;  ///< Desired transform (world space) for the root of the limb
  float rootDesiredTMImportance = 0.0f;
  HandFootTransform endDesiredTM; ///< Desired transform (world space) for the end of the limb
  float endDesiredTMImportance = 0.0f;
  /// If the limb root should be stabilised (e.g. to provide additional compensation whilst stepping).
  float stabiliseRootAmount = 0.0f;
  /// Scaling on the strengths so that modules coordinating support etc can indicate if the
  /// actions need to be stronger/weaker depending on how many limbs are acting.
  float supportStrengthScale = 0.0f;
  float supportStrengthScaleImportance = 0.0f;
  /// If enabled, the support module will inform rest of network that it is externally supported.
  bool enableExternalSupport = false;
  float enableExternalSupportImportance = 0.0f;

  BalanceParameters balanceParameters;
  float balanceParametersImportance = 0.0f;

  Matrix34 balancePoseEndRelativeToRoot; ///< Balance pose
  float balancePoseEndRelativeToRootImportance = 0.0f;
};

//----------------------------------------------------------------------------------------------------------------------
struct StandingSupportOutputs
{
  LimbControl control;
  float controlImportance = 0.0f;
  bool useFullEndJointRange = false;
  float useFullEndJointRangeImportance = 0.0f;
};

//----------------------------------------------------------------------------------------------------------------------
struct StandingSupportFeedbackOutputs
{
  float supportAmount = 0.0f;         ///< How much the support is operating, 1 if support is operating
  Vector3 endSupportPoint{Vector3::InitZero};
  float endSupportPointImportance = 0.0f;
  bool supportedByConstraint = false;
  float lowerRootDistance = 0.0f;
  float lowerRootDistanceImportance = 0.0f;
};

//----------------------------------------------------------------------------------------------------------------------
// This takes the foot targetTM and modifies it so that if the foot endTM is already tilting more
// than allowedTiltMin in a certain direction, the returned TM will have a much restricted tilt in
// that direction (whilst still allowing tilt in other directions). This is to stop tilting the foot
// forwards, for example, if the foot is already tilting forwards, since it's not going to help
// supporting that character. The effect kicks in gradually between allowedTiltMin and
// allowedTiltMax (in radians).
//----------------------------------------------------------------------------------------------------------------------
inline Matrix34 getPlantedTargetTM(
  Matrix34& targetTM,
  const Matrix34& endTM,
  const Matrix34& floorTM,
  float allowedTiltMin, float allowedTiltMax)
{
  EPH_ASSERT(targetTM.isValidTM(0.05f));
  EPH_ASSERT(endTM.isValidTM(0.05f));
  EPH_ASSERT(floorTM.isValidTM(0.05f));

  // work in the floor TM reference frame
  Matrix34 floorTMInverse = floorTM;
  floorTMInverse.invertFast();
  // end transform in the frame of the floor (rotation only)
  Matrix34 endTMLocal = endTM * floorTMInverse;
  Vector3 endTMLocalRot = endTMLocal.toRotationVector();
  // desired end transform in the frame of the floor
  Matrix34 targetTMLocal = targetTM * floorTMInverse;
  Vector3 targetTMLocalRot = targetTMLocal.toRotationVector();

  if (endTMLocalRot.magnitude() > 0.0f)
  {
    Vector3 endTMLocalRotDir = endTMLocalRot;
    float endAngle = endTMLocalRotDir.normaliseGetLength();
    if (endAngle > allowedTiltMin)
    {
      float d = targetTMLocalRot.dot(endTMLocalRotDir);
      // fraction that the current tilt is between min and max
      float frac = clampValue((endAngle - allowedTiltMin) / (allowedTiltMax - allowedTiltMin), 0.0f, 1.0f);
      float targetTilt = frac * allowedTiltMax + (1.0f - frac) * d;
      float extra = d - targetTilt;
      if (extra > 0.0f)
        targetTMLocalRot -= extra * endTMLocalRotDir;
    }
  }
  targetTMLocal.fromRotationVector(targetTMLocalRot);
  Matrix34 plantedTM = targetTMLocal * floorTM;
  return plantedTM;
}

//----------------------------------------------------------------------------------------------------------------------
template<typename OwnerType>
inline void updateStandingSupport(
  OwnerType& owner,
  StandingSupportUpdateInputs& in, StandingSupportOutputs& out, StandingSupportData& data,
  const ArmAndLegLimbSharedState& limbState,
  DebugInterface* pDebugDrawInst)
{
  const DimensionalScaling& scaling = owner.data.dimensionalScaling;

  if (!limbState.m_isConstrained && in.enableExternalSupportImportance > 0.0f &&
    !in.enableExternalSupport)
  {
    return;
  }

  // Always apply at least just a tiny support amount (which may be overridden) so that legs don't
  // go completely floppy just because they've come off the ground.
  float endOnGroundAmount = clampValue(owner.data.endOnGroundAmount, 0.05f, 1.0f);

  if (owner.data.endGroundCollidingTime < -scaling.scaleTime(1.0f))
  {
    data.lostContactWithGround = true;
  }

  if (in.rootDesiredTMImportance > 0.0f)
  {
    Matrix34 rootDesiredTM = in.rootDesiredTM;
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawMatrix(rootDesiredTM, scaling.scaleDist(1.0f));
    }

    const LimbTransform& rootTM = limbState.m_rootTM;
    const HandFootTransform& endTM = limbState.m_endTM;

    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawVector(
        limbState.m_endContact.lastPosition,
        limbState.m_endContact.lastNormal,
        Vector3(0.7f, 0.5f, 1.0f));
    }

    // Rather than use the actual foot transform, work out where it would be if it were really
    // planted on the floor. This defines a coordinate frame on (perhaps floating above) the floor,
    // aligned along the length of the foot.
    Vector3 floorNormal;
    if (limbState.m_endContact.inContact)
    {
      floorNormal = limbState.m_endContact.lastNormal;
      // Don't use the actual floor position because this tends to be below the feet when they tilt,
      // and that just makes the tilting problem worse!
    }
    else
    {
      floorNormal = owner.m_owner->data.up;
    }
    HandFootTransform floorTM;
    floorTM.createFromNormalAlignedByPoint(floorNormal, endTM.pointDirection(), endTM.translation());

    // Really just want to do "root" control, keeping the foot where it is. However, not convinced that works
    // too well - so convert to doing "end" control. Another reason for doing this is to avoid tilting our foot
    // further than necessary - i.e. if it's already tilted in a direction off the floor, don't tilt
    // any more in that direction.

    Matrix34 endDesiredTM;
    float strengthScale = 1.0f;
    float importance = 1.0f;
    float supportForceMultiplier = g_supportForceMultipler;
    float implicitStiffness = g_supportImplicitStiffness;

    // We know that our root is the same as the spine root
    Matrix34 rootDesiredTMInverse(rootDesiredTM);
    rootDesiredTMInverse.invertFast();
    endDesiredTM = floorTM * rootDesiredTMInverse * rootTM;

    if (in.supportStrengthScaleImportance > 0.0f)
    {
      strengthScale *= in.supportStrengthScale;
    }

    // Prevent the target pushing a tilted foot even further. Switching this feature/ability off is
    // useful when debugging. When strengthScale is greater allow bigger foot deviations - seems to
    // be needed for one-foot balancing.
    endDesiredTM = getPlantedTargetTM(
      endDesiredTM, endTM, floorTM,
      degreesToRadians(2.0f) * strengthScale,
      degreesToRadians(5.0f) * strengthScale);

    // If the feet lift off the ground then just move them back to the balance pose ready to support again
    if (endOnGroundAmount < 1.0f)
    {
      if (in.balancePoseEndRelativeToRootImportance > 0.0f)
      {
        importance = endOnGroundAmount;
        endDesiredTM = in.balancePoseEndRelativeToRoot * rootTM;
      }
      else
      {
        importance = 0.0f;
      }
    }

    // Reduce limb strength if end has lost contact with ground.
    if (data.lostContactWithGround)
    {
      implicitStiffness = owner.data.endGroundCollidingTime / scaling.scaleTime(1.0f);
      if (implicitStiffness < 0.0f)
      {
        implicitStiffness = 0.0f;
      }
      else if (implicitStiffness > 1.0f)
      {
        implicitStiffness = 1.0f;
        data.lostContactWithGround = false;
      }

      implicitStiffness *= g_supportImplicitStiffness;
      // 1 is the default SFM anyway - it kicks in when the limb claims to be supporting
      supportForceMultiplier = g_supportForceMultipler * implicitStiffness;
    }

    // Could multiply this by strengthScale, but that multiplies up the strengthScale effect too
    // much. GC is already limited by the stiffness. Multiplying by strengthScale results in an odd
    // condition where as soon as the balanceWeakness > 0.5 he loses almost all strength. However,
    // we need to multiply since if we don't we end up in the situation where we output zero
    // strength with non-zero importance!
    float weight = clampValue(in.rootDesiredTMImportance * strengthScale, 0.0f, 1.0f);
    if (weight == 0.0f)
      return;

    LimbControl& control = out.control;

    float stiffness = clampValue(endOnGroundAmount * owner.data.normalStiffness * strengthScale,
      0.0f, owner.m_owner->data.maxStiffness);

    // Note that the drive compensation is set to 0 because otherwise the "floaty" bug occurs when
    // we run with small timesteps, leading to the stepping leg getting pushed out as he steps, and
    // balance becomes pretty bad.
    control.reinit(
      stiffness,
      owner.data.normalDampingRatio,
      owner.data.normalDriveCompensation * 0.0f);
    control.setTargetPos(endDesiredTM.translation(), importance);
    control.setTargetOrientation(endDesiredTM, importance);
    // used to be proportional to weight, but GC was mainly boolean anyway, so this is v close to the same
    control.setGravityCompensation(1.0f);
    control.setEndSupportAmount(endOnGroundAmount);

    control.setSupportForceMultiplier(supportForceMultiplier);
    control.setImplicitStiffness(implicitStiffness);

    control.setControlAmount(standingSupportControl, 1.0f);

    if (in.stabiliseRootAmount > 0.0f)
    {
      Quat pelvisOrientation = rootTM.toQuat();
      Vector3 pelvisAngularVelocity = limbState.m_rootData.angularVelocity;
      Vector3 targetPelvisAngularVelocity = pelvisAngularVelocity * (-in.stabiliseRootAmount);
      control.setExpectedRootOrientationForTarget(pelvisOrientation, 1.0f, targetPelvisAngularVelocity);
    }

    out.controlImportance = weight;
    out.useFullEndJointRange = true;
    out.useFullEndJointRangeImportance = weight;

    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawMatrix(endTM, scaling.scaleDist(0.5f));
      pDebugDrawInst->drawMatrix(endDesiredTM, scaling.scaleDist(0.25f));
      pDebugDrawInst->drawMatrix(floorTM, scaling.scaleDist(0.1f));
      pDebugDrawInst->drawLine(endTM.translation(), endDesiredTM.translation(), Vector3(0.0f, 1.0f, 1.0f));
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
template<typename OwnerType, typename FeedOutType>
inline void feedbackStandingSupport(
  OwnerType& owner,
  StandingSupportUpdateInputs& in,
  StandingSupportData& data,
  const ArmAndLegLimbSharedState& limbState,
  FeedOutType& feedOut,
  float& controlAmount)
{
  if (!limbState.m_isConstrained &&
    in.enableExternalSupportImportance > 0.0f && !in.enableExternalSupport)
  {
    return;
  }

  float constrainedAmount = (float) limbState.m_isConstrained;
  float endFixedAmount = maximum(owner.data.endOnGroundAmount, constrainedAmount);
  endFixedAmount = maximum(endFixedAmount, limbState.m_externalSupportAmount);
  float supportingAmount = endFixedAmount;

  if (limbState.m_externalSupportAmount == 0.0f && !limbState.m_isConstrained)
  {
    supportingAmount *= in.rootDesiredTMImportance;
    if (in.supportStrengthScaleImportance > 0.0f)
      supportingAmount *= in.supportStrengthScale;
    supportingAmount = clampValue(supportingAmount, 0.0f, 1.0f);

    if (!limbState.m_endContact.inContact)
    {
      float lowerRootDistance = in.balanceParameters.lowerPelvisDistanceWhenFootLifts *
        (1.0f - owner.data.endOnGroundAmount) *
        in.rootDesiredTMImportance;
      feedOut.lowerRootDistance = lowerRootDistance;
      feedOut.lowerRootDistanceImportance = 1.0f;
    }
  }

  // On the first feedback pretend that we were asked to support! This should stop other modules
  // kicking in like freefall, grab etc. Also, if we were previously supported externally (e.g.
  // using partial/full body HK) then we probably weren't receiving any collision info. That would
  // mean on the first update that follows we wouldn't know about the ground, and would do a
  // one-frame swing, which looks terrible. It's better to assume that we are on the ground, which
  // at its worst will enable the balancer and prevent immediate swing etc.
  if (!data.hasFeedbackRun)
  {
    data.hasFeedbackRun = true;
    supportingAmount = 1.0f;
  }
  if (limbState.m_externalSupportAmount > 0.0f)
    data.hasFeedbackRun = false;
  supportingAmount = clampValue(supportingAmount, 0.0f, 1.0f);

  controlAmount = supportingAmount; // default, e.g. for standing there is usually full control of pelvis
  if (limbState.m_isConstrained) // for hanging
  {
    // since control amounts are purposely summed in the body section this means that more limbs
    // controlling will provide a larger control amount currently the 0.25 roughly represents the
    // arm's stiffness but I should make it scale with the chosen arm stiffness.
    controlAmount *= 0.25f;
  }
  feedOut.supportAmount = supportingAmount;

  if (in.enableExternalSupport &&
    (limbState.m_externalSupportAmount > 0.0f || limbState.m_isConstrained))
  {
    feedOut.supportedByConstraint = true;
  }

  // The foot support point can be used by things like the support polygon
  float imp = maximum(supportingAmount, endFixedAmount);
  feedOut.endSupportPoint = limbState.m_endTM.translation();
  feedOut.endSupportPointImportance = imp;
}

} // namespace eph
