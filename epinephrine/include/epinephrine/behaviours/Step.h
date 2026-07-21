#pragma once

// Step helpers: shared update/feedback logic for the arm and leg step modules
// (ported from Helpers/Step.h + Step.inl). The shared in/out/feedOut/data
// structs are used by both ArmStep and LegStep; the template functions are
// instantiated with the owning limb module (Arm or Leg).
//
// Deviation note: the SCALE_* dimensional scaling macros are replaced by
// explicit eph::scale* calls on the owning limb module's dimensional scaling,
// since these are header templates (the macros rely on a per-file
// SCALING_SOURCE).

#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/behaviours/LimbControl.h"
#include "epinephrine/behaviours/LimbSharedState.h"
#include "epinephrine/behaviours/StepParameters.h"
#include "epinephrine/math/MathUtils.h"

namespace eph
{

enum StepType { stepTypeArm, stepTypeLeg };

//----------------------------------------------------------------------------------------------------------------------
struct StepData
{
  // These are calculated during the feedback
  Vector3 averageOtherEndPos;
  Vector3 stepTargetPos;

  // These are calculated during the update
  bool isStepping = false;
  bool isDoingRecoveryStep = false;
  bool hasEndLeftGround = false;
  Matrix34 recoveryStepTarget;
  float stepTime = 0.0f;
  // These are calculated just once at the start of the step and then don't change
  Vector3 stepStartDelta;
  Vector3 stepDir;
  float stepLength = 0.0f;
};

//----------------------------------------------------------------------------------------------------------------------
struct StepUpdateInputs
{
  StepParameters stepParameters;
  float stepParametersImportance = 0.0f;
  Vector3 averageEndContactNormal{Vector3::InitZero};
  float averageEndContactNormalImportance = 0.0f;
  bool allowStep = false;
  LimbTransform supportTM;
  float supportTMImportance = 0.0f;
  Vector3 groundVelocity{Vector3::InitZero};
  bool enableStep = false;
  bool evaluateStep = false;
  Matrix34 recoveryStepTarget;
  float recoveryStepTargetImportance = 0.0f;

  Matrix34 standingPoseEndRelativeToSupport[NetworkConstants::networkMaxNumLegs];
  float standingPoseEndRelativeToSupportImportance[NetworkConstants::networkMaxNumLegs] = {};
  Matrix34 averageStandingPoseEndRelativeToSupport;
  float averageStandingPoseEndRelativeToSupportImportance = 0.0f;
};

//----------------------------------------------------------------------------------------------------------------------
struct StepOutputs
{
  LimbControl control;
  float controlImportance = 0.0f;
  bool useFullEndJointRange = false;
  float useFullEndJointRangeImportance = 0.0f;
};

//----------------------------------------------------------------------------------------------------------------------
struct StepFeedbackOutputs
{
  bool isStepping = false;
  bool isSteppingBeingSuppressed = false;
  bool isDoingRecoveryStep = false;
  float stepLength = 0.0f;
  float stepLengthImportance = 0.0f;
  float lowerRootDistance = 0.0f;
  float lowerRootDistanceImportance = 0.0f;
  Vector3 stepDir{Vector3::InitZero};
  float stepDirImportance = 0.0f;
  float stepFraction = 0.0f; ///< Approximately how far through the step (will be 0 if not stepping)
  float stepFractionImportance = 0.0f;
};

//----------------------------------------------------------------------------------------------------------------------
template<typename OwnerType>
inline void updateStep(
  OwnerType& owner,
  StepUpdateInputs& in, StepOutputs& out, StepData& data,
  float timeStep,
  StepType stepType,
  DebugInterface* pDebugDrawInst)
{
  if (!in.enableStep)
    return;

  (void)pDebugDrawInst; // avoid compiler warning/error

  const DimensionalScaling& scaling = owner.data.dimensionalScaling;

  // Monopeds don't step
  uint32_t numLimbs = stepType == stepTypeLeg ? owner.m_owner->data.numLegs : owner.m_owner->data.numArms;
  if (numLimbs <= 1)
    return;

  const ArmAndLegLimbSharedState& limbState = (stepType == stepTypeLeg)
    ? owner.m_owner->data.legLimbSharedStates[owner.data.childIndex]
    : owner.m_owner->data.armLimbSharedStates[owner.data.childIndex];

  EPH_ASSERT(in.stepParametersImportance != 0.0f);
  const StepParameters& sp = in.stepParameters;

  bool allowStep = in.allowStep;

  bool doRecoveryStep = in.recoveryStepTargetImportance > 0.0f;
  // Continue to step even if it's not "allowed" if doing a recovery step... but only when
  // attempting to balance.
  allowStep |= doRecoveryStep || (data.isDoingRecoveryStep && in.supportTMImportance > 0.0f);

  // Now check if we're actually going to step
  if (!allowStep)
  {
    data.isStepping = false;
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawPoint(data.stepTargetPos, scaling.scaleDist(0.3f), Vector3(0.0f, 0.0f, 0.0f));
    }
    return;
  }

  // Use the floor normal in some calculations
  const Vector3 floorNormal =
    (in.averageEndContactNormalImportance > 0.0f) ? in.averageEndContactNormal : owner.m_owner->data.up;

  const HandFootTransform& currentEndTM = limbState.m_endTM;
  const LimbTransform& currentRootTM = limbState.m_rootTM;

  if (!data.isStepping)
  {
    // Start the step
    data.isStepping = true;
    data.hasEndLeftGround = false;
    data.stepTime = 0.0f;
    data.isDoingRecoveryStep = doRecoveryStep;
    if (doRecoveryStep)
      data.recoveryStepTarget = in.recoveryStepTarget;
  }
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(data.stepTargetPos, scaling.scaleDist(0.3f), Vector3(1.0f, 1.0f, 0.0f));
  }

  const float stepUpDistance = sp.stepUpDistance;
  const float stepDownDistance = sp.stepDownDistance;

  const Vector3& currentEndPos = currentEndTM.translation();
  float horDistFromStart = vDot(currentEndPos - (data.averageOtherEndPos + data.stepStartDelta), data.stepDir);

  // lift the end up...
  float stepAimHeight = stepUpDistance * (data.stepLength - horDistFromStart) / data.stepLength;
  if (data.hasEndLeftGround)
  {
    // ...and push it down - ramp up the amount as it approaches the target
    stepAimHeight -= stepDownDistance * sqr(horDistFromStart / data.stepLength);
    // Avoid hovering feet
    stepAimHeight -= sp.stepDownSpeed * data.stepTime;

    // Reduce the lift for small steps
    if (stepAimHeight > 0.0f)
    {
      stepAimHeight *= data.stepLength / sp.maxStepLength;
    }
  }

  // endTargetPos is where we actually aim for, since we don't want to push the end forward/back
  // until it's actually off the floor. Also, the step ends when we're pushing the end down and
  // it touches the floor. Also, we will want a smooth transition to static balance, so we
  // should aim to position/orientate the end so that it will be trying to place the pelvis in
  // the right place when it is planted too.
  Vector3 endTargetPos = data.stepTargetPos + floorNormal * stepAimHeight;

  // When aiming below the ground move the target forward to reduce the chances of under-stepping.
  if (stepAimHeight < 0.0f)
    endTargetPos -= data.stepDir * stepAimHeight * 0.25f;

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(data.averageOtherEndPos + data.stepStartDelta, scaling.scaleDist(0.1f), Vector3(0.0f, 0.0f, 1.0f));
    pDebugDrawInst->drawPoint(data.averageOtherEndPos, scaling.scaleDist(0.1f), Vector3(0.0f, 1.0f, 1.0f));
  }

  if (!data.hasEndLeftGround && owner.data.endOnGroundAmount < 1.0f)
  {
    data.hasEndLeftGround = true;
  }

  // Check for stepping foot landing, which ends the step. Also end the step if the foot never left the ground.
  if ((data.hasEndLeftGround || stepAimHeight < 0.0f) && owner.data.endGroundCollidingTime > 0.0f)
  {
    // Don't stop the step if it's just catching momentarily on the ground - i.e. if it's still
    // moving relative to the floor
    float velInStepDir = (limbState.m_endData.velocity - in.groundVelocity).dot(data.stepDir);
    if (velInStepDir < scaling.scaleVel(0.1f))
    {
      data.isStepping = false;
      data.isDoingRecoveryStep = false;
      data.stepLength = 0.0f;
      return;
    }
  }

  // Set the control compensation to 0 when on the ground - so that catching the foot at the start
  // doesn't flip the character.
  float compensationMultiplier = 0.0f;
  if (owner.data.endOnGroundAmount < 1.0f && stepAimHeight > 0.0f)
    compensationMultiplier = 1.0f;

  float strengthScale = sp.strengthScale;
  if (stepType == stepTypeArm)
  {
    strengthScale *= (1.0f - sp.stepWeaknessPerArm[owner.data.childIndex]);
  }
  else
  {
    strengthScale *= (1.0f - sp.stepWeaknessPerLeg[owner.data.childIndex]);
  }

#if 0
  /// Reduce the damping for large steps as otherwise we tend to drag
  const float maxStepLength = sp.maxStepLength;
  float dampingScale = clampValue(1.0f - data.stepLength / maxStepLength, 0.7f, 1.0f);
#else
  float dampingScale = 1.0f;
#endif
  dampingScale *= sp.dampingRatioScale;

  LimbControl& control = out.control;

  control.reinit(
    owner.data.normalStiffness * strengthScale,
    owner.data.normalDampingRatio * dampingScale,
    owner.data.normalDriveCompensation * compensationMultiplier);

  // We're aiming for a world position, so we could adjust our target so that the IK will reach it
  // after the physics step, assuming the root moves at its current velocity. However, it doesn't
  // really improve/change the result.
  control.setTargetPos(endTargetPos, 1.0f);

  // Compensate for motion of pelvis. This makes a big difference to the balance result. However,
  // compensating for the linear velocity makes things worse.
  control.setExpectedRootForTarget(
    currentRootTM, 1,
    Vector3(Vector3::InitZero),
    limbState.m_rootData.angularVelocity);

  // Set the foot target orientation
  if (data.isDoingRecoveryStep && in.supportTMImportance > 0.0f)
  {
    control.setTargetOrientation(data.recoveryStepTarget.toQuat(), sp.orientationWeight);
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawMatrix(
        Matrix34(data.recoveryStepTarget.toQuat(), endTargetPos), scaling.scaleDist(sp.orientationWeight));
    }
  }
  else
  {
    // Make the end normal follow an arc around the root
    Vector3 endTargetNormal = currentRootTM.translation() - endTargetPos;
    // Blend the normal back to vertical (relative to floor) too. This is needed partly because the
    // root may be horizontally offset (e.g. the zombie) - really we want to arc around the point
    // above the foot in the balance pose.
    endTargetNormal += floorNormal * sp.alignFootToFloorWeight;
    endTargetNormal.normalise();

    // If stepping forwards align feet with the step direction, if backwards then align opposite to
    // the step direction.
    HandFootTransform endTM;
    if (currentRootTM.frontDirection().dot(data.stepDir) > sp.steppingDirectionThreshold)
    {
      endTM.createFromNormalAlignedByPoint(endTargetNormal, data.stepDir);
    }
    else
    {
      endTM.createFromNormalAlignedByPoint(endTargetNormal, data.stepDir * -1.0f);
    }
    Quat endTargetOrient = endTM.toQuat();

    float orientationWeight = sp.orientationWeight;
    control.setTargetOrientation(endTargetOrient, orientationWeight);

    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawMatrix(Matrix34(endTargetOrient, endTargetPos), scaling.scaleDist(orientationWeight));
    }
  }

  control.setGravityCompensation(sp.gravityCompensation);
  control.setEndSupportAmount(0.0f);
  control.setImplicitStiffness(sp.steppingImplicitStiffness);
  control.setControlAmount(stepControl, 1.0f);
  if (stepAimHeight > 0.0f)
    control.setTargetDeltaStep(sp.IKSubstep);

  control.setCollisionGroupIndex((float) sp.collisionGroupIndex);
  // Increase the skin width to pretty well ensure that a contact record with the ground is
  // maintained throughout the step - this will prevent penetration when the stepping foot lands.
  control.setSkinWidthIncrease(scaling.scaleDist(0.2f));

  out.controlImportance = 1.0f;
  out.useFullEndJointRange = true;
  out.useFullEndJointRangeImportance = 1.0f;

  data.stepTime += timeStep;
}

//----------------------------------------------------------------------------------------------------------------------
// Projects point onto the plane passing through planePoint and with a normal planeNormal
inline Vector3 getPointProjectedOntoPlane(
  const Vector3& point,
  const Vector3& planeNormal,
  const Vector3& planePoint)
{
  return planePoint + (point - planePoint).getComponentOrthogonalToDir(planeNormal);
}

//----------------------------------------------------------------------------------------------------------------------
// Moves the step target out of the exclusion zone. Returns false if stepping should be prevented (i.e. the
// foot is already in the exclusion zone and would want to step further into it.
inline bool applyExclusionPlane(
  const Vector3& plane,
  const Matrix34& currentEndTM,
  StepFeedbackOutputs& feedOut,
  StepData& data,
  float deadZoneDist,
  DebugInterface* pDebugDrawInst,
  const DimensionalScaling& scaling)
{
  float targetDistanceIntoExclusionZone = plane.dot(data.stepTargetPos) + plane.w;
  float endDistanceIntoExclusionZone = plane.dot(currentEndTM.translation()) + plane.w;
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(currentEndTM.translation() - plane * endDistanceIntoExclusionZone,
      plane, Vector3(1.0f, 0.0f, 0.0f));
    pDebugDrawInst->drawPoint(currentEndTM.translation() - plane * endDistanceIntoExclusionZone,
      scaling.scaleDist(0.1f), Vector3(1.0f, 0.0f, 0.0f));
  }
  // Prevent stepping in to the exclusion zone at all if in the dead zone
  if (!data.isStepping &&
    targetDistanceIntoExclusionZone > endDistanceIntoExclusionZone &&
    endDistanceIntoExclusionZone > - deadZoneDist)
  {
    // Prevent step starting entirely
    feedOut.isSteppingBeingSuppressed = true;
    return false;
  }
  else if (targetDistanceIntoExclusionZone > 0.0f && endDistanceIntoExclusionZone < 0.0f)
  {
    // Limit step target from going into it when the foot is outside the exclusion zone.
    feedOut.isSteppingBeingSuppressed = true;
    data.stepTargetPos -= plane * targetDistanceIntoExclusionZone;
  }
  else if (endDistanceIntoExclusionZone > 0.0f && targetDistanceIntoExclusionZone > endDistanceIntoExclusionZone)
  {
    // Limit stepping further in when the foot is already inside the exclusion zone
    feedOut.isSteppingBeingSuppressed = true;
    data.stepTargetPos -= plane * (targetDistanceIntoExclusionZone - endDistanceIntoExclusionZone);
  }
  return true;
}

//----------------------------------------------------------------------------------------------------------------------
template<typename OwnerType>
inline void feedbackStep(
  OwnerType& owner,
  StepUpdateInputs& in,
  StepFeedbackOutputs& feedOut,
  StepData& data,
  const Vector3& avgOfEndPositions,
  float EPH_UNUSED(timeStep),
  StepType stepType,
  DebugInterface* pDebugDrawInst)
{
  // Early out if the balancer doesn't want us to evaluate the stepping, and we're not already
  // stepping (if we're already stepping then the balancer may not be interested in our feedback
  // output, but we still need to run to update the step. If it wants us to stop stepping then we'll
  // detect that with enableStep).
  //if (!in.evaluateStep && !data.isStepping)
  //  return;

  if (!in.enableStep)
    return;

  const DimensionalScaling& scaling = owner.data.dimensionalScaling;

  // Monopeds don't step
  uint32_t numLimbs = stepType == stepTypeLeg ? owner.m_owner->data.numLegs : owner.m_owner->data.numArms;
  if (numLimbs <= 1)
    return;

  const ArmAndLegLimbSharedState& limbState = (stepType == stepTypeLeg)
    ? owner.m_owner->data.legLimbSharedStates[owner.data.childIndex]
  : owner.m_owner->data.armLimbSharedStates[owner.data.childIndex];

  EPH_ASSERT(in.stepParametersImportance != 0.0f);
  const StepParameters& sp = in.stepParameters;

  const HandFootTransform& currentEndTM = limbState.m_endTM;
  const LimbTransform& currentRootTM = limbState.m_rootTM;

  // Prevent and abort stepping if the legs have "collapsed"
  if (owner.data.endOnGroundAmount >= 1.0f)
  {
    float footToRootDist = (currentEndTM.translation() - currentRootTM.translation()).magnitude();
    float rootDownSpeed = limbState.m_rootData.velocity.dot(owner.m_owner->data.down);
    float limbLengthToAbort = sp.limbLengthToAbort;
    float rootDownSpeedToAbort = sp.rootDownSpeedToAbort;
    if (
      footToRootDist < limbLengthToAbort &&
      rootDownSpeed > rootDownSpeedToAbort
      )
    {
      data.isStepping = false;
      feedOut.isSteppingBeingSuppressed = true;
      return;
    }
  }

  // Do some adjustment if on slopes - e.g. we want to take bigger steps
  const Vector3 floorNormal =
    (in.averageEndContactNormalImportance > 0.0f) ? in.averageEndContactNormal : owner.m_owner->data.up;

  // We assume that if we are stepping then all the other feet are pretty much stably planted on the
  // ground.
  data.averageOtherEndPos =
    (avgOfEndPositions * (float) numLimbs - currentEndTM.translation()) / (numLimbs - 1.0f);

  if (data.isDoingRecoveryStep)
  {
    data.stepTargetPos = data.recoveryStepTarget.translation();
  }
  else
  {
    // Direction of stepping - 1 is fwd, 0 is back
    Vector3 COMVelRelGround = owner.m_owner->data.bodyLimbSharedState.m_dynamicState.getVelocity() - in.groundVelocity;
    Vector3 COMVelRelGroundDir = COMVelRelGround.getNormalised();
    float fwdMotionAmount = COMVelRelGroundDir.dot(currentRootTM.frontDirection());
    fwdMotionAmount = (fwdMotionAmount + 1.0f) * 0.5f; // 1 is forward, 0 is back

    // Calculate the step target
    float COMPredictionTimeForward = sp.stepPredictionTimeForward;
    float COMPredictionTimeBackward = sp.stepPredictionTimeBackward;
    float COMPredictionTime = COMPredictionTimeForward * fwdMotionAmount +
      COMPredictionTimeBackward * (1.0f - fwdMotionAmount);

    Vector3 COMPos = owner.m_owner->data.bodyLimbSharedState.m_dynamicState.getPosition();

    // Move it in the direction that the character will likely fall during the step based on the
    // natural standing pose.
    // If there is no pose then give up - it's because we're not balancing anyway
    if (in.standingPoseEndRelativeToSupportImportance[owner.data.childIndex] == 0.0f)
    {
      return;
    }
    Vector3 extraPoseOffset =
        in.standingPoseEndRelativeToSupport[owner.data.childIndex].translation() -
        in.averageStandingPoseEndRelativeToSupport.translation();

    extraPoseOffset = in.supportTM.getRotatedVector(extraPoseOffset);

    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawPoint(in.supportTM.translation() + extraPoseOffset,
        scaling.scaleDist(1.0f), Vector3(0.25f, 0.25f, 0.25f));
    }

    extraPoseOffset = extraPoseOffset.getComponentOrthogonalToDir(owner.m_owner->data.up);
    float extraPoseAmount = sp.footSeparationFraction;
    extraPoseOffset *= extraPoseAmount;

    // Calculate the step target position
    data.stepTargetPos = COMPos + extraPoseOffset + COMVelRelGround * COMPredictionTime;
  }

  // Place it "vertically" at the height of the average of the other feet
  data.stepTargetPos = getPointProjectedOntoPlane(data.stepTargetPos, owner.m_owner->data.up, data.averageOtherEndPos);
  // and then project onto the slope
  data.stepTargetPos = getPointProjectedOntoPlane(data.stepTargetPos, floorNormal, data.averageOtherEndPos);

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(data.stepTargetPos, scaling.scaleDist(0.1f), Vector3(0.0f, 1.0f, 1.0f));
  }

  // Prevent excessive steps relative to the other end, or steps that would finish with the feet too
  // close.
  const float maxStepLength = sp.maxStepLength;

  Vector3 targetDeltaFromOtherEnd = data.stepTargetPos - data.averageOtherEndPos;
  float origLen = targetDeltaFromOtherEnd.magnitude();
  if (origLen > maxStepLength)
    targetDeltaFromOtherEnd *= maxStepLength / origLen;
  data.stepTargetPos = data.averageOtherEndPos + targetDeltaFromOtherEnd;

  // Clamp the step target according to the exclusion plane.
  if (sp.exclusionPlane.magnitudeSquared() > 0.0f)
  {
    const float deadZoneDist = scaling.scaleDist(0.3f);
    if (!applyExclusionPlane(sp.exclusionPlane, currentEndTM, feedOut, data, deadZoneDist, pDebugDrawInst, scaling))
    {
      return;
    }
  }

  // Optionally reduce foot crossing by setting up an exclusion plane based on the location of the
  // other foot (feet).
  if (sp.suppressFootCrossing)
  {
    // NOTE: faithful to the reference, which uses the average _leg_ default pose here even when
    // stepping with the arms.
    const Vector3& averageOfDefaultEndsRelRoot =
      owner.m_owner->data.averageLegDefaultPoseEndRelativeToRoot.translation();
    const Vector3 defaultEndRelRoot =
      owner.m_owner->data.defaultPoseEndsRelativeToRoot[owner.data.limbNetworkIndex].translation();
    Vector3 otherFootPlane = currentRootTM.getRotatedVector(averageOfDefaultEndsRelRoot - defaultEndRelRoot);
    otherFootPlane = otherFootPlane.getComponentOrthogonalToDir(owner.m_owner->data.up);
    otherFootPlane.normalise();

    Vector3 point = data.averageOtherEndPos - otherFootPlane * sp.footCrossingOffset;
    otherFootPlane.w = -point.dot(otherFootPlane);
    if (!applyExclusionPlane(otherFootPlane, currentEndTM, feedOut, data, 0.0f, pDebugDrawInst, scaling))
    {
      return;
    }
  }

  if (!data.isStepping)
  {
    // Don't modify whilst stepping
    data.stepStartDelta = currentEndTM.translation() - data.averageOtherEndPos;
    data.stepDir = data.stepTargetPos - currentEndTM.translation();
    data.stepDir = data.stepDir.getComponentOrthogonalToDir(floorNormal);
    data.stepLength = data.stepDir.normaliseGetLength();
  }
  else
  {
    float horDistFromStart = vDot(
      currentEndTM.translation() - (data.averageOtherEndPos + data.stepStartDelta), data.stepDir);
    float stepFraction = horDistFromStart / data.stepLength;
    feedOut.stepFraction = clampValue(stepFraction, 0.0f, 1.0f);
    feedOut.stepFractionImportance = 1.0f;
  }
  data.stepDir = data.stepTargetPos - (data.averageOtherEndPos + data.stepStartDelta);
  data.stepDir = data.stepDir.getComponentOrthogonalToDir(floorNormal);
  data.stepDir.normalise();

  feedOut.isStepping = data.isStepping;
  feedOut.isDoingRecoveryStep = data.isDoingRecoveryStep;
  feedOut.stepDir = data.stepDir;
  feedOut.stepDirImportance = 1.0f;

  // Lower the pelvis when stepping so that the stance legs bends a little.
  if (data.isStepping)
  {
    float lowerRootDistance = data.stepLength * sp.lowerPelvisAmount;

    // Recalculate the heights of the target based on the normal of the surface the standing end is
    // currently on. Project up/down onto that plane. Since we're only using contacts to know about
    // the floor we can't calculate an accurate step target normal/position - we'd need to enable
    // environment awareness probes to do this (which would be expensive).

    // Request that the pelvis lowers when stepping down hill
    float lowerRootDistanceSlope = (data.averageOtherEndPos - data.stepTargetPos).dot(owner.m_owner->data.up);

    feedOut.lowerRootDistance = lowerRootDistance + lowerRootDistanceSlope;
    feedOut.lowerRootDistanceImportance = 1.0f;
  }

  // Only produce feed output if we were asked for it - otherwise this limb will have an "advantage"
  // just as we stop stepping, and it will tend to get chosen to step immediately.
  if (in.evaluateStep)
  {
    feedOut.stepLength = data.stepLength;
    feedOut.stepLengthImportance = 1.0f;
  }
}

} // namespace eph
