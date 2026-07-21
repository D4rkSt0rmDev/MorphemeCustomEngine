#pragma once

// Balance parameters types: shared behaviour-network types controlling the
// standing support and balance assistance behaviour.

#include <cstring>

#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/math/Vector3.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
struct BalanceParameters
{
  float footBalanceAmount;
  float decelerationAmount;
  float maxAngle;
  float footLength;
  float lowerPelvisDistanceWhenFootLifts;

  float balanceWeaknessPerLeg[NetworkConstants::networkMaxNumLegs];
  float balanceWeaknessPerArm[NetworkConstants::networkMaxNumArms];

  float supportPointWeightingPerLeg[NetworkConstants::networkMaxNumLegs];
  float supportPointWeightingPerArm[NetworkConstants::networkMaxNumArms];

  float supportFwdOffset;
  float supportRightOffset;
  float supportFwdRange;
  float supportSideRange;
  float supportRangeTimescale;

  float steppingDirectionThreshold;
  float spinAmount;
  float spinThreshold;

  BalanceParameters()
  {
    memset(&balanceWeaknessPerLeg[0], 0, sizeof(balanceWeaknessPerLeg));
    memset(&balanceWeaknessPerArm[0], 0, sizeof(balanceWeaknessPerArm));
    for (size_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
      supportPointWeightingPerLeg[i] = 1.0f;
    for (size_t i = 0; i < NetworkConstants::networkMaxNumArms; ++i)
      supportPointWeightingPerArm[i] = 1.0f;
    footBalanceAmount = 0.0f;
    decelerationAmount = 0.0f;
    maxAngle = 0.0f;
    footLength = 0.0f;
    spinAmount = 0.0f;
    spinThreshold = 0.25f;
    lowerPelvisDistanceWhenFootLifts = 0.0f;
    steppingDirectionThreshold = 0.0f;
    // NOTE: the reference constructor leaves the support range fields uninitialised (they are always
    // written by the behaviour interface); here we zero them since modules own their inputs by value.
    supportFwdOffset = 0.0f;
    supportRightOffset = 0.0f;
    supportFwdRange = 0.0f;
    supportSideRange = 0.0f;
    supportRangeTimescale = 0.0f;
  }
};

//----------------------------------------------------------------------------------------------------------------------
struct BalanceAssistanceParameters
{
  Vector3 targetVelocity;

  float reduceAssistanceWhenFalling;
  float orientationAssistanceAmount;
  float positionAssistanceAmount;
  float velocityAssistanceAmount;
  float maxAngularAccelerationAssistance;
  float maxLinearAccelerationAssistance;
  float chestToPelvisRatio;
  bool useCounterForceOnFeet;

  // NOTE: the reference type has no constructor (the behaviour interface always writes the values);
  // here we zero-initialise for the same reason as above.
  BalanceAssistanceParameters()
  {
    targetVelocity.setToZero();
    reduceAssistanceWhenFalling = 0.0f;
    orientationAssistanceAmount = 0.0f;
    positionAssistanceAmount = 0.0f;
    velocityAssistanceAmount = 0.0f;
    maxAngularAccelerationAssistance = 0.0f;
    maxLinearAccelerationAssistance = 0.0f;
    chestToPelvisRatio = 0.0f;
    useCounterForceOnFeet = false;
  }
};

//----------------------------------------------------------------------------------------------------------------------
struct BalancePoseClamping
{
  float minPelvisPitch;
  float maxPelvisPitch;
  float minPelvisRoll;
  float maxPelvisRoll;
  float minPelvisYaw;
  float maxPelvisYaw;
  float minPelvisHeight;
  float maxPelvisHeight;
  float pelvisPositionChangeTimescale;
  float pelvisOrientationChangeTimescale;
  bool enablePoseClamping;
  bool dynamicClamping;

  BalancePoseClamping()
  {
    enablePoseClamping = false;
    dynamicClamping = false;
    minPelvisPitch = 0.0f;
    maxPelvisPitch = 0.0f;
    minPelvisRoll = 0.0f;
    maxPelvisRoll = 0.0f;
    minPelvisYaw = 0.0f;
    maxPelvisYaw = 0.0f;
    minPelvisHeight = 0.0f;
    maxPelvisHeight = 0.0f;
    pelvisPositionChangeTimescale = 0.0f;
    pelvisOrientationChangeTimescale = 0.0f;
  }
};

//----------------------------------------------------------------------------------------------------------------------
struct StepRecoveryParameters
{
  float fwdDistanceToTriggerStep;
  float sidewaysDistanceToTriggerStep;
  float timeBeforeShiftingWeight;
  float weightShiftingTime;
  bool stepToRecoverPose;

  StepRecoveryParameters()
  {
    stepToRecoverPose = false;
    fwdDistanceToTriggerStep = 0.0f;
    sidewaysDistanceToTriggerStep = 0.0f;
    timeBeforeShiftingWeight = 0.0f;
    weightShiftingTime = 0.0f;
  }
};

//----------------------------------------------------------------------------------------------------------------------
struct SteppingBalanceParameters
{
  float armSwingStrengthScaleWhenStepping;
  int32_t stepsBeforeLooking;
  float wholeBodyLook;
  float lookDownAngle;
  float stopLookingTime;
  float lookWeight;
  float stepCountResetTime;
  float minSpeedForLooking;
  float stepPoseArmDisplacementTime;
  bool lookInStepDirection;

  SteppingBalanceParameters()
  {
    lookInStepDirection = true;
    wholeBodyLook = 0.2f;
    lookDownAngle = 0.0f;
    stopLookingTime = 1.0f;
    lookWeight = 1.0f;
    stepCountResetTime = 1.0f;
    minSpeedForLooking = 0.0f;
    armSwingStrengthScaleWhenStepping = 0.0f;
    stepsBeforeLooking = 0;
    stepPoseArmDisplacementTime = 0.0f;
  }
};

} // namespace eph
