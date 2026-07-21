#pragma once

// Step parameters: shared behaviour-network type controlling how the arm/leg
// step modules move a limb to prepare to support the body.

#include <cstdint>
#include <cstring>

#include "epinephrine/core/Defines.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/math/Vector3.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
struct StepParameters
{
  Vector3 exclusionPlane;  /// exclusion plane is dot(v, exclusionPlane.[xyz]) + exclusionPlane.w = 0, or +ve when in exclusion zone

  int32_t collisionGroupIndex;

  float stepPredictionTimeForward;
  float stepPredictionTimeBackward;
  float stepUpDistance;
  float stepDownDistance;
  float maxStepLength;
  float stepDownSpeed;
  float footSeparationFraction;
  float alignFootToFloorWeight;
  float orientationWeight;
  float limbLengthToAbort;
  float rootDownSpeedToAbort;
  float steppingDirectionThreshold;
  float steppingImplicitStiffness;
  float lowerPelvisAmount;
  float IKSubstep;
  float gravityCompensation;
  float strengthScale;
  float dampingRatioScale;

  float stepWeaknessPerLeg[NetworkConstants::networkMaxNumLegs];
  float stepWeaknessPerArm[NetworkConstants::networkMaxNumArms];

  float footCrossingOffset;
  bool suppressFootCrossing;

  StepParameters()
  {
    exclusionPlane.setToZero();
    collisionGroupIndex = -1;
    stepPredictionTimeForward = 0.0f;
    stepPredictionTimeBackward = 0.0f;
    stepUpDistance = 0.0f;
    stepDownDistance = 0.0f;
    maxStepLength = 0.0f;
    stepDownSpeed = 0.0f;
    footSeparationFraction = 0.0f;
    alignFootToFloorWeight = 0.0f;
    orientationWeight = 1.0f;
    lowerPelvisAmount = 0.0f;
    IKSubstep = 1.0f;
    gravityCompensation = 1.0f;
    strengthScale = 0.0f;
    steppingDirectionThreshold = 0.0f;
    steppingImplicitStiffness = 0.0f;
    limbLengthToAbort = 0.0f;
    rootDownSpeedToAbort = 0.0f;
    suppressFootCrossing = false;
    footCrossingOffset = 0.0f;

    memset(&stepWeaknessPerArm[0], 0, sizeof(stepWeaknessPerArm));
    memset(&stepWeaknessPerLeg[0], 0, sizeof(stepWeaknessPerLeg));
  }
};

} // namespace eph
