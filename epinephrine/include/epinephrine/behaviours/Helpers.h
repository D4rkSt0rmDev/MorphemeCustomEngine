#pragma once

// Miscellaneous helper functions shared by the behaviour modules: closest
// point of approach solvers, blending curves and the support transform
// calculation.

#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Matrix34.h"

namespace eph
{

class DebugInterface;

/// Used to return the result of the closest point of approach functions
struct ClosestPointOfApproachData
{
  Vector3 positionA; ///< The position of A at the closest point of approach
  Vector3 positionB; ///< The position of B at the closest point of approach
  float time; ///< The time at which the closest point of approach happens - always positive
  float dist; ///< The separation between A and B at the time of closest approach
};

//----------------------------------------------------------------------------------------------------------------------
/// Returns the closest point of approach data for two objects starting at positionA and positionB,
/// moving with constant velocities velocityA and velocityB. If the objects are not moving relative
/// to one another then the time will be zero.
ClosestPointOfApproachData calculateClosestPointOfApproach(
  const Vector3& positionA, const Vector3& positionB,
  const Vector3& velocityA, const Vector3& velocityB);

//----------------------------------------------------------------------------------------------------------------------
/// Returns the closest point of approach data for two objects starting at positionA and positionB,
/// moving with initial velocity velocityA and constant acceleration accelerationA, and velocityB
/// respectively. If the objects are not moving relative to one another then the time will be zero.
ClosestPointOfApproachData calculateClosestPointOfApproach(
  const Vector3& positionA,
  const Vector3& positionB,
  const Vector3& velocityA,
  const Vector3& velocityB,
  const Vector3& accelerationA,
  DebugInterface* pDebugDrawInst);

//----------------------------------------------------------------------------------------------------------------------
/// Projects a point onto a line (-segment) which is defined by a point on the line (origin) and a direction vector.
/// If minDist or maxDist are specified then the projected point will be clamped to the given distance relative to
/// the line's "origin"
Vector3 projectPointOntoLineSegment(
  const Vector3& origin,
  const Vector3& lineDir,
  const Vector3& point,
  float minDist = 1.0f,
  float maxDist = -1.0f);

//----------------------------------------------------------------------------------------------------------------------
/// Maps a scalar input value from [0, 1] to [r, g, b] values (also in [0, 1]) such that the resulting colour
/// corresponds to a point on the rainbow colour map.
Vector3 getRainbowColourMapped(float f);

//----------------------------------------------------------------------------------------------------------------------
/// Mapping from [0, 1]->[0, 1], in which the output value changes according to the ascending leg of the sin function
/// in the interval [min, max]. The output is 0 or 1 for lower and higher input values respectively
float sinusoidalUnitBlend(float val, float min, float max);

//----------------------------------------------------------------------------------------------------------------------
/// Mapping from [0, 1]->[0, 1], in which the output value changes from startAmpl to endAmpl according to a linear ramp
/// in the interval [start, end], while being startAmpl or endAmpl for lower and higher input values respectively
float linearRampBlend(float val, float start, float end, float startAmpl, float endAmpl);

//----------------------------------------------------------------------------------------------------------------------
/// Returns coordinate frame with y up and x forwards, of a support transform relative to the feet using the supplied
/// leg transforms.
///
/// This function assumes that all the legs contribute equally. This provides more predictable behaviour than
/// trying to use the limb balance weights.
Matrix34 getSupportTransformRelRoot(const Matrix34* legEndRelRoot, const uint32_t numLegs);

//----------------------------------------------------------------------------------------------------------------------
/// Returns coordinate frame with y up and x forwards, of a support transform relative to the feet using the supplied
/// leg transforms.
///
/// The up (y) direction of the calculated transform is determined by the upDir argument, rather than the supplied leg
/// transforms. This function assumes that all the legs contribute equally. This provides more predictable behaviour than
/// trying to use the limb balance weights.
Matrix34 getSupportTransformRelRoot(
  const Matrix34* legEndRelRoot,
  const uint32_t numLegs,
  const Vector3& upDir);

} // namespace eph
