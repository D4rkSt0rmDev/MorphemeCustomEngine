#pragma once

// Joint limit parameters and the small set of joint-limit utilities the limb
// IK solver needs. Limits are stored in tan-quarter-angle space: x is the
// twist about the joint x-axis, y/z are the two swing (lean) axes. The limit
// frame expresses where the limits sit relative to the joint, and the offset
// identifies which frame is actually limited.
//
// This is a partial port: it covers the limit representation, its accessors
// and the queries used by the limb solver (centre, violation measurement).
// The clamping/weighting algorithms used internally by the full IK solver are
// ported together with that solver.

#include <cmath>

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/MathUtils.h"
#include "epinephrine/math/GeomUtils.h"
#include "epinephrine/math/PosQuat.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// Functions for operating with joint limits.
namespace JointLimits
{

// Identifies different limit types, if ever needed.
enum LimitType
{
  STANDARD_JOINTLIMITS = 0,
  NUM_JOINTLIMITS_TYPES
};

//----------------------------------------------------------------------------------------------------------------------
// Joint limits and joint limit data manipulation.
struct Params
{
  Params() :
    frame(Quat::kIdentity),
    offset(Quat::kIdentity),
    lower(-1.0f, 0.0f, 0.0f),
    upper(1.0f, 1.0f, 1.0f),
    type(STANDARD_JOINTLIMITS)
  {
  }

  Params(LimitType typeIn, const Quat& frameIn, const Vector3& lowerIn, const Vector3& upperIn) :
    frame(frameIn),
    offset(Quat::kIdentity),
    lower(lowerIn),
    upper(upperIn),
    type(typeIn)
  {
  }

  // Copy.
  Params(const Params& params) :
    frame(params.frame),
    offset(params.offset),
    lower(params.lower),
    upper(params.upper),
    type(STANDARD_JOINTLIMITS)
  {
  }

  // Create a scaled limit.
  Params(const Params& params, float factor) :
    frame(params.frame),
    offset(params.offset),
    type(params.type)
  {
    EPH_ASSERT(params.type == STANDARD_JOINTLIMITS);

    // Force zero limit ranges up to at least this value, and/or prevent negative swing limits and
    // twist limits for which the lower limit is higher than the upper limit.
    const float zeroMinimum = 0.0f;

    // Scaled twist limits
    float midTwist = 0.5f * (params.lower[0] + params.upper[0]);
    float scaledHalfRangeTwist = factor * 0.5f * (params.upper[0] - params.lower[0]);
    scaledHalfRangeTwist = eph::maximum(scaledHalfRangeTwist, zeroMinimum);
    lower[0] = midTwist - scaledHalfRangeTwist;
    upper[0] = midTwist + scaledHalfRangeTwist;

    // Scaled swing limits (no need to set lower swing limits)
    upper[1] = factor * params.upper[1];
    upper[2] = factor * params.upper[2];
    upper[1] = eph::maximum(upper[1], zeroMinimum);
    upper[2] = eph::maximum(upper[2], zeroMinimum);
    lower[1] = -upper[1];
    lower[2] = -upper[2];
  }

  // Set from twist and lean angles in radians (as opposed to twist/swing angles in
  // tan-quarter-radians).
  void setTwistLeanLimits(float twistMin, float twistMax, float lean1, float lean2)
  {
    type = STANDARD_JOINTLIMITS;
    lower.set(tanf(twistMin / 4.0f), 0, 0);
    upper.set(tanf(twistMax / 4.0f), tanf(lean1 / 4.0f), tanf(lean2 / 4.0f));
  }

  // Get twist lower limit in radians.
  float getTwistMin() const { return 4.0f * atanf(lower.x); }
  // Get twist upper limit in radians.
  float getTwistMax() const { return 4.0f * atanf(upper.x); }
  // Get swing 1 limit in radians.
  float getSwing1Limit() const { return 4.0f * atanf(upper.y); }
  // Get swing 2 limit in radians.
  float getSwing2Limit() const { return 4.0f * atanf(upper.z); }
  // Get lean 1 limit in radians.
  float getLean1Limit() const { return getSwing1Limit(); }
  // Get lean 2 limit in radians.
  float getLean2Limit() const { return getSwing2Limit(); }

  // The limit frame in the same space as the joint frame is parented.
  Quat frame;

  // A (possibly unused) offset to the moving frame, i.e. what frame is limited - expressed
  // in the joint frame, i.e. parented to the joint.
  Quat offset;

  // Three numbers specifying (in some type-dependent way) the minimum rotations.
  Vector3 lower;

  // Three numbers specifying (in some type-dependent way) the maximum rotations.
  Vector3 upper;

  // At the moment there is only one type of joint limit representation, but this will extend.
  LimitType type;
};

//----------------------------------------------------------------------------------------------------------------------
// Convert a joint orientation into the rotation between the limited frame and limit frame.
EPH_INLINE void toInternal(const Params& params, const Quat& qj, Quat& q)
{
  // Avoid multiply if identity
  if (params.frame.w == 1.0f && params.offset.w == 1.0f)
  {
    q = qj;
  }
  else
  {
    q = ~params.frame * qj * params.offset;
  }
}

//----------------------------------------------------------------------------------------------------------------------
// Convert an internal joint orientation (rotation between limit frame and limited frame) into
// a joint orientation.
EPH_INLINE void toJoint(const Params& params, const Quat& q, Quat& qj)
{
  // Avoid multiply if identity
  if (params.frame.w == 1.0f && params.offset.w == 1.0f)
  {
    qj = q;
  }
  else
  {
    qj = params.frame * q * ~params.offset;
  }
}

//----------------------------------------------------------------------------------------------------------------------
// The orientation which is precisely at zero swing, and the centre of the twist limits.
EPH_INLINE Quat centre(const Params& params)
{
  EPH_ASSERT(params.type == STANDARD_JOINTLIMITS);

  Vector3 tl(0.5f * params.upper.x + 0.5f * params.lower.x, 0, 0);
  Quat q;
  GeomUtils::twistSwingToQuat(tl, q);
  Quat qj;
  toJoint(params, q, qj);
  return qj;
}

//----------------------------------------------------------------------------------------------------------------------
// Puts a number on the degree of violation, returning separately the twist and swing squared
// violations, without any rotation into the limit frame (assumed already done).
EPH_INLINE float degreeOfViolationTwistSwingSqSimple(
  const Params& params,
  const Quat& q,
  float& twist,
  float& swingSq)
{
  EPH_ASSERT(params.type == STANDARD_JOINTLIMITS);

  Vector3 tl;
  GeomUtils::quatToTwistSwing(q, tl);

  const float& t = tl.x;
  const float& l1 = tl.y;
  const float& l2 = tl.z;

  // Twist
  float range = 0.5f * (params.upper.x - params.lower.x);
  if (range > GeomUtils::nTol)
  {
    float centreValue = 0.5f * params.upper.x + 0.5f * params.lower.x;
    twist = (t - centreValue) / range;
  }
  else
  {
    twist = 0;
  }

  swingSq = 0;

  // Lean - test in case limits are zero, to avoid dividing by zero.
  if (params.upper.y > GeomUtils::nTol)
  {
    float l1unit = l1 / params.upper.y;
    swingSq = l1unit * l1unit;
  }
  if (params.upper.z > GeomUtils::nTol)
  {
    float l2unit = l2 / params.upper.z;
    swingSq += l2unit * l2unit;
  }
  return twist * twist + swingSq;
}

//----------------------------------------------------------------------------------------------------------------------
// Get the x axis of the limit frame, directed to ensure that the range of motion is a clockwise
// rotation from maximum extension. parentBone is specified in the parent frame (the same frame
// the limit frame is specified in), childBone in the child frame (the same frame the limit
// offset is specified in).
EPH_INLINE void getHingeAxis(
  const Params& limit,
  Vector3& axis,
  const Vector3& parentBone,
  const Vector3& childBone)
{
  // Using STANDARD limits - this tells us that the twist axis is the x-axis
  EPH_ASSERT(limit.type == STANDARD_JOINTLIMITS);

  // Hinge axis is the x-axis or negative x-axis in the limit frame
  axis.set(1.0f, 0.0f, 0.0f);

  // Find the orientation when the two bones are parallel in the plane perpendicular
  // to the twist axis. Do calculations in the limit frame.
  Vector3 v1 = limit.frame.inverseRotateVector(parentBone);
  Vector3 v2 = limit.offset.inverseRotateVector(childBone);
  v1.normalise();
  v2.normalise();
  Quat straightQ = GeomUtils::forRotationAroundAxis(v2, v1, axis);

  // Find the orientation when the joint is on its minimum and maximum twist limit
  Quat lowerTwistLimitQ;
  Quat upperTwistLimitQ;
  GeomUtils::twistSwingToQuat(Vector3(limit.lower.x, 0, 0), lowerTwistLimitQ);
  GeomUtils::twistSwingToQuat(Vector3(limit.upper.x, 0, 0), upperTwistLimitQ);

  // Find whichever of the two is closest to the straight orientation. This is then our
  // 'furthest bent backwards' limit. If it turns out it's the lower limit, the hinge
  // axis needs to be reversed.
  float dotQLower = fabsf(lowerTwistLimitQ.dot(straightQ));
  float dotQUpper = fabsf(upperTwistLimitQ.dot(straightQ));
  // The cosine of an angle is larger the smaller the angle.
  if (dotQLower > dotQUpper)
  {
    axis = -axis;
  }

  // Rotate hinge axis back into joint frame.
  axis = limit.frame.rotateVector(axis);

  axis.normalise();
}

//----------------------------------------------------------------------------------------------------------------------
// Modified 1/x curve designed to rise rapidly from 0 to 1 around val = 1, used to mix
// twist and swing violation together near the limit boundary. Values above 1 pass through
// unchanged. smoothness brings the effective boundary inwards.
EPH_INLINE float smooth(float val, float smoothness)
{
  smoothness = eph::clampValue(smoothness, 1e-5f, 0.99f);
  float K = (1.0f - smoothness) / (smoothness * smoothness);
  float sign = 1.0f;
  if (val < 0)
  {
    sign = -1.0f;
    val = -val;
  }
  if (val < 1.0f)
  {
    val = ((K + 1.0f) / K) * ((-1.0f / (K * (val - 1.0f) - 1.0f)) - 1.0f) + 1.0f;
  }

  return val * sign;
}

//----------------------------------------------------------------------------------------------------------------------
// Violation measure used by the soft-limit weighting.
EPH_INLINE float softLimitViolationFactor(float errIn)
{
  return fabsf(errIn);
}

//----------------------------------------------------------------------------------------------------------------------
// Check for joint violation, returning a byte whose bits indicate which limits were
// violated (1 = twist, 2 = swing). Assumes the orientation is already in the limit frame.
EPH_INLINE char isViolatedSimple(const Params& params, const Quat& q)
{
  EPH_ASSERT(params.type == STANDARD_JOINTLIMITS);

  Vector3 tl;
  float& t = tl.x;
  float& l1 = tl.y;
  float& l2 = tl.z;

  // Twist
  GeomUtils::quatToTwistSwing(q, tl);

  if (t < params.lower.x || t > params.upper.x)
  {
    return 1;
  }

  // Lean
  //   Test in case limits are zero - avoid divide by zero
  if (params.upper.y < 1e-3f || params.upper.z < 1e-3f)
  {
    // If both are zero, assume hinge, and ignore violation
    if (!(params.upper.y == 0 && params.upper.z == 0))
    {
      // Just test independent limits
      if (fabsf(l1) > GeomUtils::nTol && (l1 < -params.upper.y || l1 > params.upper.y))
      {
        return 2;
      }
      if (fabsf(l2) > GeomUtils::nTol && (l2 < -params.upper.z || l2 > params.upper.z))
      {
        return 2;
      }
    }
  }
  else
  {
    float l1unit = l1 / params.upper.y;
    float l2unit = l2 / params.upper.z;
    if (l1unit * l1unit + l2unit * l2unit - 1.0f > 0)
    {
      return 2;
    }
  }

  return 0;
}

//----------------------------------------------------------------------------------------------------------------------
// Check for joint violation, with smoothing of the limit boundary. Assumes the orientation
// is already in the limit frame.
EPH_INLINE char isViolatedSimple(const Params& params, const Quat& q, float smoothness);

//----------------------------------------------------------------------------------------------------------------------
// Check for joint violation. The orientation is given in the joint frame.
EPH_INLINE char isViolated(const Params& params, const Quat& qj)
{
  EPH_ASSERT(params.type == STANDARD_JOINTLIMITS);

  // Orientation in the limit frame
  Quat q;
  toInternal(params, qj, q);

  return isViolatedSimple(params, q);
}

//----------------------------------------------------------------------------------------------------------------------
// Check for joint violation, with smoothing of the limit boundary. Joint frame version.
EPH_INLINE char isViolated(const Params& params, const Quat& qj, float smoothness);

//----------------------------------------------------------------------------------------------------------------------
// Puts a number on the degree of violation: 0 at the centre of the limits, 1 on the
// boundary. Assumes the orientation is already in the limit frame.
EPH_INLINE float degreeOfViolationSimple(const Params& params, const Quat& q, float smoothness = 0)
{
  EPH_ASSERT(params.type == STANDARD_JOINTLIMITS);

  Vector3 tl;
  GeomUtils::quatToTwistSwing(q, tl);

  const float& t = tl.x;
  const float& l1 = tl.y;
  const float& l2 = tl.z;

  // This assumes that if the limit is zero that dof will always be zero, so doesn't
  // use it in the degree of violation value. This prevents some sticking but can lead to
  // limit violation, depending on what the value is being used for.
  float retval = 0;

  // Twist
  float range = 0.5f * (params.upper.x - params.lower.x);
  if (range > GeomUtils::nTol)
  {
    float centreValue = 0.5f * params.upper.x + 0.5f * params.lower.x;
    float twistUnit = (t - centreValue) / range;
    twistUnit = smooth(twistUnit, smoothness);
    retval += twistUnit * twistUnit;
  }

  // Lean
  //   Test in case limits are zero - avoid divide by zero.
  if (params.upper.y > GeomUtils::nTol)
  {
    float l1unit = l1 / params.upper.y;
    retval += l1unit * l1unit;
  }
  if (params.upper.z > GeomUtils::nTol)
  {
    float l2unit = l2 / params.upper.z;
    retval += l2unit * l2unit;
  }

  return retval;
}

//----------------------------------------------------------------------------------------------------------------------
// Smoothed violation test via the degree of violation.
EPH_INLINE char isViolatedSimple(const Params& params, const Quat& q, float smoothness)
{
  EPH_ASSERT(params.type == STANDARD_JOINTLIMITS);

  if (smoothness == 0)
  {
    return isViolatedSimple(params, q);
  }
  else if (degreeOfViolationSimple(params, q, smoothness) > 1.0f)
  {
    // Using degreeOfViolation it is not possible to distinguish between twist violation and
    // swing violation, so return that they were both violated.
    return 3;
  }
  return 0;
}

//----------------------------------------------------------------------------------------------------------------------
// Degree of violation for an orientation in the joint frame.
EPH_INLINE float degreeOfViolation(const Params& params, const Quat& qj, float smoothness = 0)
{
  EPH_ASSERT(params.type == STANDARD_JOINTLIMITS);

  // Orientation in the limit frame
  Quat q;
  toInternal(params, qj, q);

  return degreeOfViolationSimple(params, q, smoothness);
}

//----------------------------------------------------------------------------------------------------------------------
// Joint frame version of the smoothed violation test.
EPH_INLINE char isViolated(const Params& params, const Quat& qj, float smoothness)
{
  EPH_ASSERT(params.type == STANDARD_JOINTLIMITS);

  // Orientation in the limit frame
  Quat q;
  toInternal(params, qj, q);

  return isViolatedSimple(params, q, smoothness);
}

//----------------------------------------------------------------------------------------------------------------------
// Remove all swing from the orientation, leaving only twist about the joint x-axis.
// Assumes the orientation is already in the limit frame.
EPH_INLINE void clampHingeSimple(Quat& q)
{
  Quat qClamped;
  GeomUtils::separateTwistFromTwistAndSwing(q, qClamped);

  q = qClamped;
}

//----------------------------------------------------------------------------------------------------------------------
// Clamp the orientation (already in the limit frame) onto the limit boundary, returning a
// byte whose bits indicate which limits clamped (1 = twist, 2 = swing).
char clampSimple(const Params& params, Quat& q);

//----------------------------------------------------------------------------------------------------------------------
// Clamp along the arc of rotation between qFromInternal and qInternal onto the smoothed
// limit boundary, by bisection search. Assumes orientations are already in the limit
// frame. w optionally returns the fraction of the way from qFrom to q actually rotated.
char clampBetweenSimple(
  const Params& params,
  const Quat& qFromInternal,
  Quat& qInternal,
  float smoothness,
  float* w = 0);

//----------------------------------------------------------------------------------------------------------------------
// Generic clamp of a joint-frame orientation onto the limit boundary.
EPH_INLINE char clamp(const Params& params, Quat& qj)
{
  EPH_ASSERT(params.type == STANDARD_JOINTLIMITS);

  // Orientation in the limit frame
  Quat q;
  toInternal(params, qj, q);
  char retval = clampSimple(params, q);
  // If we haven't clamped then there's no need to convert back, nothing has changed.
  if (retval != 0)
  {
    toJoint(params, q, qj);
  }
  return retval;
}

//----------------------------------------------------------------------------------------------------------------------
// Clamp along the arc of rotation between qFrom and q, joint frame version.
char clampBetween(
  const Params& params,
  const Quat& qFrom,
  Quat& q,
  float smoothness,
  float* w = 0);

//----------------------------------------------------------------------------------------------------------------------
// Restrict motion along the arc of rotation by an amount related to the proximity to the
// limit boundary. Assumes orientations are already in the limit frame.
// \param softness A low softness results in more restricted motion as the limit is
// approached. A high softness means the limits are more easily penetrated.
// \param w Optional parameter, returns the fraction of the way from qFrom to q actually
// rotated.
void weightBetweenSimple(
  const Params& params,
  const Quat& qFromInternal,
  Quat& qInternal,
  float softness,
  float smoothness,
  float* w = 0);

//----------------------------------------------------------------------------------------------------------------------
// Removes sudden flips from one limit boundary to another as the desired orientation
// traverses a 180 degree rotation, by ramping the amount of rotation down to zero and back
// up in the vicinity of the discontinuity. Assumes orientations are already in the limit
// frame. Returns true if the rotation was softened.
bool softenNearFlippingPointSimple(
  const Quat& qFromInternal,
  Quat& qInternal,
  float flipSoftness);

} // namespace JointLimits
} // namespace eph
