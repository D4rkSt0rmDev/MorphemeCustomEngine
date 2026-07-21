// JointLimits.cpp
//
// Non-inline joint-limit clamping and weighting algorithms used internally by
// the IK solvers. Limits are stored in tan-quarter-angle space: x is the twist
// about the joint x-axis, y/z are the two swing (lean) axes.

#include "epinephrine/math/JointLimits.h"

namespace eph
{
namespace JointLimits
{

//----------------------------------------------------------------------------------------------------------------------
char clampSimple(const Params& params, Quat& q)
{
  EPH_ASSERT(params.type == STANDARD_JOINTLIMITS);

  // Twist-lean for clamping
  Vector3 tl;
  GeomUtils::quatToTwistSwing(q, tl);

  float& t = tl.x;
  float& l1 = tl.y;
  float& l2 = tl.z;

  // Twist
  char retval = 1;
  t = t < params.lower.x ? params.lower.x : (t > params.upper.x ? params.upper.x : (retval = 0, t));

  // Lean
  //   Test in case limits are zero - avoid divide by zero
  if (params.upper.y < 1e-3f || params.upper.z < 1e-3f)
  {
    // If this is a hinge axis (all swing limits zero), don't register swing clamp
    if (params.upper.y == 0 && params.upper.z == 0)
    {
      l1 = 0;
      l2 = 0;
    }
    else
    {
      // Just clamp to independent limits
      if (fabsf(l1) > GeomUtils::nTol)
      {
        l1 = l1 < -params.upper.y ? (retval |= 2, -params.upper.y) :
          (l1 > params.upper.y ? (retval |= 2, params.upper.y) : l1);
      }
      if (fabsf(l2) > GeomUtils::nTol)
      {
        l2 = l2 < -params.upper.z ? (retval |= 2, -params.upper.z) :
          (l2 > params.upper.z ? (retval |= 2, params.upper.z) : l2);
      }
    }
  }
  else
  {
    float l1unit = l1 / params.upper.y;
    float l2unit = l2 / params.upper.z;
    float violationFactor = l1unit * l1unit + l2unit * l2unit - 1.0f;
    if (violationFactor > 0)
    {
      // We are clamping lean
      retval |= 2;

      // 'Correct' method solves quartic iteratively for closest point
      GeomUtils::closestPointOnEllipse_newton(l1, l2, params.upper.y, params.upper.z);
    }
  }

  // If we haven't clamped then there's no need to convert back, nothing has changed
  if (retval != 0)
  {
    GeomUtils::twistSwingToQuat(tl, q);
  }

  return retval;
}

//----------------------------------------------------------------------------------------------------------------------
char clampBetweenSimple(
  const Params& params,
  const Quat& qFromInternal,
  Quat& qInternal,
  float smoothness,
  float* w /* = 0 */)
{
  // Do a bisection search to find limit boundary along line of rotation between the two
  // orientations. Use fast slerps, which aren't perfectly accurate, but that doesn't
  // matter in such a search.

  // Detect hinge axes and do a normal clamp for them because clampBetween() is not meaningful
  if (params.upper.y == 0 && params.upper.z == 0)
  {
    char retval = clampSimple(params, qInternal);
    EPH_ASSERT(!w);
    return retval;
  }

  const uint32_t maxIters = 10;
  float a = 0.0f;
  float b = 1.0f;
  // Get rotations into same semi-arc for interpolation
  float fromDotTo = qFromInternal.dot(qInternal);
  if (fromDotTo < 0)
  {
    fromDotTo = -fromDotTo;
    qInternal = -qInternal;
  }

  Quat target = qInternal;
  char retval = isViolatedSimple(params, qInternal, smoothness);
  char currentlyViolatingLimit = retval;

  if (retval != 0)
  {
    for (uint32_t iter = 0; iter < maxIters; ++iter)
    {
      float t = 0.5f * (a + b);
      qInternal.fastSlerp(qFromInternal, target, t, fromDotTo);
      currentlyViolatingLimit = isViolatedSimple(params, qInternal, smoothness);
      if (currentlyViolatingLimit)
      {
        b = t;
        retval = currentlyViolatingLimit;
      }
      else
      {
        a = t;
      }
    }
    // If we end over the limit, make sure our output is inside the limit
    qInternal.fastSlerp(qFromInternal, target, a, fromDotTo);

    // Return the actual amount of rotation
    if (w)
    {
      *w = a;
    }
  }

  // The desired orientation never was violating the limit in the first place
  else if (w)
  {
    *w = 1.0f;
  }

  return retval;
}

//----------------------------------------------------------------------------------------------------------------------
char clampBetween(
  const Params& params,
  const Quat& qFrom,
  Quat& q,
  float smoothness,
  float* w /* = 0 */)
{
  // Convert into limit frame and keep it that way until we've finished the search
  Quat qFromInternal;
  toInternal(params, qFrom, qFromInternal);
  Quat qInternal;
  toInternal(params, q, qInternal);

  // The algorithm itself is moved into this function to separate out the transform into
  // and out of the limit frame.
  char retval = clampBetweenSimple(params, qFromInternal, qInternal, smoothness, w);

  // Convert back to joint space
  toJoint(params, qInternal, q);

  return retval;
}

//----------------------------------------------------------------------------------------------------------------------
void weightBetweenSimple(
  const Params& params,
  const Quat& qFromInternal,
  Quat& qInternal,
  float softness,
  float smoothness,
  float* w /* = 0 */)
{
  // This algorithm weights against motion near the limit boundaries. It is a discrete
  // integration of a modified degree of violation factor along the arc of motion.
  // Effectively motion is stopped at the point where the integral goes over the input
  // softness value, although this is only approximate.

  // For hinges, just throw away illegal swing
  if (params.upper.y == 0 && params.upper.z == 0)
  {
    clampHingeSimple(qInternal);
  }

  const uint32_t maxDivisions = 20;
  const float increment = 1.0f / (maxDivisions - 1);
  // Get rotations into same semi-arc for interpolation
  float fromDotTo = qFromInternal.dot(qInternal);
  if (fromDotTo < 0)
  {
    fromDotTo = -fromDotTo;
    qInternal = -qInternal;
  }
  Quat target = qInternal;

  float sum = 0;
  float t = 0;
  for (uint32_t i = 0; i < maxDivisions; ++i)
  {
    float prevT = t;
    t = (float)i * increment;
    qInternal.fastSlerp(qFromInternal, target, t, fromDotTo);
    float degreeOfViolationFactor = degreeOfViolationSimple(params, qInternal, smoothness);
    float violationFactor = softLimitViolationFactor(degreeOfViolationFactor);
    float previousSum = sum;
    sum += violationFactor;
    if (sum > softness)
    {
      float interpFactor = (softness - previousSum) / (sum - previousSum);
      t = prevT + interpFactor * increment;
      qInternal.fastSlerp(qFromInternal, target, t, fromDotTo);
      break;
    }
  }

  // Return the actual amount of rotation
  if (w)
  {
    *w = t;
  }
}

//----------------------------------------------------------------------------------------------------------------------
bool softenNearFlippingPointSimple(
  const Quat& qFromInternal,
  Quat& qInternal,
  float flipSoftness)
{
  // The centre of the limit frame is the identity (w = 1, x, y, z = 0), so 180 degrees
  // from the centre of the limit frame, w is zero. So when w is small, we're near the
  // flipping point.
  float condition = fabsf(qInternal.w);
  if (condition < flipSoftness)
  {
    // This code reduces the contribution of the to rotation to the output as we approach
    // the flipping point.
    condition /= flipSoftness;
    qInternal *= condition;

    // Get the rotations in the same semi-arc for interpolation
    if (qFromInternal.dot(qInternal) < 0)
    {
      qInternal *= -1.0f;
    }

    // Interpolate between the to and from rotations using simple linear interpolation
    //   If the to and from rotations are on opposite 'sides' of the flipping point, we
    //   want to interpolate around the longest arc rather than the shortest.
    if (qInternal.w * qFromInternal.w < 0)
    {
      qInternal -= qFromInternal * (1.0f - condition);
    }
    else
    {
      qInternal += qFromInternal * (1.0f - condition);
    }
    qInternal.normalise();

    return true;
  }

  return false;
}

} // namespace JointLimits
} // namespace eph
