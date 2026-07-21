#pragma once

// Geometry helpers used by the joint-limit code and the limb solvers:
// twist/swing decomposition of quaternions, ellipse tests and clamp helpers.

#include <cmath>
#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/MathUtils.h"
#include "epinephrine/math/PosQuat.h"

namespace eph
{
namespace GeomUtils
{

//----------------------------------------------------------------------------------------------------------------------
// Twist/swing decomposition in tan-quarter-angle space (ts.x = twist, ts.y/z = swing).
EPH_INLINE void quatToTwistSwing(const Quat& q, Vector3& ts)
{
  float chs2 = q.w * q.w + q.x * q.x;

  if (chs2 > 1.2e-7f)
  {
    float chs = sqrtf(chs2);
    float mul = 1.0f / (chs * (chs + 1));

    // If q.w > 0, ts.x = -q.x/(q.w+chs), else ts.x = -q.x/(q.w-chs)
    float denom = q.w + floatSelect(-q.w, -chs, chs);
    ts.x = -q.x / denom;
    ts.y = mul * (q.x * q.y + q.w * q.z);
    ts.z = mul * (-q.w * q.y + q.x * q.z);
  }
  else
  {
    float rshs = 1.0f / sqrtf(1.0f - chs2);
    ts.x = 0;
    ts.y = rshs * q.z;
    ts.z = -rshs * q.y;
  }
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void twistSwingToQuat(const Vector3& ts, Quat& q)
{
  const float& t = ts.x;
  const float& s1 = ts.y;
  const float& s2 = ts.z;

  float b = 2.0f / (1.0f + s1 * s1 + s2 * s2);
  float c = 2.0f / (1.0f + t * t);
  float bm1 = b - 1.0f;
  float cm1 = c - 1.0f;
  float ct = c * t;

  q.w = bm1 * cm1;
  q.x = -t * bm1 * c;
  q.y = -b * (ct * s1 + cm1 * s2);
  q.z = -b * (ct * s2 - cm1 * s1);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void separateTwistFromTwistAndSwing(const Quat& q, Quat& qtwist)
{
  float chs2 = q.w * q.w + q.x * q.x;

  if (chs2 > 1e-6f)
  {
    float rchs = 1.0f / sqrtf(chs2);
    qtwist.setWXYZ(q.w * rchs, q.x * rchs, 0, 0);
  }
  else
  {
    qtwist.identity();
  }
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void separateSwingFromTwistAndSwing(const Quat& q, Quat& qswing)
{
  float chs2 = q.w * q.w + q.x * q.x;

  if (chs2 > 1e-6f)
  {
    float chs = sqrtf(chs2);
    qswing.setWXYZ(chs, 0, (q.w * q.y - q.x * q.z) / chs, (q.x * q.y + q.w * q.z) / chs);
  }
  else
  {
    float rshs = 1.0f / sqrtf(1.0f - chs2);
    qswing.setWXYZ(0, 0, q.y * rshs, q.z * rshs);
  }
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE bool isPointOutsideEllipse(float a, float b, float x, float y)
{
  return (x * x / (a * a)) + (y * y / (b * b)) > 1.0f;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void preventValueDivergingFurtherFromLimits(float& value, float minValue, float maxValue, float origValue)
{
  maxValue = maximum(origValue, maxValue);
  minValue = minimum(origValue, minValue);
  value = clampValue(value, minValue, maxValue);
}

//----------------------------------------------------------------------------------------------------------------------
// Newton-iteration closest point on ellipse boundary (A = x semi-axis, B = y semi-axis).
void closestPointOnEllipse_newton(float& x, float& y, float A, float B);

//----------------------------------------------------------------------------------------------------------------------
// The rotation of q that is closest to q but purely around the given axis.
EPH_INLINE Quat closestRotationAroundAxis(const Quat& q, const Vector3& axis)
{
  float dot = q.x * axis.x + q.y * axis.y + q.z * axis.z;
  Quat result(dot * axis.x, dot * axis.y, dot * axis.z, q.w);
  result.normalise();
  return result;
}

//----------------------------------------------------------------------------------------------------------------------
// As above, also returning a measure of how well-conditioned the rotation axis is with
// respect to the rotation (1 means the rotation is purely about the axis).
EPH_INLINE Quat closestRotationAroundAxis(const Quat& q, const Vector3& axis, float* condition)
{
  float dot = q.x * axis.x + q.y * axis.y + q.z * axis.z;
  Quat result(dot * axis.x, dot * axis.y, dot * axis.z, q.w);
  result.normalise();
  *condition = 1.0f;
  if ((1.0f - q.w) > nTol)
  {
    Vector3 originalAxis(q.x, q.y, q.z);
    originalAxis.normalise();
    *condition = fabsf(originalAxis.dot(axis));
  }
  return result;
}

//----------------------------------------------------------------------------------------------------------------------
// As closestRotationAroundAxis(), but the amount of rotation is reduced where the rotation
// axis is ill-conditioned with respect to the rotation, down to zero at the singularity.
EPH_INLINE Quat closestRotationAroundAxisSoft(const Quat& q, const Vector3& axis, float softness)
{
  float condition;
  Quat qresult = closestRotationAroundAxis(q, axis, &condition);
  if (softness > 0)
  {
    condition /= softness;
    if (condition < 1.0f)
    {
      qresult *= condition;
      if (qresult.w > 0)
      {
        qresult.w += 1.0f - condition;
      }
      else
      {
        qresult.w -= 1.0f - condition;
      }
      qresult.normalise();
    }
  }
  return qresult;
}

//----------------------------------------------------------------------------------------------------------------------
// The quaternion rotating fromV to toV, with the amount of rotation reduced where the two
// vectors are close to anti-parallel (where the rotation axis is ambiguous).
EPH_INLINE Quat forRotationSoft(const Vector3& fromV, const Vector3& toV, float softness)
{
  Quat qresult;
  qresult.forRotation(fromV, toV);
  float condition = fabsf(1.0f + fromV.dot(toV));
  if (softness > 0)
  {
    condition /= softness;
    if (condition < 1.0f)
    {
      qresult *= condition;
      if (qresult.w > 0)
      {
        qresult.w += 1.0f - condition;
      }
      else
      {
        qresult.w -= 1.0f - condition;
      }
      qresult.normalise();
    }
  }
  return qresult;
}

//----------------------------------------------------------------------------------------------------------------------
// As forRotationAroundAxis(), also returning a measure of how well-conditioned the axis is
// with respect to the two vectors (1 means both are perpendicular to the axis).
EPH_INLINE Quat forRotationAroundAxis(
  const Vector3& fromV,
  const Vector3& toV,
  const Vector3& axis,
  float* condition)
{
  Vector3 axisCrossV1;  axisCrossV1.cross(axis, fromV);
  Vector3 axisCrossAxisCrossV1;  axisCrossAxisCrossV1.cross(axis, axisCrossV1);
  float n = -toV.dot(axisCrossV1);
  float d = toV.dot(axisCrossAxisCrossV1);

  float K = -fastSqrt(n * n + d * d);
  Quat qresult(n * axis.x, n * axis.y, n * axis.z, d + K);

  // fastNormalise() handles the zero-length case for us
  qresult.fastNormalise();

  *condition = (1.0f - fabsf(fromV.dot(axis))) * (1.0f - fabsf(toV.dot(axis)));
  return qresult;
}

//----------------------------------------------------------------------------------------------------------------------
// The quaternion rotating fromV to toV around the given (unit) axis, with the amount of
// rotation reduced both where the axis is ill-conditioned with respect to the vectors and
// where the vectors are close to anti-parallel around the axis.
EPH_INLINE Quat forRotationAroundAxisSoft(
  const Vector3& fromV,
  const Vector3& toV,
  const Vector3& axis,
  float axisSoftness,
  float antiparallelSoftness = 0)
{
  float axisCondition;
  Quat qresult = forRotationAroundAxis(fromV, toV, axis, &axisCondition);

  // Softening related to poor conditioning of the rotation axis
  if (axisSoftness > 0)
  {
    axisCondition /= axisSoftness;
    if (axisCondition > 1.0f)
    {
      axisCondition = 1.0f;
    }
  }
  else
  {
    axisCondition = 1.0f;
  }

  // Softening related to the proximity of the vectors to being anti-parallel.
  // The formula for the dot product first must project the vectors onto the
  // plane perpendicular to the rotation axis.
  Vector3 v1 = fromV - axis * axis.dot(fromV);
  Vector3 v2 = toV - axis * axis.dot(toV);
  v1.normalise();
  v2.normalise();
  float parallelCondition = fabsf(-1.0f - v1.dot(v2));

  if (antiparallelSoftness > 0)
  {
    parallelCondition /= antiparallelSoftness;
    if (parallelCondition > 1.0f)
    {
      parallelCondition = 1.0f;
    }
  }
  else
  {
    parallelCondition = 1.0f;
  }

  float condition = axisCondition * parallelCondition;
  qresult *= condition;
  if (qresult.w > 0)
  {
    qresult.w += 1.0f - condition;
  }
  else
  {
    qresult.w -= 1.0f - condition;
  }
  qresult.normalise();
  return qresult;
}

//----------------------------------------------------------------------------------------------------------------------
// a / b, returning defaultValue when b is too small to divide safely.
EPH_INLINE float safelyDivide(float a, float b, float defaultValue = 0)
{
  return floatSelect(fabsf(b) - nTol, a / b, defaultValue);
}

//----------------------------------------------------------------------------------------------------------------------
// Solve a*x^2 + b*x + c = 0, writing the two solutions into x1 and x2. Numerically robust
// against small a; the caller must handle the no-solution case (outputs are clamped at the
// nearest valid values).
EPH_INLINE void solveQuadratic(float a, float b, float c, float& x1, float& x2)
{
  // Test for all zero input parameters
  EPH_ASSERT(a * a + b * b + c * c > 0);

  float coeff1sqr = (b * b - 4.0f * a * c);
  EPH_ASSERT(minimum(coeff1sqr, safelyDivide(coeff1sqr, 4.0f * a * a, coeff1sqr)) > -1e-5f);

  coeff1sqr = maximum(coeff1sqr, 0.0f);
  float coeff1 = sqrtf(coeff1sqr);
  float signOfB = floatSelect(b, 1.0f, -1.0f);
  float t = -0.5f * (b + signOfB * coeff1);
  float tOverA = t / a;
  float cOverT = c / t;
  x1 = floatSelect(fabsf(a) - nTol, tOverA, cOverT);
  x2 = floatSelect(fabsf(t) - nTol, cOverT, tOverA);
}

//----------------------------------------------------------------------------------------------------------------------
// Find a vector orthogonal to both the fixed and guide vectors.
EPH_INLINE Vector3 calculateOrthogonalPerpendicularVector(const Vector3& fixed, const Vector3& guide)
{
  return vCross(fixed, guide);
}

//----------------------------------------------------------------------------------------------------------------------
// Find a vector orthogonal to fixed and parallel to the plane described by fixed and the guide vector.
EPH_INLINE Vector3 calculateOrthogonalPlanarVector(const Vector3& fixed, const Vector3& guide)
{
  // uses vector triple product to re-write (fixed ^ guide) ^ fixed without the crosses
  return (fixed.magnitudeSquared() * guide) - (fixed.dot(guide) * fixed);
}

} // namespace GeomUtils
} // namespace eph
