#pragma once

// PosQuat: a rigid transform made from a quaternion and a translation vector,
// plus the free functions used to compose, invert and interpolate such
// transforms. These live in the GeomUtils namespace alongside the other
// geometry helpers. Also included here are a few small quaternion helpers the
// limb solver code relies on (shortestArcFastSlerp, forRotationAroundAxis)
// and the shared geometry tolerances.
//
// The terminology treats a PosQuat as if it were a 4x4 homogeneous transform
// matrix which acts on the right - the translation part would be the bottom
// row. For instance, multiplyPosQuat() means multiply the first PosQuat on
// the right by the second, the result being the first moved into the frame of
// the second (the rows of the first transformed by the second transform); or,
// if you prefer, the second rotated by the first. Quaternion algebra converts
// this to left-multiplication because that is the way round the unit
// quaternion implementation operates.

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Matrix34.h"
#include "epinephrine/math/MathUtils.h"

namespace eph
{
namespace GeomUtils
{

//----------------------------------------------------------------------------------------------------------------------
// Global tolerance values
//
// gTol and gTolSq are essentially based on numerical accuracy, not local
// distance, so as not to suffer from dependence on choice of scale. However,
// manipulation of geometric entities can produce more numerical drift than
// normal algebra, and gTol allows a greater margin of error in those cases.
//----------------------------------------------------------------------------------------------------------------------

// A geometrical distance tolerance, for checking stability of rotation axes
// and the like.
const float gTol = 1e-4f;
const float gTolSq = gTol * gTol;

// A general numerical tolerance - geometrical entities greater than this in
// magnitude should be able to be manipulated stably.
const float nTol = 1e-6f;
const float nTolSq = nTol * nTol;

//----------------------------------------------------------------------------------------------------------------------
// A transform made from a quaternion and a translation vector.
struct PosQuat
{
  Vector3 t;
  Quat q;
};

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE PosQuat identityPosQuat()
{
  PosQuat pq;
  pq.q.identity();
  pq.t.setToZero();
  return pq;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void identityPosQuat(PosQuat& pq)
{
  pq.q.identity();
  pq.t.setToZero();
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void fromMatrix34PosQuat(PosQuat& pq, const Matrix34& m)
{
  pq.q = m.toQuat();
  pq.t = m.translation();
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void fromPosQuatMatrix34(Matrix34& m, const PosQuat& pq)
{
  m = Matrix34(pq.q, pq.t);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void multiplyPosQuat(PosQuat& result, const PosQuat& pq1, const PosQuat& pq2)
{
  result.q.multiply(pq2.q, pq1.q); // Note switch because quats operate this way round
  result.t = pq2.q.rotateVector(pq1.t) + pq2.t;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void multiplyPosQuat(PosQuat& result, const PosQuat& pq)
{
  result.q = pq.q * result.q;
  result.t = pq.q.rotateVector(result.t) + pq.t;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void premultiplyPosQuat(const PosQuat& pq, PosQuat& result)
{
  result.t += result.q.rotateVector(pq.t);
  result.q.multiply(pq.q);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void premultiplyInversePosQuat(const PosQuat& pq, PosQuat& result)
{
  result.q *= ~pq.q;
  result.t -= result.q.rotateVector(pq.t);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void multiplyInversePosQuat(PosQuat& result, const PosQuat& pq1, const PosQuat& pq2)
{
  result.q = ~pq2.q * pq1.q;
  result.t = pq2.q.inverseRotateVector(pq1.t - pq2.t);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void multiplyInversePosQuat(PosQuat& result, const PosQuat& pq)
{
  result.q = ~pq.q * result.q;
  result.t = pq.q.inverseRotateVector(result.t - pq.t);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void rotatePosQuat(const Quat& q, PosQuat& result)
{
  result.q = q * result.q;
  result.t = q.rotateVector(result.t);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void inverseRotatePosQuat(const Quat& q, PosQuat& result)
{
  result.q = ~q * result.q;
  result.t = q.inverseRotateVector(result.t);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void transformVectorPosQuat(const PosQuat& pq, Vector3& result)
{
  result = pq.q.rotateVector(result) + pq.t;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void inverseTransformVectorPosQuat(const PosQuat& pq, Vector3& result)
{
  result = pq.q.inverseRotateVector(result - pq.t);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void invertPosQuat(PosQuat& result, const PosQuat& pq)
{
  result.q = ~pq.q;
  result.t = -pq.q.inverseRotateVector(pq.t);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void invertPosQuat(PosQuat& result)
{
  result.t = -result.q.inverseRotateVector(result.t);
  result.q = ~result.q;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void interpolatePosQuat(PosQuat& result, const PosQuat& pqFrom, const PosQuat& pqTo, float factor)
{
  result.q.slerp(pqFrom.q, pqTo.q, factor);
  result.t.lerp(pqFrom.t, pqTo.t, factor);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void interpolatePosQuat(PosQuat& result, const PosQuat& pqTo, float factor)
{
  result.q.slerp(pqTo.q, factor);
  result.t.lerp(pqTo.t, factor);
}

//----------------------------------------------------------------------------------------------------------------------
// Flip the signs of the quat components when selector is negative, so that
// interpolation takes the shortest arc.
EPH_INLINE void quatSelect(Quat& q, const float& selector)
{
  q.x = floatSelect(selector, q.x, -q.x);
  q.y = floatSelect(selector, q.y, -q.y);
  q.z = floatSelect(selector, q.z, -q.z);
  q.w = floatSelect(selector, q.w, -q.w);
}

//----------------------------------------------------------------------------------------------------------------------
// Fast slerp from qFrom towards qTo, always taking the shortest arc.
EPH_INLINE void shortestArcFastSlerp(Quat& qFrom, const Quat& qTo, float t)
{
  float fromDotTo = qFrom.dot(qTo);
  quatSelect(qFrom, fromDotTo); // if (fromDotTo < 0) then qFrom = -qFrom
  qFrom.fastSlerp(qTo, t, fabsf(fromDotTo));
}

//----------------------------------------------------------------------------------------------------------------------
// The quaternion rotating fromV to toV around the given (unit) axis.
EPH_INLINE Quat forRotationAroundAxis(const Vector3& fromV, const Vector3& toV, const Vector3& axis)
{
  // We have
  //   Ksin(RotationAngle) = -toV.dot(axis.cross(fromV)), and
  //   Kcos(RotationAngle) =  toV.dot(axis.cross(axis.cross(fromV)))
  // This could give us the minimum rather than the maximum, but it turns out that you always get the
  // minimum by negating n, which is equivalent to choosing one of two solutions to arctan.
  Vector3 axisCrossV1;  axisCrossV1.cross(axis, fromV);
  Vector3 axisCrossAxisCrossV1;  axisCrossAxisCrossV1.cross(axis, axisCrossV1);
  float n = -toV.dot(axisCrossV1);
  float d = toV.dot(axisCrossAxisCrossV1);

  float K = -fastSqrt(n * n + d * d);
  // qResult contains [v, w] = [2Kcos(theta/2)sin(theta/2)*axis, 2Kcos(theta/2)cos(theta/2)]
  Quat qResult(n * axis.x, n * axis.y, n * axis.z, d + K);

  // fastNormalise() handles the zero-length case for us
  qResult.fastNormalise();

  return qResult;
}

} // namespace GeomUtils
} // namespace eph
