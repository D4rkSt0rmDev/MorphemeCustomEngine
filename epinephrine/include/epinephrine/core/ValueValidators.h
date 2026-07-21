#pragma once

// Value validators used to catch gross deviations from simulation instability
// or bad maths (not small numerical drift).

#include <cmath>

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/MathUtils.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Matrix34.h"

#if defined(_DEBUG)
  #define EPH_VALIDATOR(_fn, _st) \
    if (eph::Validators::_fn == false) { EPH_ASSERT_FAIL_MSG(_st); }
#else
  #define EPH_VALIDATOR(_fn, _st) ((void)0)
#endif

// Intended to catch gross deviations from normal due to either simulation
// instability or incorrect maths - not small deviations due to numerical drift.
#define EPH_QUAT_ERROR_LIMIT 0.01f

namespace eph
{
namespace Validators
{

EPH_INLINE bool FloatValid(const float& f)
{
  return (f == f);
}

EPH_INLINE bool Float0to1(const float& f)
{
  return FloatValid(f) && (f >= 0.0f && f <= 1.0f);
}

EPH_INLINE bool Float0to2PI(const float& f)
{
  return FloatValid(f) && (f >= 0.0f && f <= (2.0f * PI));
}

EPH_INLINE bool FloatNegPItoPI(const float& f)
{
  return FloatValid(f) && (f >= -PI && f <= PI);
}

EPH_INLINE bool FloatNonNegative(const float& f)
{
  return FloatValid(f) && (f >= 0.0f);
}

EPH_INLINE bool Vector3Valid(const Vector3& v)
{
  return FloatValid(v.x) && FloatValid(v.y) && FloatValid(v.z);
}

EPH_INLINE bool Vector3Normalised(const Vector3& v)
{
  float magSqr = v.magnitudeSquared();
  return Vector3Valid(v) && (fabsf(magSqr - 1.0f) < 0.02f || magSqr == 0.0f);
}

EPH_INLINE bool Vector3NonNegative(const Vector3& v)
{
  return FloatNonNegative(v.x) && FloatNonNegative(v.y) && FloatNonNegative(v.z);
}

EPH_INLINE bool QuatValid(const Quat& q)
{
  return FloatValid(q.x) && FloatValid(q.y) && FloatValid(q.z) && FloatValid(q.w);
}

EPH_INLINE bool QuatNormalised(const Quat& q)
{
  return QuatValid(q) && q.isNormal(EPH_QUAT_ERROR_LIMIT);
}

EPH_INLINE bool Matrix34Valid(const Matrix34& m)
{
  return Vector3Valid(m.r[0]) && Vector3Valid(m.r[1]) &&
         Vector3Valid(m.r[2]) && Vector3Valid(m.r[3]);
}

EPH_INLINE bool Matrix34Orthonormal(const Matrix34& m)
{
  return Matrix34Valid(m) && m.isValidTM(0.01f);
}

// Validation for generic types
inline void validateValue(float value)
{
  EPH_VALIDATOR(FloatValid(value), "value");
}
inline void validateValue(const Vector3& value)
{
  EPH_VALIDATOR(Vector3Valid(value), "value");
}
inline void validateValue(const Matrix34& value)
{
  EPH_VALIDATOR(Matrix34Valid(value), "value");
}
template<typename T>
void validateValue(T EPH_UNUSED(value))
{
}

} // namespace Validators
} // namespace eph
