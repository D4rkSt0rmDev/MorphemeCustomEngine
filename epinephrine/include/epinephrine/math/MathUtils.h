// MathUtils.h
//
// Scalar math helpers, constants and fast polynomial approximations shared by
// the epinephrine math types (Vector3, Quat, Matrix34).
// Header-only, C++14, no external dependencies.

#pragma once

#include <cassert>
#include <cfloat>
#include <cmath>
#include <cstdint>

namespace eph
{

// Tolerance compared against the squared magnitude of a vector or quaternion
// to decide whether it is normalised.
constexpr float IS_NORMAL_ERROR_LIMIT = 0.000002f;

// Pi constants (written out in full so no division happens at runtime).
constexpr float PI           = 3.14159265358979323846f;
constexpr float PI_OVER_TWO  = 1.57079632679489661923f;
constexpr float PI_OVER_FOUR = 0.785398163397448309616f;
constexpr float ONE_OVER_PI  = 0.318309886183790671538f;
constexpr float TWO_OVER_PI  = 0.636619772367581343076f;

//----------------------------------------------------------------------------------------------------------------------
inline float degreesToRadians(float angle) { return angle * PI / 180.0f; }
inline float radiansToDegrees(float angle) { return angle * 180.0f / PI; }

template <class T> inline T degreesToRadians(const T& angle) { return angle * (PI / 180.0f); }
template <class T> inline T radiansToDegrees(const T& angle) { return angle * (180.0f / PI); }

//----------------------------------------------------------------------------------------------------------------------
// Branch-free style select: returns valGE when comparand >= 0, valLT otherwise.
inline float floatSelect(float comparand, float valGE, float valLT)
{
  return (comparand >= 0.0f ? valGE : valLT);
}

// signum(x) = { -1 if x < 0, 0 if x == 0, 1 if x > 0 }
inline float signum(float x)
{
  float val = floatSelect(x, x, -1.0f);
  val = floatSelect(-val, val, 1.0f);
  return val;
}

//----------------------------------------------------------------------------------------------------------------------
template <class T>
inline void swapValues(T& lhs, T& rhs)
{
  T temp = lhs;
  lhs = rhs;
  rhs = temp;
}

//----------------------------------------------------------------------------------------------------------------------
template <class T>
inline bool compare(T val1, T val2, T tol)
{
  return std::fabs(val1 - val2) < tol;
}

//----------------------------------------------------------------------------------------------------------------------
template <class T>
inline T maximum(T t1, T t2)
{
  return (t2 > t1 ? t2 : t1);
}

//----------------------------------------------------------------------------------------------------------------------
template <class T>
inline T minimum(T t1, T t2)
{
  return (t1 > t2 ? t2 : t1);
}

//----------------------------------------------------------------------------------------------------------------------
template <class T>
inline T clampValue(T val, T valuemin, T valuemax)
{
  assert(valuemin <= valuemax);
  return ((val < valuemin) ? valuemin : ((val > valuemax) ? valuemax : val));
}

//----------------------------------------------------------------------------------------------------------------------
// Returns true if value is in the closed interval [valuemin, valuemax].
template <class T>
inline bool valueInRange(T val, T valuemin, T valuemax)
{
  assert(valuemin <= valuemax);
  return ((valuemin <= val) && (val <= valuemax));
}

//----------------------------------------------------------------------------------------------------------------------
// Wraps val into [valuemin, valuemax). Beware: the generic version loops, so it
// can be slow when val is far outside the range; use the float specialisation
// for bounded cost.
template <class T>
inline void wrapValue(T& val, T valuemin, T valuemax)
{
  assert(valuemin < valuemax);
  const T delta(valuemax - valuemin);
  while (val < valuemin)
    val += delta;
  while (val >= valuemax)
    val -= delta;
}

template <>
inline void wrapValue<float>(float& val, float valuemin, float valuemax)
{
  assert(valuemin < valuemax);
  const float delta = valuemax - valuemin;

  // Map [valuemin, valuemax] onto the unit range, take the fractional part
  // with floor(), then map back. Bounded cost, no conditional branches.
  float u = (val - valuemin) / delta;
  u -= floorf(u);
  val = delta * u + valuemin;
}

//----------------------------------------------------------------------------------------------------------------------
template <class T>
inline T sqr(T val)
{
  return (val * val);
}

template <class T>
inline T cube(T val)
{
  return (val * val * val);
}

//----------------------------------------------------------------------------------------------------------------------
// Fast (reciprocal) square root. These are the generic, full-precision code
// paths; the names are kept so callers written against the fast-approx API
// keep compiling unchanged.
inline float fastReciprocalSqrt(float x)
{
  assert(x >= FLT_MIN);
  return 1.0f / sqrtf(x);
}

inline float fastSqrt(float x)
{
  assert(x >= 0.0f);
  return sqrtf(x);
}

//----------------------------------------------------------------------------------------------------------------------
// Fast approximate trig functions (polynomial, maximum error of order 5e-6 to
// 2e-4 depending on the function).

// Sine. x is assumed to be in the range [-PI, PI].
inline float fastSin(float x)
{
  assert(std::fabs(x) <= PI);

  const float two_pi = 2.0f / PI;
  const float map_a[5] = { -1.0f, 1.0f, 1.0f, -1.0f, -1.0f };
  const float map_b[5] = { -PI, 0.0f, 0.0f, PI, PI };
  const float coefs[4] = {
    1.0f,
    -0.166658378375724f,
    0.008314539677347f,
    -0.000185599017744f
  };

  // Determine which quadrant the value is in.
  const uint32_t quad = (uint32_t)(two_pi * x + 2.0f);

  // Modify x depending on the quadrant.
  x = map_a[quad] * x + map_b[quad];

  // Taylor series.
  const float x2 = x * x;
  return (coefs[0] + (coefs[1] + (coefs[2] + coefs[3] * x2) * x2) * x2) * x;
}

// Arcsine via minimax polynomial. x is assumed to be in the range [-1, 1].
inline float fastArcsin(float x)
{
  assert(x >= -1.0f);
  assert(x <= 1.0f);

  const float top0 = 1.507095111f;
  const float top1 = 1.103007131f;
  const float top2 = -2.144008022f;

  const float btm0 = 1.507171600f;
  const float btm1 = -0.4089766186f;
  const float btm2 = -0.9315200116f;
  const float btm3 = 0.2836182315f;
  const float btm4 = -0.1535779990f;

  const bool sign_test = x < 0.0f;
  x = sign_test ? -x : x;

  const float top    = top0 + (top1 + top2 * x) * x;
  const float bottom = btm0 + (btm1 + (btm2 + (btm3 + btm4 * x) * x) * x) * x;

  const float result = (top / bottom) - fastSqrt(1.0f - x * x);
  return sign_test ? -result : result;
}

// Arctan via the identity arctan(x) = arcsin(x / sqrt(1 + x^2)).
inline float fastArctan(float x)
{
  return fastArcsin(x * fastReciprocalSqrt(1.0f + x * x));
}

// Arccos via the identity arccos(x) = PI/2 - arcsin(x). x in [-1, 1].
inline float fastArccos(float x)
{
  return PI_OVER_TWO - fastArcsin(x);
}

// Combined sine/cosine. theta must be a positive (or only slightly negative,
// down to -PI/2) but otherwise arbitrary magnitude angle. Maximum error of
// order 2e-4.
inline void fastSinCos(float theta, float& s, float& c)
{
  assert(theta >= -1.570796326794897f);

  const float two_pi = 0.636619772367581f;
  const float pi_two = 1.570796326794897f;
  const float ang_offset[4] = { 0.0f, -1.570796326794897f, 0.0f, -1.570796326794897f };
  const uint32_t quad_map[4] = { 0, 1, 1, 0 };

  const float sin_coefs[2][3] = {
    { 1.0f, -0.16613412016702f, 0.007667296842758f },
    { -1.0f, 0.16613412016702f, -0.007667296842758f }
  };

  const float cos_coefs[2][4] = {
    { 1.0f, -0.50005809815278f, 0.041657257163128f, -0.001318224442104f },
    { -1.0f, 0.50005809815278f, -0.041657257163128f, 0.001318224442104f }
  };

  // Compute angle mapped into the [0:2pi] range.
  const uint32_t r = (uint32_t)(theta * two_pi); // which pi/2 segment
  const uint32_t quad = (r & 0x03);              // which pi/2 quadrant in [0:2*pi]
  const float alpha = (theta - r * pi_two) + ang_offset[quad]; // adjusted residual angle
  const float u = alpha * alpha;

  // Evaluate the Taylor series of the sine function.
  const float* coefs = sin_coefs[quad_map[quad]];
  s = alpha * (coefs[0] + (coefs[1] + coefs[2] * u) * u);

  // Evaluate the Taylor series of the cosine function.
  coefs = cos_coefs[quad_map[quad]];
  c = coefs[0] + (coefs[1] + (coefs[2] + coefs[3] * u) * u) * u;
}

// Arctangent of y / x using the signs of both parameters to determine the
// quadrant. Result in the range [-PI, PI]. Maximum error of order 2e-4.
inline float fastAtan2(float y, float x)
{
  assert(!(y == 0.0f && x == 0.0f));

  const float atan_coefs[3][5] = {
    { 0.0f, 0.999314747965817f, -0.322266683652863f, 0.14898078328198f, -0.040826575272239f },
    { 3.141592653589793f, 0.999314747965817f, -0.322266683652863f, 0.14898078328198f, -0.040826575272239f },
    { 1.570796326794897f, -0.999314747965817f, 0.322266683652863f, -0.14898078328198f, 0.040826575272239f }
  };

  float u;
  const float* coefs;

  if (fabsf(x) > fabsf(y))
  {
    // atan(u) = u - u^3/3 + u^5/5 - u^7/7 ...  -1 < u < 1
    coefs = atan_coefs[x < 0.0f];
    u = y / x;
  }
  else
  {
    // atan(u) = pi/2 - atan(1/u)       u < -1, u > 1
    u = x / y;
    coefs = atan_coefs[2];
  }

  // Check for negative angles.
  float theta = floatSelect(y, coefs[0], -coefs[0]);

  // Polynomial approximation for atan(u).
  const float uu = u * u;
  theta += u * (coefs[1] + (coefs[2] + (coefs[3] + coefs[4] * uu) * uu) * uu);

  return theta;
}

//----------------------------------------------------------------------------------------------------------------------
// Exponential smoothing towards a target value, stable at any time step.
// smoothTime is the timescale over which val approaches `to`.
template <class T>
inline void smoothExponential(
  T&          val,       ///< in/out: value to be smoothed.
  const float timeDelta, ///< in: time interval.
  const T&    to,        ///< in: the target value.
  const float smoothTime ///< in: timescale for smoothing.
  )
{
  float lambda = timeDelta / smoothTime;
  val = to + (val - to) / (1.0f + lambda + 0.5f * lambda * lambda);
}

//----------------------------------------------------------------------------------------------------------------------
// Critically damped method of making a variable smoothly approach a value.
// When calling this you need to keep track of the rate of change of the value (valRate).
template <typename T>
inline void SmoothCD(
  T&          val,       ///< in/out: value to be smoothed.
  T&          valRate,   ///< in/out: rate of change of the value.
  const float timeDelta, ///< in: time interval.
  const T&    to,        ///< in: the target value.
  const float smoothTime ///< in: timescale for smoothing.
  )
{
  if (smoothTime > 0.0f)
  {
    float omega = 2.0f / smoothTime;
    float x = omega * timeDelta;
    float exp = 1.0f / (1.0f + x + 0.48f * x * x + 0.235f * x * x * x);
    T change = val - to;
    T temp = (valRate + change * omega) * timeDelta;
    valRate = (valRate - temp * omega) * exp;
    val = to + (change + temp) * exp;
  }
  else if (timeDelta > 0.0f)
  {
    valRate = (to - val) / timeDelta;
    val = to;
  }
  else
  {
    val = to;
    valRate -= valRate; // zero it...
  }
}

} // namespace eph
