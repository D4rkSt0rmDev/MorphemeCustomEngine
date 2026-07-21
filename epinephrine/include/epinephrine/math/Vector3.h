// Vector3.h
//
// 3D vector type for the epinephrine math layer. Stored as four floats
// (x, y, z plus an unused w) so that arrays of vectors keep a 16-byte stride;
// the Matrix34 conversion routines rely on that layout.
// Header-only, C++14, no external dependencies.

#pragma once

#include "epinephrine/math/MathUtils.h"

#include <cassert>
#include <cfloat>
#include <cstdint>

namespace eph
{

class Matrix34;

#ifdef _MSC_VER
  #pragma warning (push)
  #pragma warning (disable : 4201) // nonstandard extension used: nameless struct/union
#endif

//----------------------------------------------------------------------------------------------------------------------
// A 3D vector with the usual set of functionality. For alignment and packing
// reasons it exists as a 4D vector, having a w component that is not used in
// any of the class' functions or operators.
//----------------------------------------------------------------------------------------------------------------------
class alignas(16) Vector3
{
public:

  union
  {
    struct
    {
      float x, y, z, w;
    };
    float f[4];
  };

  enum InitZeroType { InitZero };
  enum InitOneType { InitOne };
  enum InitOneXType { InitOneX };
  enum InitOneYType { InitOneY };
  enum InitOneZType { InitOneZ };
  enum InitType { InitTypeZero, InitTypeOne, InitTypeOneX, InitTypeOneY, InitTypeOneZ };

  Vector3() { } // default ctor leaves contents uninitialised
  Vector3(InitZeroType) { x = y = z = w = 0.0f; }
  Vector3(InitOneType) { x = y = z = w = 1.0f; }
  Vector3(InitOneXType) { x = 1.0f; y = z = w = 0.0f; }
  Vector3(InitOneYType) { y = 1.0f; z = x = w = 0.0f; }
  Vector3(InitOneZType) { z = 1.0f; x = y = w = 0.0f; }

  Vector3(InitType init)
  {
    switch (init)
    {
    case InitTypeZero: x = y = z = w = 0.0f; break;
    case InitTypeOne: x = y = z = w = 1.0f; break;
    case InitTypeOneX: x = 1.0f; y = z = w = 0.0f; break;
    case InitTypeOneY: y = 1.0f; z = x = w = 0.0f; break;
    case InitTypeOneZ: z = 1.0f; x = y = w = 0.0f; break;
    }
  }

  Vector3(const Vector3& copy) : x(copy.x), y(copy.y), z(copy.z), w(copy.w) { }
  Vector3(float inX, float inY) : x(inX), y(inY), z(0.0f), w(0.0f) { }
  Vector3(float inX, float inY, float inZ) : x(inX), y(inY), z(inZ), w(0.0f) { }
  Vector3(float inX, float inY, float inZ, float inW) : x(inX), y(inY), z(inZ), w(inW) { }

  float* getPtr() { return &f[0]; }
  const float* getPtr() const { return &f[0]; }

  const Vector3& operator = (const Vector3& copy)
  {
    x = copy.x; y = copy.y; z = copy.z; w = copy.w;
    return *this;
  }

  float& operator [] (int32_t index)
  {
    assert(index >= 0);
    assert(index <= 3);
    return f[index];
  }

  float operator [] (int32_t index) const
  {
    assert(index >= 0);
    assert(index <= 3);
    return f[index];
  }

  bool operator <  (const Vector3& v) const { return ((x < v.x) && (y < v.y) && (z < v.z)); }
  bool operator <= (const Vector3& v) const { return ((x <= v.x) && (y <= v.y) && (z <= v.z)); }
  bool operator >= (const Vector3& v) const { return ((x >= v.x) && (y >= v.y) && (z >= v.z)); }
  bool operator >  (const Vector3& v) const { return ((x > v.x) && (y > v.y) && (z > v.z)); }
  bool operator == (const Vector3& v) const { return ((x == v.x) && (y == v.y) && (z == v.z)); }
  bool operator != (const Vector3& v) const { return ((x != v.x) || (y != v.y) || (z != v.z)); }

  Vector3 operator - () const { return Vector3(-x, -y, -z); }
  Vector3 operator + (const Vector3& v) const { return Vector3(x + v.x, y + v.y, z + v.z); }
  Vector3 operator - (const Vector3& v) const { return Vector3(x - v.x, y - v.y, z - v.z); }
  Vector3 operator * (const Vector3& v) const { return Vector3(x * v.x, y * v.y, z * v.z); }
  Vector3 operator * (float fVal) const { return Vector3(x * fVal, y * fVal, z * fVal); }
  Vector3 operator / (float fVal) const { const float iF = 1.0f / fVal; return Vector3(x * iF, y * iF, z * iF); }

  void operator += (const Vector3& v) { x += v.x; y += v.y; z += v.z; }
  void operator -= (const Vector3& v) { x -= v.x; y -= v.y; z -= v.z; }
  void operator *= (const Vector3& v) { x *= v.x; y *= v.y; z *= v.z; }
  void operator *= (float fVal) { x *= fVal; y *= fVal; z *= fVal; }
  void operator /= (float fVal) { const float iF = 1.0f / fVal; x *= iF; y *= iF; z *= iF; }

  // Copy the local values to the vector specified (including w).
  void copyTo(Vector3& v) const
  {
    v.x = x; v.y = y; v.z = z; v.w = w;
  }

  // Set all components of this vector to 0.0f, including the w component.
  void setToZero() { x = y = z = w = 0.0f; }

  // Set all components of this vector to the given value, including the w component.
  void set(float all) { x = y = z = w = all; }

  // Set the components of this vector in one go (w is cleared).
  void set(float inX, float inY, float inZ)
  {
    x = inX; y = inY; z = inZ; w = 0.0f;
  }

  // Set the components of this vector in one go. Be aware that the w component
  // may be ignored and overwritten in other vector class functions.
  void set(float inX, float inY, float inZ, float inW)
  {
    x = inX; y = inY; z = inZ; w = inW;
  }

  // Copy the input vector into the local vector (w is cleared).
  void set(const Vector3& v)
  {
    x = v.x; y = v.y; z = v.z; w = 0.0f;
  }

  // Copy the input vector into this vector, multiplying each of the copied
  // values by multiplier.
  void setScaledVector(const Vector3& v, float multiplier)
  {
    x = v.x * multiplier;
    y = v.y * multiplier;
    z = v.z * multiplier;
  }

  // Copy the input vector into this vector, multiplying each of the copied
  // values by the associated values in multiplier.
  void setScaledVector(const Vector3& v, const Vector3& multiplier)
  {
    x = v.x * multiplier.x;
    y = v.y * multiplier.y;
    z = v.z * multiplier.z;
  }

  // Multiply each element of this vector by the corresponding elements in the
  // given vector; the w component is ignored.
  void multiplyElements(const Vector3& v)
  {
    x *= v.x; y *= v.y; z *= v.z;
  }

  // Divide each element of this vector by the corresponding elements in the
  // given vector; the w component is ignored.
  void divideElements(const Vector3& v)
  {
    x /= v.x; y /= v.y; z /= v.z;
  }

  // Compare this vector to the input within the given floating point tolerance.
  bool compare(const Vector3& v, const float tolerance) const
  {
    if (fabsf(x - v.x) > tolerance)
      return false;
    if (fabsf(y - v.y) > tolerance)
      return false;
    if (fabsf(z - v.z) > tolerance)
      return false;
    return true;
  }

  // Compare two vectors within the given floating point tolerance.
  static bool compare(const Vector3& a, const Vector3& b, const float tolerance)
  {
    return a.compare(b, tolerance);
  }

  // Set this vector to be the cross product of the two input vectors.
  void cross(const Vector3& a, const Vector3& b)
  {
    const float tempX = (a.y * b.z) - (a.z * b.y);
    const float tempY = (a.z * b.x) - (a.x * b.z);
    const float tempZ = (a.x * b.y) - (a.y * b.x);
    x = tempX; y = tempY; z = tempZ;
  }

  // Set this vector to be the cross product of this vector and the given input.
  void cross(const Vector3& v)
  {
    const float tempX = (y * v.z) - (z * v.y);
    const float tempY = (z * v.x) - (x * v.z);
    const float tempZ = (x * v.y) - (y * v.x);
    x = tempX; y = tempY; z = tempZ;
  }

  // Return the dot product of this vector with the input vector.
  float dot(const Vector3& v) const
  {
    return (x * v.x + y * v.y + z * v.z);
  }

  // Returns the vector with the component in dir (which does not need to be
  // normalised) removed.
  Vector3 getComponentOrthogonalToDir(const Vector3& dir) const
  {
    const float dirLenSq = dir.magnitudeSquared();
    return dirLenSq > 0.0f ? (*this) - dir * (dot(dir) / dirLenSq) : *this;
  }

  // Store per-component maximum values of the two input vectors.
  void maximum(const Vector3& a, const Vector3& b)
  {
    x = eph::maximum(a.x, b.x);
    y = eph::maximum(a.y, b.y);
    z = eph::maximum(a.z, b.z);
  }

  // Store per-component minimum values of the two input vectors.
  void minimum(const Vector3& a, const Vector3& b)
  {
    x = eph::minimum(a.x, b.x);
    y = eph::minimum(a.y, b.y);
    z = eph::minimum(a.z, b.z);
  }

  // Clamp the components of this vector between the two limits.
  void clampComponents(float minV, float maxV)
  {
    x = eph::clampValue(x, minV, maxV);
    y = eph::clampValue(y, minV, maxV);
    z = eph::clampValue(z, minV, maxV);
  }

  // Clamp the magnitude of this vector to the given limit. Returns true if
  // clamping occurred, false otherwise.
  bool clampMagnitude(float maxV)
  {
    assert(maxV >= 0.0f);
    const float magSqr = magnitudeSquared();
    if (magSqr > maxV * maxV)
    {
      *this *= maxV / sqrtf(magSqr);
      return true;
    }
    return false;
  }

  // Take the absolute value of each component.
  void abs()
  {
    x = fabsf(x);
    y = fabsf(y);
    z = fabsf(z);
  }

  // Sum of the absolute values of the components (L-1 norm).
  float summedAbs() const
  {
    return (fabsf(x) + fabsf(y) + fabsf(z));
  }

  // Sum of the absolute values of the components of this vector - b.
  float summedAbsDiff(const Vector3& b)
  {
    return fabsf(x - b.x) + fabsf(y - b.y) + fabsf(z - b.z);
  }

  // Maximum of the absolute values of the components (L-infinity norm).
  float maxAbs() const
  {
    const float absx = fabsf(x);
    const float absy = fabsf(y);
    const float absz = fabsf(z);
    return absx < absy ? eph::maximum(absy, absz) : eph::maximum(absx, absz);
  }

  // Magnitude (length) of the vector.
  float magnitude() const
  {
    return sqrtf(magnitudeSquared());
  }

  // Squared magnitude (length) of the vector.
  float magnitudeSquared() const
  {
    return (x * x + y * y + z * z);
  }

  // Distance from this point to the point specified.
  float distanceTo(const Vector3& v) const
  {
    const float dX = (v.x - x);
    const float dY = (v.y - y);
    const float dZ = (v.z - z);
    return sqrtf((dX * dX) + (dY * dY) + (dZ * dZ));
  }

  // Squared distance (no sqrt) from this point to the point specified.
  float distanceSquaredTo(const Vector3& v) const
  {
    const float dX = (v.x - x);
    const float dY = (v.y - y);
    const float dZ = (v.z - z);
    return (dX * dX) + (dY * dY) + (dZ * dZ);
  }

  // Return a normalised copy of this vector; returns defaultValue if the
  // magnitude was (effectively) zero.
  Vector3 getNormalised(InitType defaultValue = InitTypeOneX) const
  {
    Vector3 result(x, y, z, w);
    result.normalise(defaultValue);
    return result;
  }

  // Normalise this vector, returning its original magnitude.
  float normaliseGetLength(InitType defaultValue = InitTypeOneX)
  {
    const float length = magnitude();
    if (length == 0.0f)
    {
      *this = Vector3(defaultValue);
      return 0.0f;
    }

    const float invLength = 1.0f / length;
    x *= invLength;
    y *= invLength;
    z *= invLength;

    return length;
  }

  // Normalise this vector; a zero-length vector is replaced with InitTypeOneX.
  void normalise()
  {
    const float length = magnitude();
    if (length < FLT_MIN)
    {
      *this = Vector3(InitTypeOneX);
    }
    else
    {
      const float invLength = 1.0f / length;
      x *= invLength;
      y *= invLength;
      z *= invLength;
    }
  }

  // Normalise this vector; a zero-length vector is replaced with defaultValue.
  void normalise(InitType defaultValue)
  {
    const float length = magnitude();
    if (length < FLT_MIN)
    {
      *this = Vector3(defaultValue);
      return;
    }

    const float invLength = 1.0f / length;
    x *= invLength;
    y *= invLength;
    z *= invLength;
  }

  // Normalise this vector; a zero-length vector is replaced with defvec.
  void normaliseOrDef(const Vector3& defvec)
  {
    const float length = magnitude();
    if (length < FLT_MIN)
    {
      *this = defvec;
    }
    else
    {
      const float invLength = 1.0f / length;
      x *= invLength;
      y *= invLength;
      z *= invLength;
    }
  }

  // Normalise the input vector, storing the result locally and returning the
  // magnitude of v.
  float normaliseDep(const Vector3& v, InitType defaultValue = InitTypeOneX)
  {
    const float length = v.magnitude();
    if (length < FLT_MIN)
    {
      *this = Vector3(defaultValue);
      return 0.0f;
    }

    const float invLength = 1.0f / length;
    x = v.x * invLength;
    y = v.y * invLength;
    z = v.z * invLength;

    return length;
  }

  // Fast normalise of this vector; a zero-length vector is replaced with
  // InitTypeOneX.
  void fastNormalise()
  {
    const float length2 = magnitudeSquared();
    if (length2 < FLT_MIN)
    {
      *this = Vector3(InitTypeOneX);
    }
    else
    {
      const float invLength = fastReciprocalSqrt(length2);
      x *= invLength;
      y *= invLength;
      z *= invLength;
    }
  }

  // Fast normalise of this vector; a zero-length vector is replaced with
  // defaultValue.
  void fastNormalise(InitType defaultValue)
  {
    const float length2 = magnitudeSquared();
    if (length2 < FLT_MIN)
    {
      *this = Vector3(defaultValue);
      return;
    }

    const float invLength = fastReciprocalSqrt(length2);
    x *= invLength;
    y *= invLength;
    z *= invLength;
  }

  // Fast normalise of this vector; a zero-length vector is replaced with defvec.
  void fastNormaliseOrDef(const Vector3& defvec)
  {
    const float length2 = magnitudeSquared();
    if (length2 < FLT_MIN)
    {
      *this = defvec;
    }
    else
    {
      const float invLength = fastReciprocalSqrt(length2);
      x *= invLength;
      y *= invLength;
      z *= invLength;
    }
  }

  // Compute a unit vector orthogonal to the input vector.
  void makeOrthogonal(const Vector3& v)
  {
    Vector3 vNorm(v);
    vNorm.normalise();

    if (vNorm.z < 0.5f && vNorm.z > -0.5f)
      set(-vNorm.y, vNorm.x, 0.0f);
    else
      set(-vNorm.z, 0.0f, vNorm.x);

    normalise();
  }

  // Compute the result of 1.0f / each component of this vector.
  void reciprocal()
  {
    x = 1.0f / x;
    y = 1.0f / y;
    z = 1.0f / z;
  }

  // Linearly interpolate between vectors vFrom and vTo by t (in 0..1);
  // result is stored in this vector.
  void lerp(const Vector3& vFrom, const Vector3& vTo, float t)
  {
    x = vFrom.x + t * (vTo.x - vFrom.x);
    y = vFrom.y + t * (vTo.y - vFrom.y);
    z = vFrom.z + t * (vTo.z - vFrom.z);
  }

  // Linearly interpolate between this vector and vTo by t (in 0..1);
  // result is stored in this vector.
  void lerp(const Vector3& vTo, float t)
  {
    x = x + t * (vTo.x - x);
    y = y + t * (vTo.y - y);
    z = z + t * (vTo.z - z);
  }

  // Spherically interpolate between the two input vectors, linearly
  // interpolating both the angle between them and their lengths.
  // NOTE: the result becomes inaccurate as either input length tends to zero,
  // or if the vectors lie parallel in diametrically opposite directions.
  // Defined in Quat.h (needs the quaternion type).
  void slerp(const Vector3& sourceVec0, const Vector3& sourceVec1, float alpha);

  // Transform this vector by the full matrix. Defined in Matrix34.h.
  void transform(const Matrix34& m);

  // Transform this vector by the 3x3 rotation component of the matrix.
  // Defined in Matrix34.h.
  void rotate(const Matrix34& m);

  // Transform this vector by the inverse of the matrix. Defined in Matrix34.h.
  void inverseTransform(const Matrix34& m);

  // Transform this vector by the transpose of the 3x3 rotation component of
  // the matrix. Defined in Matrix34.h.
  void inverseRotate(const Matrix34& m);

  // Checks that the vector does not contain any NaN or INF values.
  bool isValid() const
  {
    return (std::isfinite(x) && std::isfinite(y) && std::isfinite(z));
  }

  // Is this vector normalised (within error limits)?
  bool isNormal() const
  {
    const float magSq = magnitudeSquared();
    return fabsf(magSq - 1.0f) < IS_NORMAL_ERROR_LIMIT;
  }

  // Is this vector normalised (within the given tolerance)? Checks whether
  // the squared magnitude is within tolerance of 1.
  bool isNormal(float tolerance) const
  {
    const float magSq = magnitudeSquared();
    return fabsf(magSq - 1.0f) < tolerance;
  }
};

#ifdef _MSC_VER
  #pragma warning (pop)
#endif

//----------------------------------------------------------------------------------------------------------------------
// A bank of useful constants as factory functions.
inline Vector3 Vector3XAxis() { return Vector3(1.0f, 0.0f, 0.0f); }
inline Vector3 Vector3YAxis() { return Vector3(0.0f, 1.0f, 0.0f); }
inline Vector3 Vector3ZAxis() { return Vector3(0.0f, 0.0f, 1.0f); }
inline Vector3 Vector3Zero()  { return Vector3(0.0f, 0.0f, 0.0f); }
inline Vector3 Vector3One()   { return Vector3(1.0f, 1.0f, 1.0f); }
inline Vector3 Vector3Half()  { return Vector3(0.5f, 0.5f, 0.5f); }

//----------------------------------------------------------------------------------------------------------------------
inline Vector3 operator * (float fVal, const Vector3& b)
{
  return Vector3(fVal * b.x, fVal * b.y, fVal * b.z);
}

//----------------------------------------------------------------------------------------------------------------------
// Commonly used vector functions that create new vector results directly.
inline float vDot(const Vector3& a, const Vector3& b)
{
  return a.dot(b);
}

inline float vDistanceBetween(const Vector3& vFrom, const Vector3& vTo)
{
  return vFrom.distanceTo(vTo);
}

inline Vector3 vNormalise(const Vector3& a)
{
  Vector3 result(a);
  result.normalise();
  return result;
}

inline Vector3 vCross(const Vector3& a, const Vector3& b)
{
  Vector3 result;
  result.cross(a, b);
  return result;
}

inline Vector3 vMin(const Vector3& a, const Vector3& b)
{
  Vector3 result;
  result.minimum(a, b);
  return result;
}

inline Vector3 vMax(const Vector3& a, const Vector3& b)
{
  Vector3 result;
  result.maximum(a, b);
  return result;
}

inline Vector3 vLerp(const Vector3& vFrom, const Vector3& vTo, float t)
{
  Vector3 result;
  result.lerp(vFrom, vTo, t);
  return result;
}

// Matrix-dependent free functions; defined in Matrix34.h.
Vector3 vTransform(const Vector3& v, const Matrix34& m);
Vector3 vRotate(const Vector3& v, const Matrix34& m);
Vector3 vInverseTransform(const Vector3& v, const Matrix34& m);
Vector3 vInverseRotate(const Vector3& v, const Matrix34& m);

//----------------------------------------------------------------------------------------------------------------------
// Compute the per-component bounds of an array of vectors.
inline void vBounds(uint32_t n, const Vector3* v, Vector3& minV, Vector3& maxV)
{
  assert(n > 0);
  assert(v);
  minV.set(v[0].x, v[0].y, v[0].z);
  maxV.set(v[0].x, v[0].y, v[0].z);

  for (uint32_t i = 1; i < n; ++i)
  {
    if (v[i].x < minV.x)
      minV.x = v[i].x;
    else if (v[i].x > maxV.x)
      maxV.x = v[i].x;

    if (v[i].y < minV.y)
      minV.y = v[i].y;
    else if (v[i].y > maxV.y)
      maxV.y = v[i].y;

    if (v[i].z < minV.z)
      minV.z = v[i].z;
    else if (v[i].z > maxV.z)
      maxV.z = v[i].z;
  }
}

} // namespace eph
