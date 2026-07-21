// Quat.h
//
// Quaternion type for the epinephrine math layer, stored as x, y, z, w.
// Multiplication is the standard Hamilton product: (a * b) applied to a
// vector rotates it by b first and then by a.
// Header-only, C++14, no external dependencies.

#pragma once

#include "epinephrine/math/MathUtils.h"
#include "epinephrine/math/Vector3.h"

#include <cassert>
#include <cfloat>
#include <cmath>

namespace eph
{

// Below this dot-product value slerping two quaternions becomes inaccurate
// because they are too similar (and the fast arccos loses accuracy), so a
// plain lerp is used instead.
constexpr float QUATERNION_SLERP_LERP_ERROR_LIMIT = 0.05f;

// A division by a value below this limit is deemed to have the possibility of
// giving an inaccurate result (used by Vector3::slerp).
constexpr float ACCURATE_DIVISION_ERROR_LIMIT = 0.000001f;

#ifdef _MSC_VER
  #pragma warning (push)
  #pragma warning (disable : 4201) // nonstandard extension used: nameless struct/union
#endif

//----------------------------------------------------------------------------------------------------------------------
class alignas(16) Quat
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

  enum QuatConstruction
  {
    kIdentity
  };

  Quat() { } // default ctor leaves contents uninitialised

  Quat(QuatConstruction) { x = y = z = 0.0f; w = 1.0f; }

  Quat(const Quat& copy) : x(copy.x), y(copy.y), z(copy.z), w(copy.w) { }

  Quat(const Vector3& rotationVector, bool tanQuarterAngle)
  {
    fromRotationVector(rotationVector, tanQuarterAngle);
  }

  Quat(const Vector3& axis, float angle)
  {
    fromAxisAngle(axis, angle);
  }

  Quat(const Vector3& tanHalfAngleVec)
  {
    fromTanHalfAngleRotationVector(tanHalfAngleVec);
  }

  Quat(float inX, float inY, float inZ, float inW) : x(inX), y(inY), z(inZ), w(inW) { }

  float* getPtr() { return &f[0]; }
  const float* getPtr() const { return &f[0]; }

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

  Quat operator - () const { return Quat(-x, -y, -z, -w); }
  Quat operator ~ () const { return Quat(-x, -y, -z, w); } // conjugate

  Quat operator + (const Quat& q) const { return Quat(x + q.x, y + q.y, z + q.z, w + q.w); }
  Quat operator - (const Quat& q) const { return Quat(x - q.x, y - q.y, z - q.z, w - q.w); }

  Quat operator * (const Quat& q) const
  {
    Quat result(*this);
    result.multiply(q);
    return result;
  }

  void operator += (const Quat& q) { x += q.x; y += q.y; z += q.z; w += q.w; }
  void operator -= (const Quat& q) { x -= q.x; y -= q.y; z -= q.z; w -= q.w; }
  void operator *= (const Quat& q) { multiply(q); }

  bool operator == (const Quat& q) const { return ((x == q.x) && (y == q.y) && (z == q.z) && (w == q.w)); }
  bool operator != (const Quat& q) const { return !(*this == q); }

  Quat operator * (float scalar) const { return Quat(x * scalar, y * scalar, z * scalar, w * scalar); }
  void operator *= (float scalar) { x *= scalar; y *= scalar; z *= scalar; w *= scalar; }

  const Quat& operator = (const Quat& copy)
  {
    x = copy.x; y = copy.y; z = copy.z; w = copy.w;
    return *this;
  }

  // Set to the identity: x, y, z = 0 and w = 1.
  void identity()
  {
    x = y = z = 0.0f;
    w = 1.0f;
  }

  // Copy the local values to the quaternion specified.
  void copyTo(Quat& q)
  {
    q.x = x; q.y = y; q.z = z; q.w = w;
  }

  // Copy the input quaternion into the local quaternion.
  void set(const Quat& q)
  {
    x = q.x; y = q.y; z = q.z; w = q.w;
  }

  // Set values directly, in the order X Y Z W.
  void setXYZW(float inX, float inY, float inZ, float inW)
  {
    x = inX; y = inY; z = inZ; w = inW;
  }

  // Set values directly, in the order W X Y Z.
  void setWXYZ(float inW, float inX, float inY, float inZ)
  {
    x = inX; y = inY; z = inZ; w = inW;
  }

  // Sets the quaternion to -x, -y, -z, -w.
  void negate()
  {
    x = -x; y = -y; z = -z; w = -w;
  }

  // Invert the x, y, z components of this quaternion, producing the opposite
  // rotation (the inverse for a unit quaternion).
  void conjugate()
  {
    x = -x; y = -y; z = -z;
  }

  // The quaternion's angle of rotation, in radians within the range 0 to 2pi.
  float angle() const
  {
    const float clampedW = eph::clampValue(w, -1.0f, 1.0f);
    return 2.0f * fastArccos(clampedW);
  }

  // Angle of rotation between this and toQuat (the distance between both
  // quaternions), in radians within the range 0 to 2pi.
  float angleTo(const Quat& toQuat) const
  {
    const float clampedW = eph::clampValue(dot(toQuat), -1.0f, 1.0f);
    return 2.0f * fastArccos(clampedW);
  }

  // Compare this quaternion to the input within the given tolerance.
  bool compare(const Quat& q, const float tolerance) const
  {
    if (fabsf(x - q.x) > tolerance)
      return false;
    if (fabsf(y - q.y) > tolerance)
      return false;
    if (fabsf(z - q.z) > tolerance)
      return false;
    if (fabsf(w - q.w) > tolerance)
      return false;
    return true;
  }

  // Compare two quaternions within the given tolerance.
  static bool compare(const Quat& a, const Quat& b, const float tolerance)
  {
    return a.compare(b, tolerance);
  }

  // Four-component dot product of this quaternion with the input quaternion.
  float dot(const Quat& q) const
  {
    return (x * q.x + y * q.y + z * q.z + w * q.w);
  }

  // Normalise this quaternion; a near-zero quaternion becomes the identity.
  void normalise()
  {
    const float lengthSqr = magnitudeSquared();
    if (lengthSqr < FLT_EPSILON)
    {
      identity();
      return;
    }

    const float invLength = 1.0f / sqrtf(lengthSqr);
    x *= invLength;
    y *= invLength;
    z *= invLength;
    w *= invLength;
  }

  // Normalise the input quaternion, storing the result locally.
  void normalise(const Quat& q)
  {
    const float lengthSqr = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (lengthSqr < FLT_EPSILON)
    {
      identity();
      return;
    }

    const float invLength = 1.0f / sqrtf(lengthSqr);
    x = q.x * invLength;
    y = q.y * invLength;
    z = q.z * invLength;
    w = q.w * invLength;
  }

  // Normalise this quaternion, returning its original magnitude.
  float normaliseGetLength()
  {
    const float lengthSqr = magnitudeSquared();
    if (lengthSqr < FLT_EPSILON)
    {
      identity();
      return 0.0f;
    }

    const float invLength = 1.0f / sqrtf(lengthSqr);
    x *= invLength;
    y *= invLength;
    z *= invLength;
    w *= invLength;

    return invLength * lengthSqr;
  }

  // Normalise the input quaternion, storing the result locally and returning
  // the magnitude of q.
  float normaliseGetLength(const Quat& q)
  {
    const float lengthSqr = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (lengthSqr < FLT_EPSILON)
    {
      identity();
      return 0.0f;
    }

    const float invLength = 1.0f / sqrtf(lengthSqr);
    x = q.x * invLength;
    y = q.y * invLength;
    z = q.z * invLength;
    w = q.w * invLength;

    return invLength * lengthSqr;
  }

  // Normalise this quaternion using the fast reciprocal square root.
  void fastNormalise()
  {
    const float lengthSqr = magnitudeSquared();
    if (lengthSqr < FLT_EPSILON)
    {
      identity();
      return;
    }

    const float invLength = fastReciprocalSqrt(lengthSqr);
    x *= invLength;
    y *= invLength;
    z *= invLength;
    w *= invLength;
  }

  // Fast normalise of the input quaternion, storing the result locally.
  void fastNormalise(const Quat& q)
  {
    const float lengthSqr = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (lengthSqr < FLT_EPSILON)
    {
      identity();
      return;
    }

    const float invLength = fastReciprocalSqrt(lengthSqr);
    x = q.x * invLength;
    y = q.y * invLength;
    z = q.z * invLength;
    w = q.w * invLength;
  }

  // Returns the normalised version of this quaternion.
  Quat getNormalised() const
  {
    Quat result(*this);
    result.normalise();
    return result;
  }

  // Squared magnitude of the quaternion.
  float magnitudeSquared() const
  {
    return (x * x + y * y + z * z + w * w);
  }

  // Magnitude of the quaternion.
  float magnitude() const
  {
    return sqrtf(magnitudeSquared());
  }

  // Multiply this quaternion with the input quaternion (Hamilton product,
  // this = this * q), result stored locally.
  void multiply(const Quat& q)
  {
    const float tempW = q.w * w - q.x * x - q.y * y - q.z * z;
    const float tempX = q.w * x + q.x * w + y * q.z - z * q.y;
    const float tempY = q.w * y + q.y * w + z * q.x - x * q.z;
    const float tempZ = q.w * z + q.z * w + x * q.y - y * q.x;

    setWXYZ(tempW, tempX, tempY, tempZ);
  }

  // Multiply the two input quaternions (Hamilton product, this = a * b),
  // result stored locally.
  void multiply(const Quat& a, const Quat& b)
  {
    const float tempW = b.w * a.w - b.x * a.x - b.y * a.y - b.z * a.z;
    const float tempX = b.w * a.x + b.x * a.w + a.y * b.z - a.z * b.y;
    const float tempY = b.w * a.y + b.y * a.w + a.z * b.x - a.x * b.z;
    const float tempZ = b.w * a.z + b.z * a.w + a.x * b.y - a.y * b.x;

    setWXYZ(tempW, tempX, tempY, tempZ);
  }

  // Rotate the input vector by this quaternion (assumed normalised).
  Vector3 rotateVector(const Vector3& v) const
  {
    Vector3 result;
    const Vector3 qv(x, y, z);

    result.cross(qv, v);
    result *= (w * 2.0f);

    result += (v * (2.0f * (w * w) - 1.0f));
    result += (qv * (qv.dot(v) * 2.0f));

    return result;
  }

  // Rotate the input vector by this quaternion, result placed in vOutput.
  void rotateVector(const Vector3& vInput, Vector3& vOutput) const
  {
    Vector3 result(Vector3::InitZero);
    const Vector3 qv(x, y, z);

    result.cross(qv, vInput);
    result *= (w * 2.0f);

    result += (vInput * (2.0f * (w * w) - 1.0f));
    result += (qv * (qv.dot(vInput) * 2.0f));

    result.copyTo(vOutput);
  }

  // Rotate the input vector by the inverse of this quaternion (assumed
  // normalised).
  Vector3 inverseRotateVector(const Vector3& v) const
  {
    Vector3 result(Vector3::InitZero);
    const Vector3 qv(x, y, z);

    result.cross(qv, v);
    result *= (-w * 2.0f);

    result += (v * (2.0f * (w * w) - 1.0f));
    result += (qv * (qv.dot(v) * 2.0f));

    return result;
  }

  // Rotate the input vector by the inverse of this quaternion, result placed
  // in vOutput.
  void inverseRotateVector(const Vector3& vInput, Vector3& vOutput) const
  {
    Vector3 result(Vector3::InitZero);
    const Vector3 qv(x, y, z);

    result.cross(qv, vInput);
    result *= (-w * 2.0f);

    result += (vInput * (2.0f * (w * w) - 1.0f));
    result += (qv * (qv.dot(vInput) * 2.0f));

    result.copyTo(vOutput);
  }

  // The X axis of the orientation (the rotated unit X axis).
  Vector3 getXAxis() const
  {
    Vector3 result;
    const float s = 2.0f * w;
    const float x2 = 2.0f * x;
    result.x = x2 * x + s * w - 1.0f;
    result.y = x2 * y + s * z;
    result.z = x2 * z + s * -y;
    return result;
  }

  // The Y axis of the orientation (the rotated unit Y axis).
  Vector3 getYAxis() const
  {
    Vector3 result;
    const float s = 2.0f * w;
    const float y2 = 2.0f * y;
    result.x = y2 * x + s * -z;
    result.y = y2 * y + s * w - 1.0f;
    result.z = y2 * z + s * x;
    return result;
  }

  // The Z axis of the orientation (the rotated unit Z axis).
  Vector3 getZAxis() const
  {
    Vector3 result;
    const float s = 2.0f * w;
    const float z2 = 2.0f * z;
    result.x = x * z2 + s * y;
    result.y = y * z2 + s * -x;
    result.z = z * z2 + s * w - 1.0f;
    return result;
  }

  // Construct the quaternion from euler rotation angles, applied in order
  // X, Y, Z.
  void fromEulerXYZ(const Vector3& eulers)
  {
    const float chx = cosf(eulers.x / 2.0f);
    const float chy = cosf(eulers.y / 2.0f);
    const float chz = cosf(eulers.z / 2.0f);
    const float shx = sinf(eulers.x / 2.0f);
    const float shy = sinf(eulers.y / 2.0f);
    const float shz = sinf(eulers.z / 2.0f);
    w = chx * chy * chz - shx * shy * shz;
    x = shy * shz * chx + chy * chz * shx;
    y = shy * chz * chx + chy * shz * shx;
    z = chy * shz * chx - shy * chz * shx;
  }

  // Convert the quaternion to euler rotation angles, rotation order X, Y, Z.
  Vector3 toEulerXYZ() const
  {
    Vector3 result;

    // Handles non-unit quaternions.
    const float w2 = w * w;
    const float x2 = x * x;
    const float y2 = y * y;
    const float z2 = z * z;
    const float mag = w2 + x2 + y2 + z2;
    const float xypluswz = x * y + z * w;
    const float singularityMargin = 0.99f;
    const float singularityTest = 2.0f * (xypluswz) / (singularityMargin * mag);

    // Check for singularity straight up.
    if (singularityTest > 1.0f)
    {
      result.x = 0.0f;
      result.y = 2.0f * atan2f(x, w);
      result.z = PI_OVER_TWO;
    }
    // Check for singularity straight down.
    else if (singularityTest < -1.0f)
    {
      result.x = 0.0f;
      result.y = -2.0f * atan2f(x, w);
      result.z = -PI_OVER_TWO;
    }
    else
    {
      result.x = atan2f(2.0f * (x * w - y * z), w2 - x2 + y2 - z2);
      result.y = atan2f(2.0f * (y * w - x * z), w2 + x2 - y2 - z2);
      result.z = asinf(2.0f * xypluswz / mag);
    }

    return result;
  }

  // Set the quaternion from an axis (assumed normalised) and an angle in
  // radians.
  void fromAxisAngle(const Vector3& axis, float angle)
  {
    const float half_a = angle * 0.5f;
    const float s = sinf(half_a);
    const float c = cosf(half_a);

    w = c;
    x = s * axis.x;
    y = s * axis.y;
    z = s * axis.z;
  }

  // Convert the quaternion to an axis and an angle. The returned angle is in
  // radians within the range -pi to pi.
  void toAxisAngle(Vector3& axis, float& angle) const
  {
    const Vector3 v(x, y, z);
    const float sinHalfAngle = sqrtf(v.magnitudeSquared());
    if (sinHalfAngle < FLT_EPSILON)
    {
      // Small rotation angle: pick an arbitrary axis.
      angle = 0.0f;
      axis.set(1.0f, 0.0f, 0.0f);
    }
    else
    {
      angle = 2.0f * atan2f(sinHalfAngle, w);
      axis.setScaledVector(v, 1.0f / sinHalfAngle);
    }
  }

  // Set the quaternion from an axis and a tan-half-angle.
  void fromTanHalfAngleRotationVector(const Vector3& thaVec)
  {
    setXYZW(thaVec.x, thaVec.y, thaVec.z, 1.0f);
    fastNormalise();
  }

  // Set the quaternion from an axis and a tan-quarter-angle.
  void fromTanQuarterAngleRotationVector(const Vector3& thaVec)
  {
    const float mag2 = thaVec.magnitudeSquared();
    const float opm2 = 1.0f + mag2;
    const float fac = 2.0f / opm2;
    w = (1.0f - mag2) / opm2;
    x = thaVec.x * fac;
    y = thaVec.y * fac;
    z = thaVec.z * fac;
  }

  // Set the quaternion from a rotation vector (axis * angle in radians).
  void fromRotationVector(const Vector3& r)
  {
    // The rotation angle theta is the magnitude of the vector.
    const float theta = r.magnitude();
    if (theta < FLT_EPSILON)
    {
      identity();
    }
    else
    {
      const float halfAngle = 0.5f * theta;
      const float fac = sinf(halfAngle) / theta;
      w = cosf(halfAngle);

      x = r.x * fac;
      y = r.y * fac;
      z = r.z * fac;
    }
  }

  // Legacy overload: interprets r as a tan-quarter-angle rotation vector when
  // tanQuarterAngle is true.
  void fromRotationVector(const Vector3& r, bool tanQuarterAngle)
  {
    if (tanQuarterAngle)
      fromTanQuarterAngleRotationVector(r);
    else
      fromRotationVector(r);
  }

  // Convert the quaternion to a tan-quarter-angle rotation vector.
  Vector3 toTanQuarterAngleRotationVector() const
  {
    Vector3 v;

    // Check for a small angle. Also test the w component since numerical
    // error might mean it is larger than one.
    const float sinHalfAngle = sqrtf(x * x + y * y + z * z);
    if (sinHalfAngle < FLT_EPSILON || fabsf(w) >= 1.0f)
    {
      v.setToZero();
    }
    else
    {
      // Ensure shortest path rotation (theta < 180) by selecting the quat
      // with positive w (q and -q represent the same rotation). This also
      // avoids the singularity of f(w) = (1 - w) / (1 + w) as w approaches -1.
      float A;
      if (w >= 0.0f)
        A = sqrtf((1.0f - w) / (1.0f + w));
      else
        A = -sqrtf((1.0f + w) / (1.0f - w));

      // Compute the rotation vector tan(theta/4) * a.
      const float fac = A / sinHalfAngle;
      v.set(fac * x, fac * y, fac * z);
    }

    return v;
  }

  // Convert the quaternion to a rotation vector (axis * angle in radians).
  Vector3 toRotationVector() const
  {
    Vector3 v;

    // Check for a small rotation angle.
    const float sinHalfAngle = sqrtf(x * x + y * y + z * z);
    if (sinHalfAngle < FLT_EPSILON)
    {
      v.setToZero();
    }
    else
    {
      // Ensure shortest path rotation (theta < 180) by selecting the quat
      // with positive w (q and -q represent the same rotation).
      float A;
      if (w >= 0.0f)
        A = 2.0f * atan2f(sinHalfAngle, w);
      else
        A = -2.0f * atan2f(sinHalfAngle, -w);

      // Compute the rotation vector theta * a.
      const float fac = A / sinHalfAngle;
      v.set(fac * x, fac * y, fac * z);
    }

    return v;
  }

  // Legacy overload: returns a tan-quarter-angle rotation vector when
  // tanQuarterAngle is true.
  Vector3 toRotationVector(bool tanQuarterAngle) const
  {
    if (tanQuarterAngle)
      return toTanQuarterAngleRotationVector();
    else
      return toRotationVector();
  }

  // Calculates the quaternion required to rotate v1 into v2; v1 and v2 need
  // not be normalised.
  void forRotation(const Vector3& v1, const Vector3& v2)
  {
    Vector3 xyz;
    float dotProd = vDot(v1, v2);
    const float tol = FLT_EPSILON;

    const float K = sqrtf(v1.magnitudeSquared() * v2.magnitudeSquared());

    dotProd = eph::clampValue(dotProd, -K, K);

    // Test for zero-length input, to avoid an infinite loop. Return identity
    // (not much else to do).
    if (K < tol)
      identity();
    // Test if v1 and v2 are antiparallel, to avoid the singularity.
    else if (fabsf(dotProd + K) < tol * K)
    {
      Vector3 vMiddle;
      vMiddle.makeOrthogonal(v1);
      forRotation(vMiddle, v2);
      Quat q2;
      q2.forRotation(v1, vMiddle);
      multiply(q2);
    }
    else
    {
      // xyz is K * a * sin(theta), where a is the unit axis of rotation,
      // which equals 2 * K * a * sin(theta/2) * cos(theta/2).
      xyz.cross(v1, v2);

      // Put 2 * K * cos^2(theta/2) = dot + K into the w part, then normalise.
      setWXYZ(dotProd + K, xyz.x, xyz.y, xyz.z);
      normalise();
    }
  }

  // Spherical linear interpolation between qFrom and qTo by t (in 0..1);
  // result stored locally. If the inputs are normalised the result is
  // normalised within error limits. Uses the fast trig approximations.
  void slerp(const Quat& qFrom, const Quat& qTo, float t)
  {
    assert(0.0f <= t && t <= 1.0f);
    slerp(qFrom, qTo, t, qFrom.dot(qTo));
  }

  // As above, with the dot product between qFrom and qTo supplied by the
  // caller.
  void slerp(const Quat& qFrom, const Quat& qTo, float t, float fromDotTo)
  {
    assert(0.0f <= t && t <= 1.0f);

    // Correct for input quats in different semi-arcs.
    const float sgn = eph::floatSelect(fromDotTo, 1.0f, -1.0f);
    const Quat toQ = qTo * sgn;
    fromDotTo *= sgn;

    float startWeight, endWeight;
    if ((1.0f - fabsf(fromDotTo)) > QUATERNION_SLERP_LERP_ERROR_LIMIT)
    {
      // Input quaternions are different enough to perform a slerp; also the
      // fast arccos becomes inaccurate as the dot tends towards 1.
      const float angle = fastArccos(fromDotTo);
      const float s = fastSin(angle);
      startWeight = fastSin((1.0f - t) * angle) / s;
      endWeight = fastSin(t * angle) / s;
    }
    else
    {
      // Input quaternions are almost the same and slerping becomes
      // inaccurate, so do a lerp instead.
      startWeight = 1.0f - t;
      endWeight = t;
    }

    x = startWeight * qFrom.x + endWeight * toQ.x;
    y = startWeight * qFrom.y + endWeight * toQ.y;
    z = startWeight * qFrom.z + endWeight * toQ.z;
    w = startWeight * qFrom.w + endWeight * toQ.w;

    // Normalising is necessary because the fast trig is approximate and the
    // lerp path does not produce normal results.
    fastNormalise();
  }

  // Spherical linear interpolation between this quaternion and qTo by t
  // (in 0..1); result stored locally.
  void slerp(const Quat& qTo, float t)
  {
    assert(0.0f <= t && t <= 1.0f);
    slerp(qTo, t, dot(qTo));
  }

  // As above, with the dot product between this quaternion and qTo supplied
  // by the caller.
  void slerp(const Quat& qTo, float t, float fromDotTo)
  {
    assert(0.0f <= t && t <= 1.0f);

    // Correct for input quats in different semi-arcs.
    const float sgn = eph::floatSelect(fromDotTo, 1.0f, -1.0f);
    const Quat toQ = qTo * sgn;
    fromDotTo *= sgn;

    float startWeight, endWeight;
    if ((1.0f - fabsf(fromDotTo)) > QUATERNION_SLERP_LERP_ERROR_LIMIT)
    {
      const float angle = fastArccos(fromDotTo);
      const float s = fastSin(angle);
      startWeight = fastSin((1.0f - t) * angle) / s;
      endWeight = fastSin(t * angle) / s;
    }
    else
    {
      startWeight = 1.0f - t;
      endWeight = t;
    }

    x = startWeight * x + endWeight * toQ.x;
    y = startWeight * y + endWeight * toQ.y;
    z = startWeight * z + endWeight * toQ.z;
    w = startWeight * w + endWeight * toQ.w;

    fastNormalise();
  }

  // Fast spherical linear interpolation between qFrom and qTo by t (in 0..1).
  // Both quats must be in the same semi-arc (fromDotTo >= 0).
  void fastSlerp(const Quat& qFrom, const Quat& qTo, float t, float fromDotTo)
  {
    assert(fromDotTo >= 0.0f);
    assert(0.0f <= t && t <= 1.0f);

    const float recipOnePlusFromDotTo = 1.0f / (1.0f + fromDotTo);
    const float c1 =  1.570994357000f + (0.56429298590f + (-0.17836577170f + 0.043199493520f * fromDotTo) * fromDotTo) * fromDotTo;
    const float c3 = -0.646139638200f + (0.59456579360f + (0.08610323953f - 0.034651229280f * fromDotTo) * fromDotTo) * fromDotTo;
    const float c5 =  0.079498235210f + (-0.17304369310f + (0.10792795990f - 0.014393978010f * fromDotTo) * fromDotTo) * fromDotTo;
    const float c7 = -0.004354102836f + (0.01418962736f + (-0.01567189691f + 0.005848706227f * fromDotTo) * fromDotTo) * fromDotTo;

    const float T = 1.0f - t;
    const float t2 = t * t;
    const float T2 = T * T;
    const float startWeight = (c1 + (c3 + (c5 + c7 * T2) * T2) * T2) * T * recipOnePlusFromDotTo;
    const float endWeight   = (c1 + (c3 + (c5 + c7 * t2) * t2) * t2) * t * recipOnePlusFromDotTo;

    x = startWeight * qFrom.x + endWeight * qTo.x;
    y = startWeight * qFrom.y + endWeight * qTo.y;
    z = startWeight * qFrom.z + endWeight * qTo.z;
    w = startWeight * qFrom.w + endWeight * qTo.w;
  }

  // Fast spherical linear interpolation between this quaternion and qTo by t
  // (in 0..1). Both quats must be in the same semi-arc (fromDotTo >= 0).
  void fastSlerp(const Quat& qTo, float t, float fromDotTo)
  {
    assert(fromDotTo >= 0.0f);
    assert(0.0f <= t && t <= 1.0f);

    const float recipOnePlusFromDotTo = 1.0f / (1.0f + fromDotTo);
    const float c1 =  1.570994357000f + (0.56429298590f + (-0.17836577170f + 0.043199493520f * fromDotTo) * fromDotTo) * fromDotTo;
    const float c3 = -0.646139638200f + (0.59456579360f + (0.08610323953f - 0.034651229280f * fromDotTo) * fromDotTo) * fromDotTo;
    const float c5 =  0.079498235210f + (-0.17304369310f + (0.10792795990f - 0.014393978010f * fromDotTo) * fromDotTo) * fromDotTo;
    const float c7 = -0.004354102836f + (0.01418962736f + (-0.01567189691f + 0.005848706227f * fromDotTo) * fromDotTo) * fromDotTo;

    const float T = 1.0f - t;
    const float t2 = t * t;
    const float T2 = T * T;
    const float startWeight = (c1 + (c3 + (c5 + c7 * T2) * T2) * T2) * T * recipOnePlusFromDotTo;
    const float endWeight   = (c1 + (c3 + (c5 + c7 * t2) * t2) * t2) * t * recipOnePlusFromDotTo;

    x = startWeight * x + endWeight * qTo.x;
    y = startWeight * y + endWeight * qTo.y;
    z = startWeight * z + endWeight * qTo.z;
    w = startWeight * w + endWeight * qTo.w;
  }

  // Spherical linear interpolation between qFrom and qTo by t (in 0..1);
  // performs the fast slerp approximation when the quats are in the same
  // semi-arc, and the standard approximation for the longest path otherwise.
  void quickSlerp(const Quat& qFrom, const Quat& qTo, float t)
  {
    assert(0.0f <= t && t <= 1.0f);

    const float fromDotTo = qFrom.dot(qTo);
    if (fromDotTo >= 0.0f)
    {
      fastSlerp(qFrom, qTo, t, fromDotTo);
    }
    else
    {
      float startWeight, endWeight;
      if ((1.0f + fromDotTo) > QUATERNION_SLERP_LERP_ERROR_LIMIT)
      {
        // Input quaternions are different enough to perform a slerp.
        const float angle = fastArccos(fromDotTo);
        const float s = fastSin(angle);
        startWeight = fastSin((1.0f - t) * angle) / s;
        endWeight = fastSin(t * angle) / s;
      }
      else
      {
        startWeight = 1.0f - t;
        endWeight = t;
      }

      x = startWeight * qFrom.x + endWeight * qTo.x;
      y = startWeight * qFrom.y + endWeight * qTo.y;
      z = startWeight * qFrom.z + endWeight * qTo.z;
      w = startWeight * qFrom.w + endWeight * qTo.w;

      // Normalising is necessary because of numerical error and because the
      // lerp path does not produce normal results.
      fastNormalise();
    }
  }

  // Linear interpolation between qFrom and qTo by t (normally in 0..1, but
  // values outside the range are accepted); the result is normalised. Both
  // inputs should be normalised and similar for a sensible result.
  void lerp(const Quat& qFrom, const Quat& qTo, float t, float fromDotTo)
  {
    // Correct for input quats in different semi-arcs.
    const float sgn = eph::floatSelect(fromDotTo, 1.0f, -1.0f);
    const Quat toQ = qTo * sgn;

    const float startWeight = 1.0f - t;
    const float endWeight = t;

    x = startWeight * qFrom.x + endWeight * toQ.x;
    y = startWeight * qFrom.y + endWeight * toQ.y;
    z = startWeight * qFrom.z + endWeight * toQ.z;
    w = startWeight * qFrom.w + endWeight * toQ.w;

    // The result must always be normalised when lerping.
    fastNormalise();
  }

  // Linear interpolation between this quaternion and qTo by t; the result is
  // normalised.
  void lerp(const Quat& qTo, float t, float fromDotTo)
  {
    // Correct for input quats in different semi-arcs.
    const float sgn = eph::floatSelect(fromDotTo, 1.0f, -1.0f);
    const Quat toQ = qTo * sgn;

    const float startWeight = 1.0f - t;
    const float endWeight = t;

    x = startWeight * x + endWeight * toQ.x;
    y = startWeight * y + endWeight * toQ.y;
    z = startWeight * z + endWeight * toQ.z;
    w = startWeight * w + endWeight * toQ.w;

    fastNormalise();
  }

  // Checks that the quaternion does not contain any NaN or INF values.
  bool isValid() const
  {
    return (std::isfinite(x) && std::isfinite(y) && std::isfinite(z) && std::isfinite(w));
  }

  // Is this quaternion normalised (within error limits)?
  bool isNormal() const
  {
    const float magSq = magnitudeSquared();
    return fabsf(magSq - 1.0f) < IS_NORMAL_ERROR_LIMIT;
  }

  // Is this quaternion normalised (within the given tolerance)? Checks
  // whether the squared magnitude is within tolerance of 1.
  bool isNormal(float tolerance) const
  {
    const float magSq = magnitudeSquared();
    return fabsf(magSq - 1.0f) < tolerance;
  }

  // Set the quaternion from a quaternion log vector ((theta/2) * axis).
  void exp(const Vector3& v)
  {
    // The half angle theta/2 is the magnitude of the log vector.
    const float halfAngle = sqrtf(v.magnitudeSquared());
    if (halfAngle < FLT_EPSILON)
    {
      identity();
    }
    else
    {
      const float fac = sinf(halfAngle) / halfAngle;
      w = cosf(halfAngle);

      x = fac * v.x;
      y = fac * v.y;
      z = fac * v.z;
    }
  }

  // Approximation of exp() using the fast polynomial trig functions; maximum
  // error of order 2e-4 over the [0:2*pi] range.
  void fastExp(const Vector3& v)
  {
    const float halfAngle = fastSqrt(v.magnitudeSquared());
    if (halfAngle < FLT_EPSILON)
    {
      identity();
    }
    else
    {
      float fac;
      fastSinCos(halfAngle, fac, w);

      fac /= halfAngle;
      x = fac * v.x;
      y = fac * v.y;
      z = fac * v.z;
    }
  }

  // Convert the quaternion to a quaternion log vector ((theta/2) * axis).
  // Note: unlike toRotationVector() the log does not condition the quat to be
  // in the positive hemisphere, so it can encode shortest or longest path
  // rotation.
  Vector3 log() const
  {
    Vector3 v;

    // Check for a small rotation angle.
    const float sinHalfAngle = sqrtf(x * x + y * y + z * z);
    if (sinHalfAngle < FLT_EPSILON)
    {
      v.setToZero();
    }
    else
    {
      const float fac = atan2f(sinHalfAngle, w) / sinHalfAngle;
      v.set(fac * x, fac * y, fac * z);
    }
    return v;
  }

  // Approximation of log() using the fast polynomial trig functions; maximum
  // error of order 2e-4 over the [0:pi] range.
  Vector3 fastLog() const
  {
    Vector3 v;

    // Check for a small rotation angle.
    const float sinHalfAngle = fastSqrt(x * x + y * y + z * z);
    if (sinHalfAngle < FLT_EPSILON)
    {
      v.setToZero();
    }
    else
    {
      const float fac = fastAtan2(sinHalfAngle, w) / sinHalfAngle;
      v.set(fac * x, fac * y, fac * z);
    }
    return v;
  }
};

#ifdef _MSC_VER
  #pragma warning (pop)
#endif

//----------------------------------------------------------------------------------------------------------------------
inline Quat QuatIdentity() { return Quat(Quat::kIdentity); }

//----------------------------------------------------------------------------------------------------------------------
// Defined here because the implementation needs the quaternion type.
inline void Vector3::slerp(const Vector3& sourceVec0, const Vector3& sourceVec1, float alpha)
{
  const float vec0Length = sourceVec0.magnitude();
  const float vec1Length = sourceVec1.magnitude();

  if (vec0Length < ACCURATE_DIVISION_ERROR_LIMIT || vec1Length < ACCURATE_DIVISION_ERROR_LIMIT)
  {
    // One or both vectors are too short for an accurate slerp; approximate
    // with a lerp.
    lerp(sourceVec0, sourceVec1, alpha);
  }
  else
  {
    // Required length of the result.
    const float interpolatedLength = vec0Length + ((vec1Length - vec0Length) * alpha);

    // Normalise the source vectors.
    const Vector3 vec0 = sourceVec0 * (1.0f / vec0Length);
    const Vector3 vec1 = sourceVec1 * (1.0f / vec1Length);

    // Angle of rotation between the source vectors; clamp the dot product to
    // guard against rounding errors.
    float dotProd = vec0.dot(vec1);
    if (dotProd > 1.0f)
      dotProd = 1.0f;
    if (dotProd < -1.0f)
      dotProd = -1.0f;

    if (fabsf(fabsf(dotProd) - 1.0f) < ACCURATE_DIVISION_ERROR_LIMIT)
    {
      // Input vectors lie almost parallel (same or opposite direction), too
      // close together for an accurate slerp; lerp them instead.
      lerp(sourceVec0, sourceVec1, alpha);
    }
    else
    {
      const float scaledRotationAngle = acosf(dotProd) * alpha;
      assert(scaledRotationAngle == scaledRotationAngle);

      // Axis of rotation between the source vectors.
      Vector3 axisOfRotation;
      axisOfRotation.cross(vec0, vec1);
      axisOfRotation.normalise();

      // Rotate vec0 by the scaled angle to get the new direction vector.
      Quat scaledRotationQuat;
      scaledRotationQuat.fromAxisAngle(axisOfRotation, scaledRotationAngle);
      scaledRotationQuat.rotateVector(vec0, *this);

      // Scale the direction vector to the correct length.
      (*this) *= interpolatedLength;
    }
  }
}

} // namespace eph
