// Matrix34.h
//
// 3x4 affine transform for the epinephrine math layer. Laid out as four
// Vector3 rows (r[0..2] hold the 3x3 rotation/scale part, r[3] the
// translation); vectors are treated as row vectors, so v transformed by
// (a * b) equals (v transformed by a) then transformed by b.
// Header-only, C++14, no external dependencies.

#pragma once

#include "epinephrine/math/MathUtils.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"

#include <cassert>
#include <cfloat>
#include <cmath>
#include <cstdint>

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// A 3x4 matrix class, formed from Vector3 rows. In physical terms this makes
// it internally a 4x4 matrix, as the Vector3 rows are padded out to four
// floats in size.
//----------------------------------------------------------------------------------------------------------------------
class alignas(16) Matrix34
{
public:

  Vector3 r[4]; // 3x3 component + xyz translation

  // Enum used to pass to a Matrix34 constructor so that specific
  // initialisation logic can be used.
  enum MatrixConstruction
  {
    kZero,
    kIdentity,
  };

  Matrix34() { } // to init to something useful, use the ctor taking MatrixConstruction instead

  Matrix34(MatrixConstruction mc) { initialise(mc); }

  Matrix34(const Matrix34& copy) { initialise(copy); }

  Matrix34(const Vector3& xRow, const Vector3& yRow, const Vector3& zRow, const Vector3& trans)
  {
    initialise(xRow, yRow, zRow, trans);
  }

  Matrix34(const Quat& quat)
  {
    // Sets the rotation part only; the translation row is left uninitialised
    // (assign it with setTranslation() before using the full transform).
    fromQuat(quat);
  }

  Matrix34(const Quat& quat, const Vector3& trans)
  {
    fromQuat(quat);
    r[3] = trans;
  }

  // Initialisation functions (removes the necessity of constructing a
  // temporary).
  void initialise(MatrixConstruction mc)
  {
    if (mc == Matrix34::kIdentity)
      identity();
    else if (mc == Matrix34::kZero)
      zero();
  }

  void initialise(const Matrix34& copy)
  {
    r[0] = copy.r[0];
    r[1] = copy.r[1];
    r[2] = copy.r[2];
    r[3] = copy.r[3];
  }

  void initialise(const Vector3& xRow, const Vector3& yRow, const Vector3& zRow, const Vector3& trans)
  {
    r[0] = xRow;
    r[1] = yRow;
    r[2] = zRow;
    r[3] = trans;
  }

  void initialise(const Quat& quat)
  {
    // Sets the rotation part only; the translation row is left untouched.
    fromQuat(quat);
  }

  void initialise(const Quat& quat, const Vector3& trans)
  {
    fromQuat(quat);
    r[3] = trans;
  }

  const Matrix34& operator = (const Matrix34& m)
  {
    r[0] = m.r[0];
    r[1] = m.r[1];
    r[2] = m.r[2];
    r[3] = m.r[3];
    return *this;
  }

  // The multiplication operators call Matrix34::multiply().
  Matrix34 operator * (const Matrix34& m) const
  {
    Matrix34 result(*this);
    result.multiply(m);
    return result;
  }

  void operator *= (const Matrix34& m)
  {
    multiply(m);
  }

  Matrix34 operator + (const Matrix34& m) const
  {
    Matrix34 result(*this);
    result += m;
    return result;
  }

  void operator += (const Matrix34& m)
  {
    r[0] += m.r[0];
    r[1] += m.r[1];
    r[2] += m.r[2];
    r[3] += m.r[3];
  }

  Matrix34 operator * (const float rhs) const
  {
    Matrix34 result(*this);
    result *= rhs;
    return result;
  }

  void operator *= (const float rhs)
  {
    r[0] *= rhs;
    r[1] *= rhs;
    r[2] *= rhs;
    r[3] *= rhs;
  }

  float& operator () (int32_t row, int32_t column)
  {
    assert(row >= 0 && row < 4);
    assert(column >= 0 && column < 3);
    return r[row][column];
  }

  float operator () (int32_t row, int32_t column) const
  {
    assert(row >= 0 && row < 4);
    assert(column >= 0 && column < 3);
    return r[row][column];
  }

  Vector3& xAxis() { return r[0]; }
  Vector3& yAxis() { return r[1]; }
  Vector3& zAxis() { return r[2]; }
  Vector3& translation() { return r[3]; }

  const Vector3& xAxis() const { return r[0]; }
  const Vector3& yAxis() const { return r[1]; }
  const Vector3& zAxis() const { return r[2]; }
  const Vector3& translation() const { return r[3]; }

  void setXAxis(const Vector3& v) { r[0] = v; }
  void setYAxis(const Vector3& v) { r[1] = v; }
  void setZAxis(const Vector3& v) { r[2] = v; }
  void setTranslation(const Vector3& v) { r[3] = v; }

  // Compares the entire contents of this matrix against another, returning
  // true if their differences are within the given tolerance.
  bool compare(const Matrix34& m, const float tolerance) const
  {
    if (!r[0].compare(m.r[0], tolerance))
      return false;
    if (!r[1].compare(m.r[1], tolerance))
      return false;
    if (!r[2].compare(m.r[2], tolerance))
      return false;
    if (!r[3].compare(m.r[3], tolerance))
      return false;
    return true;
  }

  // Compares the translational contents of this matrix against another.
  bool compareTranslation(const Matrix34& m, const float tolerance) const
  {
    return r[3].compare(m.r[3], tolerance);
  }

  // Compares the rotational contents of this matrix against another.
  bool compareRotation(const Matrix34& m, const float tolerance) const
  {
    if (!r[0].compare(m.r[0], tolerance))
      return false;
    if (!r[1].compare(m.r[1], tolerance))
      return false;
    if (!r[2].compare(m.r[2], tolerance))
      return false;
    return true;
  }

  // Compares this matrix against another with zero tolerance.
  bool operator == (const Matrix34& rhs) const
  {
    return compare(rhs, 0.0f);
  }

  // Return the specified column of the 3x3 component as a Vector3; index is
  // a value between 0 and 2.
  Vector3 getColumn(uint32_t index) const
  {
    assert(index < 3);
    return Vector3(r[0][index], r[1][index], r[2][index]);
  }

  // Sets the specified column of the 3x3 component; index is a value between
  // 0 and 2.
  void setColumn(const Vector3& v, uint32_t index)
  {
    assert(index < 3);
    r[0][index] = v.x;
    r[1][index] = v.y;
    r[2][index] = v.z;
  }

  // Determinant of the 3x3 component.
  float determinant() const
  {
    float result;
    result = r[0].x * (r[1].y * r[2].z - r[2].y * r[1].z);
    result += r[1].x * (r[2].y * r[0].z - r[0].y * r[2].z);
    result += r[2].x * (r[0].y * r[1].z - r[1].y * r[0].z);
    return result;
  }

  // Test whether the 3x3 rotational component is an identity matrix within
  // the given tolerance.
  bool isIdentity3x3(float tolerance) const
  {
    Vector3 test(0.0f, 0.0f, 0.0f);
    for (int32_t i = 0; i < 3; ++i)
    {
      test[i] = 1.0f;
      if (test.summedAbsDiff(r[i]) > tolerance)
        return false;
      test[i] = 0.0f;
    }
    return true;
  }

  // Test whether this matrix is an identity matrix within the given
  // tolerance.
  bool isIdentity(float tolerance) const
  {
    Vector3 test(0.0f, 0.0f, 0.0f);
    for (int32_t i = 0; i < 3; ++i)
    {
      test[i] = 1.0f;
      if (test.summedAbsDiff(r[i]) > tolerance)
        return false;
      test[i] = 0.0f;
    }
    if (test.summedAbsDiff(r[3]) > tolerance)
      return false;
    return true;
  }

  // Test whether this matrix is a valid rotation matrix: the 3x3 component
  // must be orthonormal with a determinant of +1 (does not check the
  // translation is finite).
  bool isValidTM3x3(float tolerance) const
  {
    Matrix34 product, transposed;

    // Orthonormal 3x3 component test; true if A * At = I.
    transposed.transpose3x3(*this);
    product.multiply(*this, transposed);

    if (!product.isIdentity3x3(tolerance))
      return false;

    return (fabsf(determinant() - 1.0f) <= tolerance);
  }

  // Test whether this matrix is a valid transform matrix: the 3x3 component
  // must be orthonormal with a determinant of +1, and the translation must be
  // finite.
  bool isValidTM(float tolerance) const
  {
    if (!isValidTM3x3(tolerance))
      return false;

    if (!translation().isValid())
      return false;
    else
      return true;
  }

  // Test whether the 3x3 component is diagonal with identical values.
  bool isIsotropic() const
  {
    if (!((r[0].x == r[1].y) && (r[1].y == r[2].z)))
      return false;
    if (!((r[0].y == 0.0f) && (r[0].z == 0.0f) && (r[1].z == 0.0f)))
      return false;
    if (!((r[1].x == 0.0f) && (r[2].x == 0.0f) && (r[2].y == 0.0f)))
      return false;
    return true;
  }

  // Set the 3x3 component to the identity; translation is untouched.
  void identity3x3()
  {
    r[0].set(1.0f, 0.0f, 0.0f);
    r[1].set(0.0f, 1.0f, 0.0f);
    r[2].set(0.0f, 0.0f, 1.0f);
  }

  // Set the entire matrix to the identity.
  void identity()
  {
    identity3x3();
    r[3].setToZero();
  }

  // Set the 3x3 component to zero; translation is untouched.
  void zero3x3()
  {
    r[0].setToZero();
    r[1].setToZero();
    r[2].setToZero();
  }

  // Set the entire matrix to zero.
  void zero()
  {
    zero3x3();
    r[3].setToZero();
  }

  // Set the 3x3 component of this matrix to the first three rows of the
  // input matrix.
  void set3x3(const Matrix34& m)
  {
    r[0].set(m.r[0]);
    r[1].set(m.r[1]);
    r[2].set(m.r[2]);
  }

  // Set the entire matrix to the contents of the input matrix.
  void set(const Matrix34& m)
  {
    r[0] = m.r[0];
    r[1] = m.r[1];
    r[2] = m.r[2];
    r[3] = m.r[3];
  }

  // Set the 3x3 component to be a rotation of the given angle (radians)
  // around the X axis.
  void set3x3ToXRotation(float angleInRadians)
  {
    const float s = sinf(angleInRadians);
    const float c = cosf(angleInRadians);

    r[0].set(1.0f, 0.0f, 0.0f);
    r[1].set(0.0f, c, -s);
    r[2].set(0.0f, s, c);
  }

  // Set the 3x3 component to be a rotation of the given angle (radians)
  // around the Y axis.
  void set3x3ToYRotation(float angleInRadians)
  {
    const float s = sinf(angleInRadians);
    const float c = cosf(angleInRadians);

    r[0].set(c, 0.0f, -s);
    r[1].set(0.0f, 1.0f, 0.0f);
    r[2].set(s, 0.0f, c);
  }

  // Set the 3x3 component to be a rotation of the given angle (radians)
  // around the Z axis.
  void set3x3ToZRotation(float angleInRadians)
  {
    const float s = sinf(angleInRadians);
    const float c = cosf(angleInRadians);

    r[0].set(c, -s, 0.0f);
    r[1].set(s, c, 0.0f);
    r[2].set(0.0f, 0.0f, 1.0f);
  }

  // Add two matrices together, result stored in this matrix.
  void add(const Matrix34& a, const Matrix34& b)
  {
    r[0] = a.r[0] + b.r[0];
    r[1] = a.r[1] + b.r[1];
    r[2] = a.r[2] + b.r[2];
    r[3] = a.r[3] + b.r[3];
  }

  // Add the input matrix to this matrix.
  void add(const Matrix34& m)
  {
    r[0] += m.r[0];
    r[1] += m.r[1];
    r[2] += m.r[2];
    r[3] += m.r[3];
  }

  // Add the 3x3 component of the input matrix to this matrix.
  void add3x3(const Matrix34& m)
  {
    r[0] += m.r[0];
    r[1] += m.r[1];
    r[2] += m.r[2];
  }

  // Subtract two matrices (a - b), result stored in this matrix.
  void subtract(const Matrix34& a, const Matrix34& b)
  {
    r[0] = a.r[0] - b.r[0];
    r[1] = a.r[1] - b.r[1];
    r[2] = a.r[2] - b.r[2];
    r[3] = a.r[3] - b.r[3];
  }

  // Subtract the input matrix from this matrix.
  void subtract(const Matrix34& m)
  {
    r[0] -= m.r[0];
    r[1] -= m.r[1];
    r[2] -= m.r[2];
    r[3] -= m.r[3];
  }

  // 3x4 multiply of two matrices (this = a * b). For row-vector transforms
  // this applies a first, then b.
  void multiply(const Matrix34& a, const Matrix34& b)
  {
    const float xAxis_x = a.r[0].x * b.r[0].x + a.r[0].y * b.r[1].x + a.r[0].z * b.r[2].x;
    const float xAxis_y = a.r[0].x * b.r[0].y + a.r[0].y * b.r[1].y + a.r[0].z * b.r[2].y;
    const float xAxis_z = a.r[0].x * b.r[0].z + a.r[0].y * b.r[1].z + a.r[0].z * b.r[2].z;

    const float yAxis_x = a.r[1].x * b.r[0].x + a.r[1].y * b.r[1].x + a.r[1].z * b.r[2].x;
    const float yAxis_y = a.r[1].x * b.r[0].y + a.r[1].y * b.r[1].y + a.r[1].z * b.r[2].y;
    const float yAxis_z = a.r[1].x * b.r[0].z + a.r[1].y * b.r[1].z + a.r[1].z * b.r[2].z;

    const float zAxis_x = a.r[2].x * b.r[0].x + a.r[2].y * b.r[1].x + a.r[2].z * b.r[2].x;
    const float zAxis_y = a.r[2].x * b.r[0].y + a.r[2].y * b.r[1].y + a.r[2].z * b.r[2].y;
    const float zAxis_z = a.r[2].x * b.r[0].z + a.r[2].y * b.r[1].z + a.r[2].z * b.r[2].z;

    const float trans_x = a.r[3].x * b.r[0].x + a.r[3].y * b.r[1].x + a.r[3].z * b.r[2].x + b.r[3].x;
    const float trans_y = a.r[3].x * b.r[0].y + a.r[3].y * b.r[1].y + a.r[3].z * b.r[2].y + b.r[3].y;
    const float trans_z = a.r[3].x * b.r[0].z + a.r[3].y * b.r[1].z + a.r[3].z * b.r[2].z + b.r[3].z;

    r[0].set(xAxis_x, xAxis_y, xAxis_z);
    r[1].set(yAxis_x, yAxis_y, yAxis_z);
    r[2].set(zAxis_x, zAxis_y, zAxis_z);
    r[3].set(trans_x, trans_y, trans_z);
  }

  // 3x4 multiply of this matrix with the input matrix (this = this * m).
  void multiply(const Matrix34& m)
  {
    const float xAxis_x = r[0].x * m.r[0].x + r[0].y * m.r[1].x + r[0].z * m.r[2].x;
    const float xAxis_y = r[0].x * m.r[0].y + r[0].y * m.r[1].y + r[0].z * m.r[2].y;
    const float xAxis_z = r[0].x * m.r[0].z + r[0].y * m.r[1].z + r[0].z * m.r[2].z;

    const float yAxis_x = r[1].x * m.r[0].x + r[1].y * m.r[1].x + r[1].z * m.r[2].x;
    const float yAxis_y = r[1].x * m.r[0].y + r[1].y * m.r[1].y + r[1].z * m.r[2].y;
    const float yAxis_z = r[1].x * m.r[0].z + r[1].y * m.r[1].z + r[1].z * m.r[2].z;

    const float zAxis_x = r[2].x * m.r[0].x + r[2].y * m.r[1].x + r[2].z * m.r[2].x;
    const float zAxis_y = r[2].x * m.r[0].y + r[2].y * m.r[1].y + r[2].z * m.r[2].y;
    const float zAxis_z = r[2].x * m.r[0].z + r[2].y * m.r[1].z + r[2].z * m.r[2].z;

    const float trans_x = r[3].x * m.r[0].x + r[3].y * m.r[1].x + r[3].z * m.r[2].x + m.r[3].x;
    const float trans_y = r[3].x * m.r[0].y + r[3].y * m.r[1].y + r[3].z * m.r[2].y + m.r[3].y;
    const float trans_z = r[3].x * m.r[0].z + r[3].y * m.r[1].z + r[3].z * m.r[2].z + m.r[3].z;

    r[0].set(xAxis_x, xAxis_y, xAxis_z);
    r[1].set(yAxis_x, yAxis_y, yAxis_z);
    r[2].set(zAxis_x, zAxis_y, zAxis_z);
    r[3].set(trans_x, trans_y, trans_z);
  }

  // 4x4 multiply of two matrices (this = a * b). Be aware that this uses the
  // w (shear) components of the rows; most other functions in this class
  // assume those members are unused.
  void multiply4x4(const Matrix34& a, const Matrix34& b)
  {
    const float xAxis_x = a.r[0].x * b.r[0].x + a.r[0].y * b.r[1].x + a.r[0].z * b.r[2].x + a.r[0].w * b.r[3].x;
    const float xAxis_y = a.r[0].x * b.r[0].y + a.r[0].y * b.r[1].y + a.r[0].z * b.r[2].y + a.r[0].w * b.r[3].y;
    const float xAxis_z = a.r[0].x * b.r[0].z + a.r[0].y * b.r[1].z + a.r[0].z * b.r[2].z + a.r[0].w * b.r[3].z;
    const float xAxis_w = a.r[0].x * b.r[0].w + a.r[0].y * b.r[1].w + a.r[0].z * b.r[2].w + a.r[0].w * b.r[3].w;

    const float yAxis_x = a.r[1].x * b.r[0].x + a.r[1].y * b.r[1].x + a.r[1].z * b.r[2].x + a.r[1].w * b.r[3].x;
    const float yAxis_y = a.r[1].x * b.r[0].y + a.r[1].y * b.r[1].y + a.r[1].z * b.r[2].y + a.r[1].w * b.r[3].y;
    const float yAxis_z = a.r[1].x * b.r[0].z + a.r[1].y * b.r[1].z + a.r[1].z * b.r[2].z + a.r[1].w * b.r[3].z;
    const float yAxis_w = a.r[1].x * b.r[0].w + a.r[1].y * b.r[1].w + a.r[1].z * b.r[2].w + a.r[1].w * b.r[3].w;

    const float zAxis_x = a.r[2].x * b.r[0].x + a.r[2].y * b.r[1].x + a.r[2].z * b.r[2].x + a.r[2].w * b.r[3].x;
    const float zAxis_y = a.r[2].x * b.r[0].y + a.r[2].y * b.r[1].y + a.r[2].z * b.r[2].y + a.r[2].w * b.r[3].y;
    const float zAxis_z = a.r[2].x * b.r[0].z + a.r[2].y * b.r[1].z + a.r[2].z * b.r[2].z + a.r[2].w * b.r[3].z;
    const float zAxis_w = a.r[2].x * b.r[0].w + a.r[2].y * b.r[1].w + a.r[2].z * b.r[2].w + a.r[2].w * b.r[3].w;

    const float trans_x = a.r[3].x * b.r[0].x + a.r[3].y * b.r[1].x + a.r[3].z * b.r[2].x + a.r[3].w * b.r[3].x;
    const float trans_y = a.r[3].x * b.r[0].y + a.r[3].y * b.r[1].y + a.r[3].z * b.r[2].y + a.r[3].w * b.r[3].y;
    const float trans_z = a.r[3].x * b.r[0].z + a.r[3].y * b.r[1].z + a.r[3].z * b.r[2].z + a.r[3].w * b.r[3].z;
    const float trans_w = a.r[3].x * b.r[0].w + a.r[3].y * b.r[1].w + a.r[3].z * b.r[2].w + a.r[3].w * b.r[3].w;

    r[0].set(xAxis_x, xAxis_y, xAxis_z, xAxis_w);
    r[1].set(yAxis_x, yAxis_y, yAxis_z, yAxis_w);
    r[2].set(zAxis_x, zAxis_y, zAxis_z, zAxis_w);
    r[3].set(trans_x, trans_y, trans_z, trans_w);
  }

  // 3x3 multiply of two matrices, result stored in this matrix.
  void multiply3x3(const Matrix34& a, const Matrix34& b)
  {
    const float xAxis_x = a.r[0].x * b.r[0].x + a.r[0].y * b.r[1].x + a.r[0].z * b.r[2].x;
    const float xAxis_y = a.r[0].x * b.r[0].y + a.r[0].y * b.r[1].y + a.r[0].z * b.r[2].y;
    const float xAxis_z = a.r[0].x * b.r[0].z + a.r[0].y * b.r[1].z + a.r[0].z * b.r[2].z;

    const float yAxis_x = a.r[1].x * b.r[0].x + a.r[1].y * b.r[1].x + a.r[1].z * b.r[2].x;
    const float yAxis_y = a.r[1].x * b.r[0].y + a.r[1].y * b.r[1].y + a.r[1].z * b.r[2].y;
    const float yAxis_z = a.r[1].x * b.r[0].z + a.r[1].y * b.r[1].z + a.r[1].z * b.r[2].z;

    const float zAxis_x = a.r[2].x * b.r[0].x + a.r[2].y * b.r[1].x + a.r[2].z * b.r[2].x;
    const float zAxis_y = a.r[2].x * b.r[0].y + a.r[2].y * b.r[1].y + a.r[2].z * b.r[2].y;
    const float zAxis_z = a.r[2].x * b.r[0].z + a.r[2].y * b.r[1].z + a.r[2].z * b.r[2].z;

    r[0].set(xAxis_x, xAxis_y, xAxis_z);
    r[1].set(yAxis_x, yAxis_y, yAxis_z);
    r[2].set(zAxis_x, zAxis_y, zAxis_z);
  }

  // 3x3 multiply of this matrix with the input matrix.
  void multiply3x3(const Matrix34& m)
  {
    const float xAxis_x = r[0].x * m.r[0].x + r[0].y * m.r[1].x + r[0].z * m.r[2].x;
    const float xAxis_y = r[0].x * m.r[0].y + r[0].y * m.r[1].y + r[0].z * m.r[2].y;
    const float xAxis_z = r[0].x * m.r[0].z + r[0].y * m.r[1].z + r[0].z * m.r[2].z;

    const float yAxis_x = r[1].x * m.r[0].x + r[1].y * m.r[1].x + r[1].z * m.r[2].x;
    const float yAxis_y = r[1].x * m.r[0].y + r[1].y * m.r[1].y + r[1].z * m.r[2].y;
    const float yAxis_z = r[1].x * m.r[0].z + r[1].y * m.r[1].z + r[1].z * m.r[2].z;

    const float zAxis_x = r[2].x * m.r[0].x + r[2].y * m.r[1].x + r[2].z * m.r[2].x;
    const float zAxis_y = r[2].x * m.r[0].y + r[2].y * m.r[1].y + r[2].z * m.r[2].y;
    const float zAxis_z = r[2].x * m.r[0].z + r[2].y * m.r[1].z + r[2].z * m.r[2].z;

    r[0].set(xAxis_x, xAxis_y, xAxis_z);
    r[1].set(yAxis_x, yAxis_y, yAxis_z);
    r[2].set(zAxis_x, zAxis_y, zAxis_z);
  }

  // Transpose the 3x3 component of this matrix.
  void transpose3x3()
  {
    eph::swapValues(r[0].y, r[1].x);
    eph::swapValues(r[0].z, r[2].x);
    eph::swapValues(r[1].z, r[2].y);
  }

  // Transpose the whole 4x4 matrix (including the translation and the w
  // components).
  void transpose4x4()
  {
    eph::swapValues(r[0].y, r[1].x);
    eph::swapValues(r[0].z, r[2].x);
    eph::swapValues(r[1].z, r[2].y);

    eph::swapValues(r[3].x, r[0].w);
    eph::swapValues(r[3].y, r[1].w);
    eph::swapValues(r[3].z, r[2].w);
  }

  // Set the 3x3 component of this matrix to the transpose of the 3x3
  // component of the input matrix.
  void transpose3x3(const Matrix34& m)
  {
    const float xAxis_y = m.r[1].x;
    const float xAxis_z = m.r[2].x;

    const float yAxis_x = m.r[0].y;
    const float yAxis_z = m.r[2].y;

    const float zAxis_x = m.r[0].z;
    const float zAxis_y = m.r[1].z;

    r[0].set(m.r[0].x, xAxis_y, xAxis_z);
    r[1].set(yAxis_x, m.r[1].y, yAxis_z);
    r[2].set(zAxis_x, zAxis_y, m.r[2].z);
  }

  // Invert the 3x3 component of this matrix. Note: this transposes the
  // rotation to invert it; it will not work with matrices that have scaling.
  void invertFast3x3()
  {
    eph::swapValues(r[0].y, r[1].x);
    eph::swapValues(r[0].z, r[2].x);
    eph::swapValues(r[1].z, r[2].y);
  }

  // Invert this matrix (rigid transforms only). Note: this transposes the
  // rotation to invert it; it will not work with matrices that have scaling.
  void invertFast()
  {
    const Vector3 copyTrans(r[3]);

    // Multiply the position vector by -1 * inv(rotation matrix).
    r[3].x = -(r[0].x * copyTrans.x + r[0].y * copyTrans.y + r[0].z * copyTrans.z);
    r[3].y = -(r[1].x * copyTrans.x + r[1].y * copyTrans.y + r[1].z * copyTrans.z);
    r[3].z = -(r[2].x * copyTrans.x + r[2].y * copyTrans.y + r[2].z * copyTrans.z);

    invertFast3x3();
  }

  // Set this matrix to be the inverse of the 3x3 component of the input
  // matrix (rigid rotations only).
  void invertFast3x3(const Matrix34& m)
  {
    r[0].set(m.r[0]);
    r[1].set(m.r[1]);
    r[2].set(m.r[2]);

    invertFast3x3();
  }

  // Set this matrix to be the inverse of the input matrix (rigid transforms
  // only).
  void invertFast(const Matrix34& m)
  {
    // Multiply the position vector by -1 * inv(rotation matrix).
    r[3].x = -(m.r[0].x * m.r[3].x + m.r[0].y * m.r[3].y + m.r[0].z * m.r[3].z);
    r[3].y = -(m.r[1].x * m.r[3].x + m.r[1].y * m.r[3].y + m.r[1].z * m.r[3].z);
    r[3].z = -(m.r[2].x * m.r[3].x + m.r[2].y * m.r[3].y + m.r[2].z * m.r[3].z);

    invertFast3x3(m);
  }

  // Invert the 3x3 component of this matrix. Returns false if the matrix is
  // singular; on failure the original contents are not modified.
  bool invert3x3()
  {
    const float d00 = (r[1].y * r[2].z - r[2].y * r[1].z);
    const float d01 = (r[2].y * r[0].z - r[0].y * r[2].z);
    const float d02 = (r[0].y * r[1].z - r[1].y * r[0].z);

    // Early out if the matrix is singular.
    float det = (r[0].x * d00) + (r[1].x * d01) + (r[2].x * d02);
    if (det == 0.0f)
      return false;

    const float d10 = (r[1].z * r[2].x - r[1].x * r[2].z);
    const float d11 = (r[0].x * r[2].z - r[0].z * r[2].x);
    const float d12 = (r[0].z * r[1].x - r[0].x * r[1].z);

    const float d20 = (r[1].x * r[2].y - r[1].y * r[2].x);
    const float d21 = (r[0].y * r[2].x - r[0].x * r[2].y);
    const float d22 = (r[0].x * r[1].y - r[0].y * r[1].x);

    det = 1.0f / det;

    r[0].set(d00 * det, d01 * det, d02 * det);
    r[1].set(d10 * det, d11 * det, d12 * det);
    r[2].set(d20 * det, d21 * det, d22 * det);
    return true;
  }

  // Invert this matrix (handles scaling). Returns false if the matrix is
  // singular; on failure the original contents are not modified.
  bool invert()
  {
    if (invert3x3())
    {
      const Vector3 copyTrans(r[3]);

      // Multiply the position vector by -1 * inv(rotation matrix).
      r[3].x = -(r[0].x * copyTrans.x + r[1].x * copyTrans.y + r[2].x * copyTrans.z);
      r[3].y = -(r[0].y * copyTrans.x + r[1].y * copyTrans.y + r[2].y * copyTrans.z);
      r[3].z = -(r[0].z * copyTrans.x + r[1].z * copyTrans.y + r[2].z * copyTrans.z);

      return true;
    }
    return false;
  }

  // Set this matrix to be the inverse of the 3x3 component of the input
  // matrix. Returns false if the matrix is singular; on failure the original
  // contents are not modified.
  bool invert3x3(const Matrix34& m)
  {
    Matrix34 temporary(m);

    if (temporary.invert3x3())
    {
      r[0].set(temporary.r[0]);
      r[1].set(temporary.r[1]);
      r[2].set(temporary.r[2]);

      return true;
    }
    return false;
  }

  // Set this matrix to be the inverse of the input matrix. Returns false if
  // the matrix is singular; on failure the original contents are not
  // modified.
  bool invert(const Matrix34& m)
  {
    Matrix34 temporary(m);

    if (temporary.invert3x3())
    {
      r[0].set(temporary.r[0]);
      r[1].set(temporary.r[1]);
      r[2].set(temporary.r[2]);

      // Multiply the position vector by -1 * inv(rotation matrix).
      r[3].x = -(r[0].x * m.r[3].x + r[1].x * m.r[3].y + r[2].x * m.r[3].z);
      r[3].y = -(r[0].y * m.r[3].x + r[1].y * m.r[3].y + r[2].y * m.r[3].z);
      r[3].z = -(r[0].z * m.r[3].x + r[1].z * m.r[3].y + r[2].z * m.r[3].z);

      return true;
    }
    return false;
  }

  // Scale this matrix (including translation) by the amount specified.
  void scale(float f)
  {
    r[0] *= f;
    r[1] *= f;
    r[2] *= f;
    r[3] *= f;
  }

  // Scale this matrix (including translation) per component.
  void scale(const Vector3& v)
  {
    r[0].multiplyElements(v);
    r[1].multiplyElements(v);
    r[2].multiplyElements(v);
    r[3].multiplyElements(v);
  }

  // Scale the 3x3 component of this matrix by the amount specified.
  void scale3x3(float f)
  {
    r[0] *= f;
    r[1] *= f;
    r[2] *= f;
  }

  // Scale the 3x3 component of this matrix per component.
  void scale3x3(const Vector3& v)
  {
    r[0].multiplyElements(v);
    r[1].multiplyElements(v);
    r[2].multiplyElements(v);
  }

  // Transform the input vector by the full matrix, in place.
  void transformVector(Vector3& v) const
  {
    const float newX = v.x * r[0].x + v.y * r[1].x + v.z * r[2].x + r[3].x;
    const float newY = v.x * r[0].y + v.y * r[1].y + v.z * r[2].y + r[3].y;
    const float newZ = v.x * r[0].z + v.y * r[1].z + v.z * r[2].z + r[3].z;
    v.x = newX;
    v.y = newY;
    v.z = newZ;
  }

  // Transform the input vector by the full matrix and return it.
  Vector3 getTransformedVector(const Vector3& v) const
  {
    Vector3 result;
    transformVector(v, result);
    return result;
  }

  // Transform the input vector by the 3x3 rotation component, in place.
  void rotateVector(Vector3& v) const
  {
    const float newX = v.x * r[0].x + v.y * r[1].x + v.z * r[2].x;
    const float newY = v.x * r[0].y + v.y * r[1].y + v.z * r[2].y;
    const float newZ = v.x * r[0].z + v.y * r[1].z + v.z * r[2].z;
    v.x = newX;
    v.y = newY;
    v.z = newZ;
  }

  // Transform the input vector by the 3x3 rotation component and return it.
  Vector3 getRotatedVector(const Vector3& v) const
  {
    Vector3 result;
    rotateVector(v, result);
    return result;
  }

  // Transform the input vector by the inverse of the full matrix, in place.
  void inverseTransformVector(Vector3& v) const
  {
    const Vector3 t = v - r[3];

    const float newX = t.x * r[0].x + t.y * r[0].y + t.z * r[0].z;
    const float newY = t.x * r[1].x + t.y * r[1].y + t.z * r[1].z;
    const float newZ = t.x * r[2].x + t.y * r[2].y + t.z * r[2].z;
    v.x = newX;
    v.y = newY;
    v.z = newZ;
  }

  // Transform the input vector by the transpose of the 3x3 rotation
  // component, in place.
  void inverseRotateVector(Vector3& v) const
  {
    const float newX = v.x * r[0].x + v.y * r[0].y + v.z * r[0].z;
    const float newY = v.x * r[1].x + v.y * r[1].y + v.z * r[1].z;
    const float newZ = v.x * r[2].x + v.y * r[2].y + v.z * r[2].z;
    v.x = newX;
    v.y = newY;
    v.z = newZ;
  }

  // Transform the input vector by the full matrix; result stored in out.
  void transformVector(const Vector3& in, Vector3& out) const
  {
    out.x = in.x * r[0].x + in.y * r[1].x + in.z * r[2].x + r[3].x;
    out.y = in.x * r[0].y + in.y * r[1].y + in.z * r[2].y + r[3].y;
    out.z = in.x * r[0].z + in.y * r[1].z + in.z * r[2].z + r[3].z;
  }

  // Transform the input vector by the full 4x4 matrix (uses the w components).
  void transformVectorFull(Vector3& in, Vector3& out) const
  {
    out.x = in.x * r[0].x + in.y * r[1].x + in.z * r[2].x + in.w * r[3].x;
    out.y = in.x * r[0].y + in.y * r[1].y + in.z * r[2].y + in.w * r[3].y;
    out.z = in.x * r[0].z + in.y * r[1].z + in.z * r[2].z + in.w * r[3].z;
    out.w = in.x * r[0].w + in.y * r[1].w + in.z * r[2].w + in.w * r[3].w;
  }

  // Transform the input vector by the 3x3 rotation component; result stored
  // in out.
  void rotateVector(const Vector3& in, Vector3& out) const
  {
    out.x = in.x * r[0].x + in.y * r[1].x + in.z * r[2].x;
    out.y = in.x * r[0].y + in.y * r[1].y + in.z * r[2].y;
    out.z = in.x * r[0].z + in.y * r[1].z + in.z * r[2].z;
  }

  // Transform the input vector by the inverse of the full matrix; result
  // stored in out.
  void inverseTransformVector(const Vector3& in, Vector3& out) const
  {
    const Vector3 t = in - r[3];

    out.x = t.x * r[0].x + t.y * r[0].y + t.z * r[0].z;
    out.y = t.x * r[1].x + t.y * r[1].y + t.z * r[1].z;
    out.z = t.x * r[2].x + t.y * r[2].y + t.z * r[2].z;
  }

  // Transform the input vector by the transpose of the 3x3 rotation
  // component; result stored in out.
  void inverseRotateVector(const Vector3& in, Vector3& out) const
  {
    out.x = in.x * r[0].x + in.y * r[0].y + in.z * r[0].z;
    out.y = in.x * r[1].x + in.y * r[1].y + in.z * r[1].z;
    out.z = in.x * r[2].x + in.y * r[2].y + in.z * r[2].z;
  }

  // Orthonormalise the 3x3 component (Gram-Schmidt on the rows, keeping the
  // X row direction).
  void orthonormalise()
  {
    r[0].normaliseGetLength(Vector3::InitTypeOneX);
    const float dotProd = r[0].dot(r[1]);

    r[1] += (r[0] * -dotProd);
    r[1].normaliseGetLength(Vector3::InitTypeOneY);

    r[2].cross(r[0], r[1]);
  }

  // Interpolate between matrices a and b by t (in 0..1). The rotation parts
  // are converted to quaternions and slerped; the translation is lerped.
  void interpolate(const Matrix34& a, const Matrix34& b, float t)
  {
    // Short-cut blends.
    if (t == 0.0f)
      set(a);
    else if (t == 1.0f)
      set(b);
    else
    {
      const Quat aRot = a.toQuat();
      const Quat bRot = b.toQuat();
      Quat result;
      result.slerp(aRot, bRot, t, aRot.dot(bRot));

      fromQuat(result);

      r[3].lerp(a.r[3], b.r[3], t);
    }
  }

  // Interpolate between this matrix and m by t (in 0..1).
  void interpolate(const Matrix34& m, float t)
  {
    // Short-cut blends.
    if (t == 1.0f)
      set(m);
    else if (t != 0.0f)
    {
      const Quat aRot = toQuat();
      const Quat bRot = m.toQuat();
      Quat result;
      result.slerp(aRot, bRot, t, aRot.dot(bRot));

      fromQuat(result);

      r[3].lerp(m.r[3], t);
    }
  }

  // Interpolate between matrices a and b with independent weights per degree
  // of freedom (each in 0..1); wtx/wty/wtz are the translational weights and
  // wrx/wry/wrz the rotational ones. The rotational blend uses rotation
  // vectors to do independent lerps on each rotational dof.
  void interpolate6dof(
    const Matrix34& a, const Matrix34& b,
    float wtx, float wty, float wtz,
    float wrx, float wry, float wrz)
  {
    // Short-cut blends.
    const float sum = wtx + wty + wtz + wrx + wry + wrz;
    if (sum == 0.0f)
      set(a);
    else if (sum == 6.0f)
      set(b);
    else
    {
      // Rotation vector taking us between the transforms. This takes a to b,
      // which is inv(a) * b, but quats act as a premultiply so it is
      // b.toQuat() * a.toQuat().conjugate().
      const Quat aQ = a.toQuat();
      Quat aQt = aQ;
      aQt.conjugate();
      const Vector3 rv = (b.toQuat() * aQt).toRotationVector();
      const Vector3 blendedr(rv.x * wrx, rv.y * wry, rv.z * wrz);
      Quat q;
      q.fromRotationVector(blendedr);
      fromQuat(q * aQ);

      // Linear interpolation of each translation component independently.
      r[3].x = (1.0f - wtx) * a.r[3].x + wtx * b.r[3].x;
      r[3].y = (1.0f - wty) * a.r[3].y + wty * b.r[3].y;
      r[3].z = (1.0f - wtz) * a.r[3].z + wtz * b.r[3].z;
    }
  }

  // Interpolate between this matrix and m with independent weights per degree
  // of freedom (each in 0..1).
  void interpolate6dof(
    const Matrix34& m,
    float wtx, float wty, float wtz,
    float wrx, float wry, float wrz)
  {
    // Short-cut blends.
    const float sum = wtx + wty + wtz + wrx + wry + wrz;
    if (sum == 6.0f)
      set(m);
    else if (sum != 0.0f)
    {
      const Quat aQ = toQuat();
      Quat qt = aQ;
      qt.conjugate();
      const Vector3 rv = (m.toQuat() * qt).toRotationVector();
      const Vector3 blendedr(rv.x * wrx, rv.y * wry, rv.z * wrz);
      Quat q;
      q.fromRotationVector(blendedr);
      fromQuat(q * aQ);

      r[3].x = (1.0f - wtx) * r[3].x + wtx * m.r[3].x;
      r[3].y = (1.0f - wty) * r[3].y + wty * m.r[3].y;
      r[3].z = (1.0f - wtz) * r[3].z + wtz * m.r[3].z;
    }
  }

  // Construct the 3x3 rotation component from euler angles (radians) applied
  // in order X, Y, Z. Translation is untouched.
  void fromEulerXYZ(const Vector3& eulers)
  {
    // Shoemake's method (Graphics Gems IV) for the X-Y-Z rotation order.
    double ti, tj, th, ci, cj, ch, si, sj, sh, cc, cs, sc, ss;
    const int i = 0, j = 1, k = 2;
    ti = eulers.x; tj = eulers.y; th = eulers.z;
    ci = cos(ti); cj = cos(tj); ch = cos(th);
    si = sin(ti); sj = sin(tj); sh = sin(th);
    cc = ci * ch; cs = ci * sh; sc = si * ch; ss = si * sh;

    r[i][i] = (float)(cj * ch); r[i][j] = (float)(sj * sc - cs); r[i][k] = (float)(sj * cc + ss);
    r[j][i] = (float)(cj * sh); r[j][j] = (float)(sj * ss + cc); r[j][k] = (float)(sj * cs - sc);
    r[k][i] = (float)(-sj);     r[k][j] = (float)(cj * si);      r[k][k] = (float)(cj * ci);

    transpose3x3();
  }

  // Convert the 3x3 rotation component to euler angles (radians), rotation
  // order X, Y, Z. The result is undefined if this matrix is not orthonormal.
  Vector3 toEulerXYZ() const
  {
    Matrix34 matT(*this);
    matT.transpose3x3();

    Vector3 ea;
    const int i = 0, j = 1, k = 2;

    const double cy = sqrt((double)(matT(i, i) * matT(i, i) + matT(j, i) * matT(j, i)));

    if (cy > 16.0 * FLT_EPSILON)
    {
      ea.x = atan2f(matT(k, j), matT(k, k));
      ea.y = atan2f(-matT(k, i), (float)cy);
      ea.z = atan2f(matT(j, i), matT(i, i));
    }
    else
    {
      ea.x = atan2f(-matT(j, k), matT(j, j));
      ea.y = atan2f(-matT(k, i), (float)cy);
      ea.z = 0.0f;
    }

    return ea;
  }

  // Construct the 3x3 rotation component from a quaternion (assumed
  // normalised); translation is untouched.
  void fromQuat(const Quat& quat)
  {
    const float q0t2 = quat.w * 2.0f;
    const float q1t2 = quat.x * 2.0f;

    const float q0sq = quat.w * quat.w;
    const float q1sq = quat.x * quat.x;
    const float q2sq = quat.y * quat.y;
    const float q3sq = quat.z * quat.z;

    const float q0q1 = q0t2 * quat.x;
    const float q0q2 = q0t2 * quat.y;
    const float q0q3 = q0t2 * quat.z;

    const float q1q2 = q1t2 * quat.y;
    const float q1q3 = q1t2 * quat.z;
    const float q2q3 = quat.y * quat.z * 2.0f;

    r[0].set(q0sq + q1sq - q2sq - q3sq, q1q2 + q0q3, -q0q2 + q1q3);
    r[1].set(q1q2 - q0q3, q0sq - q1sq + q2sq - q3sq, q0q1 + q2q3);
    r[2].set(q0q2 + q1q3, -q0q1 + q2q3, q0sq - q1sq - q2sq + q3sq);
  }

  // Convert the 3x3 rotation component to a quaternion.
  Quat toQuat() const
  {
    // The rows are 4-float aligned, so index the rotation part as a flat
    // float array: t[0..2] = row 0, t[4..6] = row 1, t[8..10] = row 2.
    const float* const t = &r[0].x;

    const float tr = 1.0f + t[0] + t[5] + t[10];

    Quat quat;

    // Check the diagonal.
    if (tr > 1.0f)
    {
      const float s = sqrtf(tr) * 2.0f;

      quat.w = s * 0.25f;
      quat.x = (t[6] - t[9]) / s;
      quat.y = (t[8] - t[2]) / s;
      quat.z = (t[1] - t[4]) / s;
    }
    else
    {
      if ((t[0] > t[5]) && (t[0] > t[10]))
      {
        // Column 0.
        const float s = sqrtf(1.0f + t[0] - t[5] - t[10]) * 2.0f;
        quat.x = 0.25f * s;
        quat.y = (t[1] + t[4]) / s;
        quat.z = (t[8] + t[2]) / s;
        quat.w = (t[6] - t[9]) / s;
      }
      else if (t[5] > t[10])
      {
        // Column 1.
        const float s = sqrtf(1.0f + t[5] - t[0] - t[10]) * 2.0f;
        quat.x = (t[1] + t[4]) / s;
        quat.y = 0.25f * s;
        quat.z = (t[6] + t[9]) / s;
        quat.w = (t[8] - t[2]) / s;
      }
      else
      {
        // Column 2.
        const float s = sqrtf(1.0f + t[10] - t[0] - t[5]) * 2.0f;
        quat.x = (t[8] + t[2]) / s;
        quat.y = (t[6] + t[9]) / s;
        quat.z = 0.25f * s;
        quat.w = (t[1] - t[4]) / s;
      }
    }

    return quat;
  }

  // Construct the 3x3 rotation component from a rotation vector (axis *
  // angle), or from a tan-quarter-angle rotation vector when tanQuarterAngle
  // is true. Translation is untouched.
  void fromRotationVector(const Vector3& rot, bool tanQuarterAngle = false)
  {
    fromQuat(Quat(rot, tanQuarterAngle));
  }

  // Convert the 3x3 rotation component to a rotation vector (axis * angle),
  // or to a tan-quarter-angle rotation vector when tanQuarterAngle is true.
  Vector3 toRotationVector(bool tanQuarterAngle = false) const
  {
    return toQuat().toRotationVector(tanQuarterAngle);
  }
};

//----------------------------------------------------------------------------------------------------------------------
// Common matrix factories.
inline Matrix34 Matrix34Identity() { return Matrix34(Matrix34::kIdentity); }
inline Matrix34 Matrix34Zero()     { return Matrix34(Matrix34::kZero); }

//----------------------------------------------------------------------------------------------------------------------
// Vector3 member functions and free functions that need the matrix type;
// declared in Vector3.h, defined here now that Matrix34 is complete.

inline void Vector3::transform(const Matrix34& m)
{
  m.transformVector(*this);
}

inline void Vector3::rotate(const Matrix34& m)
{
  m.rotateVector(*this);
}

inline void Vector3::inverseTransform(const Matrix34& m)
{
  m.inverseTransformVector(*this);
}

inline void Vector3::inverseRotate(const Matrix34& m)
{
  m.inverseRotateVector(*this);
}

inline Vector3 vTransform(const Vector3& v, const Matrix34& m)
{
  Vector3 result;
  m.transformVector(v, result);
  return result;
}

inline Vector3 vInverseTransform(const Vector3& v, const Matrix34& m)
{
  Vector3 result;
  m.inverseTransformVector(v, result);
  return result;
}

inline Vector3 vRotate(const Vector3& v, const Matrix34& m)
{
  Vector3 result;
  m.rotateVector(v, result);
  return result;
}

inline Vector3 vInverseRotate(const Vector3& v, const Matrix34& m)
{
  Vector3 result;
  m.inverseRotateVector(v, result);
  return result;
}

} // namespace eph
