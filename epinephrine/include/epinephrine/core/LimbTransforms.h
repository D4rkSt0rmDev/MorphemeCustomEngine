#pragma once

// Transform types with well-defined axis meanings:
//  - HandFootTransform: for hands and feet
//  - LimbTransform:     for limb roots, bases and all limb ends apart from hands/feet

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Matrix34.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
class HandFootTransform : public Matrix34
{
public:
  HandFootTransform() { *this = (const HandFootTransform&)Matrix34Identity(); }
  HandFootTransform(const Matrix34& mat) { *this = (const HandFootTransform&)mat; }
  Matrix34& matrix() { return (Matrix34&)*this; }
  const Matrix34& matrix() const { return (const Matrix34&)*this; }
  const Vector3& normalDirection() const { return r[0]; } // out back of hands and feet, match this to surface normal
  const Vector3& pointDirection() const { return r[1]; }  // toe and finger direction
  const Vector3& leftDirection() const { return r[2]; }   // points left if palms facing forwards on a desk, or for flat feet
  Vector3& normalDirection() { return r[0]; }
  Vector3& pointDirection() { return r[1]; }
  Vector3& leftDirection() { return r[2]; }

  EPH_INLINE Vector3& xAxis() { EPH_ASSERT_FAIL(); return r[0]; } // please use the direction accessors
  EPH_INLINE Vector3& yAxis() { EPH_ASSERT_FAIL(); return r[1]; }
  EPH_INLINE Vector3& zAxis() { EPH_ASSERT_FAIL(); return r[2]; }
  EPH_INLINE const Vector3 xAxis() const { EPH_ASSERT_FAIL(); return r[0]; }
  EPH_INLINE const Vector3 yAxis() const { EPH_ASSERT_FAIL(); return r[1]; }
  EPH_INLINE const Vector3 zAxis() const { EPH_ASSERT_FAIL(); return r[2]; }

  // here, matrices are constructed with the 2nd argument roughly guiding the direction
  void createFromPointingAlignedByNormal(const Vector3& pointDirection, const Vector3& roughPalmOutDirection, const Vector3& position = Vector3(0, 0, 0));
  void createFromNormalAlignedByPoint(const Vector3& normalDirection, const Vector3& guidingNormalDirection, const Vector3& position = Vector3(0, 0, 0));
  void createFromPointingAlignedByLeft(const Vector3& pointDirection, const Vector3& guidingThumbDirection, const Vector3& position = Vector3(0, 0, 0));
};

//----------------------------------------------------------------------------------------------------------------------
class LimbTransform : public Matrix34
{
public:
  LimbTransform() { *this = (const HandFootTransform&)Matrix34Identity(); }
  LimbTransform(const Matrix34& mat) { *this = (const LimbTransform&)mat; }
  Matrix34& matrix() { return (Matrix34&)*this; }
  const Matrix34& matrix() const { return (const Matrix34&)*this; }
  const Vector3& frontDirection() const { return r[0]; } // in the general forwards direction of the character
  const Vector3& upDirection() const { return r[1]; }    // in the general upwards direction of the character
  const Vector3& rightDirection() const { return r[2]; } // in the general rightward direction of the character
  Vector3& frontDirection() { return r[0]; }
  Vector3& upDirection() { return r[1]; }
  Vector3& rightDirection() { return r[2]; }

  EPH_INLINE Vector3& xAxis() { EPH_ASSERT_FAIL(); return r[0]; } // please use the direction accessors
  EPH_INLINE Vector3& yAxis() { EPH_ASSERT_FAIL(); return r[1]; }
  EPH_INLINE Vector3& zAxis() { EPH_ASSERT_FAIL(); return r[2]; }
  EPH_INLINE const Vector3 xAxis() const { EPH_ASSERT_FAIL(); return r[0]; }
  EPH_INLINE const Vector3 yAxis() const { EPH_ASSERT_FAIL(); return r[1]; }
  EPH_INLINE const Vector3 zAxis() const { EPH_ASSERT_FAIL(); return r[2]; }

  // here, matrices are constructed with the 2nd argument roughly guiding the direction
  void createFromForwardAlignedByUp(const Vector3& frontDirection, const Vector3& guidingUpDirection, const Vector3& position = Vector3(0, 0, 0));
  void createFromRightAlignedByUp(const Vector3& rightDirection, const Vector3& guidingUpDirection, const Vector3& position = Vector3(0, 0, 0));
  void createFromUpAlignedByForward(const Vector3& upDirection, const Vector3& guidingFrontDirection, const Vector3& position = Vector3(0, 0, 0));
  void createFromUpAlignedByRight(const Vector3& upDirection, const Vector3& guidingRightDirection, const Vector3& position = Vector3(0, 0, 0));

  // here, matrices are rotated to align the axis with the argument
  void alignFrontDirectionWith(const Vector3& frontDirection);
  void alignUpDirectionWith(const Vector3& upDirection);
  void alignRightDirectionWith(const Vector3& rightDirection);
};

} // namespace eph
