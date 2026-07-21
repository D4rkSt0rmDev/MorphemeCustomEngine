#include "epinephrine/core/LimbTransforms.h"

#include <cmath>

namespace
{

// Build two vectors orthogonal to `fixed` (and to each other), guided by `guide`.
// perpendicular = fixed x guide; planar = the part of `guide` orthogonal to `fixed`.
inline void calculateOrthonormalVectors(
  eph::Vector3& perpendicular,
  eph::Vector3& planar,
  const eph::Vector3& fixed,
  const eph::Vector3& guide)
{
  perpendicular = eph::vCross(fixed, guide);
  // vector triple product re-write of (fixed ^ guide) ^ fixed without the crosses
  planar = (fixed.magnitudeSquared() * guide) - (fixed.dot(guide) * fixed);
  perpendicular.normalise();
  planar.normalise();
}

inline void assertNormalised(const eph::Vector3& v)
{
  EPH_ASSERT(fabsf(v.magnitudeSquared() - 1.0f) < 0.01f); // primary direction vector needs to be normalised
}

} // anonymous namespace

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void LimbTransform::createFromForwardAlignedByUp(
  const Vector3& frontDirection,
  const Vector3& guidingUpDirection,
  const Vector3& position)
{
  assertNormalised(frontDirection);
  this->frontDirection() = frontDirection;
  calculateOrthonormalVectors(
    rightDirection(), upDirection(), this->frontDirection(), guidingUpDirection);

  translation() = position;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbTransform::createFromRightAlignedByUp(
  const Vector3& rightDirection,
  const Vector3& guidingUpDirection,
  const Vector3& position)
{
  assertNormalised(rightDirection);
  this->rightDirection() = rightDirection;
  calculateOrthonormalVectors(
    frontDirection(), upDirection(), this->rightDirection(), guidingUpDirection);
  frontDirection() *= -1.0f;

  translation() = position;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbTransform::createFromUpAlignedByForward(
  const Vector3& upDirection,
  const Vector3& guidingFrontDirection,
  const Vector3& position)
{
  assertNormalised(upDirection);
  this->upDirection() = upDirection;
  calculateOrthonormalVectors(
    rightDirection(), frontDirection(), this->upDirection(), guidingFrontDirection);
  rightDirection() *= -1.0f;

  translation() = position;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbTransform::createFromUpAlignedByRight(
  const Vector3& upDirection,
  const Vector3& guidingRightDirection,
  const Vector3& position)
{
  assertNormalised(upDirection);
  this->upDirection() = upDirection;
  calculateOrthonormalVectors(
    frontDirection(), rightDirection(), this->upDirection(), guidingRightDirection);

  translation() = position;
}

//----------------------------------------------------------------------------------------------------------------------
void HandFootTransform::createFromNormalAlignedByPoint(
  const Vector3& normalDirection,
  const Vector3& guidingPointDirection,
  const Vector3& position)
{
  assertNormalised(normalDirection);
  this->normalDirection() = normalDirection;
  calculateOrthonormalVectors(
    leftDirection(), pointDirection(), this->normalDirection(), guidingPointDirection);

  translation() = position;
}

//----------------------------------------------------------------------------------------------------------------------
void HandFootTransform::createFromPointingAlignedByNormal(
  const Vector3& pointDirection,
  const Vector3& guidingNormalDirection,
  const Vector3& position)
{
  assertNormalised(pointDirection);
  this->pointDirection() = pointDirection;
  calculateOrthonormalVectors(
    leftDirection(), normalDirection(), this->pointDirection(), guidingNormalDirection);
  leftDirection() *= -1.0f;

  translation() = position;
}

//----------------------------------------------------------------------------------------------------------------------
void HandFootTransform::createFromPointingAlignedByLeft(
  const Vector3& pointDirection,
  const Vector3& guidingThumbDirection,
  const Vector3& position)
{
  assertNormalised(pointDirection);
  this->pointDirection() = pointDirection;
  calculateOrthonormalVectors(
    normalDirection(), leftDirection(), this->pointDirection(), guidingThumbDirection);

  translation() = position;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbTransform::alignFrontDirectionWith(const Vector3& frontDirection)
{
  assertNormalised(frontDirection);
  Quat q;
  q.forRotation(this->frontDirection(), frontDirection);
  this->multiply3x3(Matrix34(q));
}

//----------------------------------------------------------------------------------------------------------------------
void LimbTransform::alignUpDirectionWith(const Vector3& upDirection)
{
  assertNormalised(upDirection);
  Quat q;
  q.forRotation(this->upDirection(), upDirection);
  this->multiply3x3(Matrix34(q));
}

//----------------------------------------------------------------------------------------------------------------------
void LimbTransform::alignRightDirectionWith(const Vector3& rightDirection)
{
  assertNormalised(rightDirection);
  Quat q;
  q.forRotation(this->rightDirection(), rightDirection);
  this->multiply3x3(Matrix34(q));
}

} // namespace eph
