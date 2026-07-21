#pragma once

// A very simple circular/elliptical path tool: a plane circle embedded in R^3.
//
// setup inputs:  takes the circle radius and a basis
// queries:       returns points on the circle given either an angle
//
// note: all R^3 coords are wrt whatever circle.m_basis is wrt.

#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Matrix34.h"

namespace eph
{

class Path
{
public:
  // build a circle / ellipse.
  void setup(const Matrix34& basisFrameMatrix, const float radius);
  void setup(const Matrix34& basisFrameMatrix, const float radiusX, const float radiusZ);

  // Query point on the path with a specified angle (angle in radians)
  void point(const float angle, Vector3& pointOnPath) const;

  // Get the tangent of the point on path.
  void tangent(const Vector3& pointOnPath, Vector3& tangentOnPoint) const;

  // Compute the position and the tangent for a point specified by an angle on the circle built with circleTM.
  static void calcCirclePoint(
    Vector3& pointOnPath,
    Vector3& tangentOnPoint,
    const Matrix34& circleTM,
    const float radius,
    const float angle);

  // Compute the position and the tangent for a point specified by an angle on the ellipse built with ellipseTM.
  static void calcEllipsePoint(
    Vector3& pointOnPath,
    Vector3& tangentOnPoint,
    const Matrix34& ellipseTM,
    const float radiusX,
    const float radiusY,
    const float angle);

  // Compute the position for a point specified by an angle on the ellipse built with ellipseTM.
  static void calcEllipsePoint(
    Vector3& pointOnPath,
    const Matrix34& ellipseTM,
    const float radiusX,
    const float radiusY,
    const float angle);

  static float getCircumference(const float radiusX, const float radiusY);
  static float getRadiusOnPoint(const float radiusX, const float radiusY, const float angle);
  static float getAngle(const Matrix34& ellipseTM, const Vector3& currentPoint);

  // Clamp any radians angle between 0 and 2Pi.
  static float clampAngle(const float angle);

  // path basis frame (circle centre, and plane); normal of the ellipse is Z axis
  Matrix34 m_basis;

  // radius
  float    m_radiusX;
  float    m_radiusY;
};

} // namespace eph
