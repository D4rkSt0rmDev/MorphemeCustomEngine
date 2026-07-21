#pragma once

// Support polygon: stores 3d points, to allow inside/outside tests in various
// plane directions. For simplicity it requires all the points to be in
// clockwise order around the plane direction, something which isn't a concern
// for under 3 points.

#include <cstdint>

#include "epinephrine/math/Vector3.h"

namespace eph
{

class DebugInterface;

namespace Environment
{

//----------------------------------------------------------------------------------------------------------------------
struct SupportPoly
{
  Vector3 m_corners[32];

  uint32_t m_numCorners;

  bool m_fullySupported;  ///< if true the getDistanceToPoint will return 0

  /// distance to the polygon in the plane defined by normal, -ve means penetration.
  /// closestPointInPolygon also in plane defined by normal and position
  float getDistanceToPoint(const Vector3& position, const Vector3& normal, float radius, Vector3* closestPointInPolygon) const;
  void debugDraw(
    const Vector3& position, const Vector3& normal, float radius,
    const Vector3& closestPointInPolygon, const Vector3& colour, DebugInterface* pDebugDrawInst) const;
  /// Returns the extent (width) in the direction (must be normalised).
  /// May not return the minimum in the case of parallel sides
  float getExtentsInDirection(const Vector3& direction) const;
  /// Returns the convex hull of points, based on up vector which is perpendicular to the plane. The points are not
  /// projected onto the plane - i.e. the points out are a subset of the points in. Convex hull is clockwise wound
  /// when viewed along the up direction.
  void buildConvexHull(const Vector3* points, int32_t numPoints, const Vector3& up, bool fullySupported = 0);
  Vector3 getCentre() const;
};

} // namespace Environment
} // namespace eph
