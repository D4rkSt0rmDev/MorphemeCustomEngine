// Environment hazard-sensing types implementation (see Environment.h for the
// simplification note: sphere-only patches).

#include "epinephrine/behaviours/Environment.h"

#include "epinephrine/math/MathUtils.h"

namespace eph
{
namespace Environment
{

//----------------------------------------------------------------------------------------------------------------------
Vector3 State::getVelocityAtPoint(const Vector3& point) const
{
  return velocity + vCross(angularVelocity, point - position);
}

//----------------------------------------------------------------------------------------------------------------------
// Reduces to a stationary-point collision test against a sphere centred at `corner`, combining
// this patch's radius into the path's radius, in the reference frame of the patch's own motion
// (see the sphere/sphere trajectory-vs-point trick SphereTrajectory::getCollidePointTime already
// implements for a single moving sphere against a fixed point).
bool Patch::sphereTrajectoryCollides(const SphereTrajectory& path, CollideResult& result) const
{
  SphereTrajectory relPath = path;
  relPath.velocity -= state.velocity;
  relPath.acceleration -= state.acceleration;
  relPath.radius = path.radius + radius;

  const Vector3 startDelta = relPath.position - corner;
  const float startDist = startDelta.magnitude();
  const bool startsInside = startDist <= relPath.radius;

  const float t = relPath.getCollidePointTime(corner);
  if (t < 0.0f || t > path.maxTime)
    return false;

  Vector3 posAtT = relPath.position + relPath.velocity * t + relPath.acceleration * (0.5f * t * t);
  Vector3 normal = posAtT - corner;
  const float distAtT = normal.normaliseGetLength();
  if (distAtT < 1e-6f)
    normal = Vector3(0.0f, 1.0f, 0.0f);

  const Vector3 relVelAtT = relPath.velocity + relPath.acceleration * t;

  result.initialOverlap = startsInside;
  result.time = t;
  result.normal = normal;
  result.impactPosition = corner + normal * radius; // point on this patch's own surface
  result.impactVel = relVelAtT;
  result.approachSpeed = -relPath.velocity.dot(normal);
  result.impactSpeed = -relVelAtT.dot(normal);
  result.distance = maximum(startDist - relPath.radius, 0.0f);
  result.clippedToBoundingBox = false;
  result.timeMetric = t;
  return true;
}

//----------------------------------------------------------------------------------------------------------------------
bool Patch::nearestPoint(const Vector3& pointWorld, Vector3& outNearestPoint, bool getSurfacePoint) const
{
  const Vector3 delta = pointWorld - corner;
  const float dist = delta.magnitude();
  const bool outside = dist > radius;
  const float len = (getSurfacePoint || outside) ? radius : dist;
  outNearestPoint = (dist > 1e-6f) ? (corner + delta * (len / dist)) : (corner + Vector3(0.0f, radius, 0.0f));
  return outside;
}

//----------------------------------------------------------------------------------------------------------------------
float Patch::getReliabilityOfPosition(const Vector3& position, const Vector3& pathPosition, bool clipped) const
{
  const float epsilon = 1e-10f;
  const float errorScale = clipped ? 3.0f : 1.0f;
  // No separate "known contact point" is tracked for sphere-only patches (the centre is always
  // known), so the centre stands in for it here.
  const float toKnownSq = (position - corner).magnitudeSquared();
  const float toStartSq = (position - pathPosition).magnitudeSquared();
  return 1.0f + errorScale * (toKnownSq / (toStartSq + epsilon));
}

} // namespace Environment
} // namespace eph
