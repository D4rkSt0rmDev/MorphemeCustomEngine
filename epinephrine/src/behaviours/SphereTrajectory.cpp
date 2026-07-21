// SphereTrajectory implementation (ported from SphereTrajectory.cpp).

#include "epinephrine/behaviours/SphereTrajectory.h"

#include "epinephrine/math/MathUtils.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void SphereTrajectory::set(
  const Vector3& pos, const Vector3& vel, const Vector3& acc, float rad, float extraSearchRad, float maxT)
{
  position = pos;
  velocity = vel;
  acceleration = acc;
  radius = rad;
  maxTime = maxT;
  extraSearchRadius = extraSearchRad;
}

//----------------------------------------------------------------------------------------------------------------------
float SphereTrajectory::getCollidePlaneTime(float startPos, float velocity, float acceleration, float& modifiedRadius)
{
  // This block allows contact within the sphere radius, and adjusts the radius appropriately -
  // specifically to deal with initial intersections of the sphere trajectory.
  float farthestAwayTime = 0.0f;
  if (acceleration > 0.01f)
  {
    farthestAwayTime = maximum(0.0f, -0.5f * velocity / acceleration);
    float pos = startPos - (velocity * farthestAwayTime + acceleration * 0.5f * farthestAwayTime * farthestAwayTime);
    if (pos < modifiedRadius)
    {
      if (pos < 0.0f)
        return -1.0f; // doesn't collide even with a radius of 0
      modifiedRadius = pos;
      if (farthestAwayTime == 0.0f)
        return 0.0f; // collides at the very start
    }
  }
  else if (startPos > 0.0f && startPos < modifiedRadius && velocity > 0.0f) // heading towards the plane and touching it already
  {
    modifiedRadius = startPos;
    return 0.0f; // collides at the very start
  }
  startPos -= (modifiedRadius - 1e-5f);

  float speedSqr = sqr(velocity) + 2.0f * acceleration * startPos;
  if (speedSqr < 0.0f)
    return -1.0f; // no contact

  float impactSpeed = sqrtf(speedSqr);
  float impactTime;

  if (sqr(acceleration) > sqr(impactSpeed + velocity)) // denominators below are always > 0 as a result of this check
    impactTime = (impactSpeed - velocity) / acceleration;
  else if ((impactSpeed + velocity) != 0.0f)
    impactTime = 2.0f * startPos / (impactSpeed + velocity);
  else
    impactTime = 0.0f; // no velocity or acceleration, so return time of 0
  return impactTime;
}

//----------------------------------------------------------------------------------------------------------------------
float SphereTrajectory::getCollidePlaneTime(const Vector3& point, const Vector3& normal) // radius gets adjusted here
{
  float startPos = (point - position).dot(normal);
  float speed = -velocity.dot(normal);
  float acc = -acceleration.dot(normal);
  float newRadius = radius;
  return getCollidePlaneTime(startPos, speed, acc, newRadius);
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 SphereTrajectory::getPoint(float t) const
{
  return position + velocity * t + acceleration * (0.5f * t * t);
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 SphereTrajectory::getVelocity(float t) const
{
  return velocity + acceleration * t;
}

//----------------------------------------------------------------------------------------------------------------------
float SphereTrajectory::getCollidePointTime(const Vector3& point)
{
  Vector3 newPosition = position;
  float t = 0.0f;
  // A fixed number of iterations is easier to work with (known cost, no sudden change in result
  // when the iteration count changes) than looping to a given accuracy.
  for (int i = 0; i < 4; ++i)
  {
    Vector3 normal = vNormalise(point - newPosition);
    t = getCollidePlaneTime(point, normal);
    if (t <= 0.0f) // inside at start or no collision
      return t;
    newPosition = position + velocity * t + acceleration * (0.5f * t * t);
  }
  return t;
}

} // namespace eph
