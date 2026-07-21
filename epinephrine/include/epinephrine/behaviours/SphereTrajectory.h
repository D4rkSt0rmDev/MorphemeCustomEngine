#pragma once

// SphereTrajectory: a moving/accelerating sphere used to predict impacts
// against the environment (ported from the SphereTrajectory type).

#include "epinephrine/math/Vector3.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
struct SphereTrajectory
{
  Vector3 position{Vector3::InitZero};
  Vector3 velocity{Vector3::InitZero};
  Vector3 acceleration{Vector3::InitZero};
  float radius = 0.0f;
  float extraSearchRadius = 0.0f; ///< uses idle time to search for objects within this radius even if not approaching
  float maxTime = 0.0f;

  void set(const Vector3& pos, const Vector3& vel, const Vector3& acc, float rad, float extraSearchRad, float maxT);

  /// +ve startPos is distance away, +ve velocity is approaching, +ve acceleration is towards the plane.
  /// Returns -1 for no collision, 0 if already colliding at the start.
  static float getCollidePlaneTime(float startPos, float velocity, float acceleration, float& modifiedRadius);
  /// Returns -1 for no collision, 0 if already colliding at the start (radius gets adjusted here).
  float getCollidePlaneTime(const Vector3& point, const Vector3& normal);
  Vector3 getPoint(float t) const;
  Vector3 getVelocity(float t) const;
  /// Returns -1 for no collision, 0 if already colliding at the start.
  float getCollidePointTime(const Vector3& point);
};

} // namespace eph
