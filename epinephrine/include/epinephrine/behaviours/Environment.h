#pragma once

// Environment hazard-sensing types (ported, in simplified form, from the
// Environment::State/Patch/PatchSet/CollideResult/Hazard/ProtectParameters
// types). Used by ImpactPredictor to detect and predict impacts against a
// "protect sphere" (e.g. around the chest).
//
// Deviation note: the reference Patch supports corner/edge/plane/capsule/
// sphere/contact-plane geometry (general convex-shape sweep prediction,
// ~1200 LOC including Environment_State.cpp). This engine's level editor
// only creates box/sphere/capsule props, and the purpose here is impact
// *prediction* (is something about to hit me), not precise contact geometry
// (that's what CollisionProbes/ContactFeedback already handle for the
// ground and touch events). So this port only implements the kSphere patch
// type - every potential hazard is approximated by its bounding sphere. The
// shared iterative sphereTrajectoryCollides algorithm is faithful to the
// reference; only the patch-type-specific "nearest point" geometry is
// simplified. Angular-velocity path bending (for fast-spinning hazards) is
// not ported - spinning objects are still detected and hit, just with a
// slightly less accurate predicted point of impact.

#include "epinephrine/behaviours/SphereTrajectory.h"
#include "epinephrine/math/Vector3.h"

namespace eph
{

namespace Environment
{

//----------------------------------------------------------------------------------------------------------------------
// Bounds and dynamic state of a hazard object (ported from Environment::State, simplified: no AABB,
// since with sphere-only patches the sphere itself is the bound).
struct State
{
  Vector3 position{Vector3::InitZero};
  Vector3 velocity{Vector3::InitZero};
  Vector3 angularVelocity{Vector3::InitZero};
  Vector3 acceleration{Vector3::InitZero};
  int64_t shapeID = -1; ///< opaque identifier of the source shape (e.g. cast from a pointer)
  float mass = 0.0f;    ///< effective mass of this hazard, optionally scaled by "dangerousness"
  bool isStatic = false;

  Vector3 getVelocityAtPoint(const Vector3& point) const;
};

//----------------------------------------------------------------------------------------------------------------------
struct CollideResult
{
  Vector3 impactVel{Vector3::InitZero};      ///< full relative impact velocity
  Vector3 impactPosition{Vector3::InitZero}; ///< contact point where objects touch
  Vector3 normal{Vector3::InitZero};         ///< normal on the patch where it collided
  float approachSpeed = 0.0f;   ///< how fast the objects are moving towards each other at the start
  float impactSpeed = 0.0f;     ///< how fast they move towards each other at impact
  float time = 0.0f;            ///< time to impact
  float distance = 0.0f;        ///< distance from start to impact
  float timeMetric = 0.0f;      ///< time to impact scaled by confidence in the patch's accuracy
  bool clippedToBoundingBox = false;
  bool initialOverlap = false;  ///< true if objects are intersecting at time 0
};

//----------------------------------------------------------------------------------------------------------------------
// A single potential hazard, approximated as a sphere (see file header for why).
struct Patch
{
  State state;
  Vector3 corner{Vector3::InitZero}; ///< sphere centre (in the reference this doubles as corner/edge/plane origin)
  float radius = 0.0f;
  bool isPredicted = false;

  Patch() = default;

  /// Sweeps a sphere along the trajectory and checks for the first collision with this patch.
  bool sphereTrajectoryCollides(const SphereTrajectory& path, CollideResult& result) const;
  /// Nearest point to pointWorld; returns false if pointWorld is already inside the patch. With
  /// getSurfacePoint true (the common case, e.g. for aiming a limb at the patch) the result is
  /// always on the patch surface; with it false, points already inside are returned unprojected.
  bool nearestPoint(const Vector3& pointWorld, Vector3& outNearestPoint, bool getSurfacePoint = true) const;
  /// A metric of how reliable a resulting position is (patches further from the known contact
  /// point, or clipped to the bounding box, are considered less reliable).
  float getReliabilityOfPosition(const Vector3& position, const Vector3& pathPosition, bool clipped) const;
};

//----------------------------------------------------------------------------------------------------------------------
enum Constants
{
  kMaxNumPatches = 3
};

struct PatchSet
{
  Patch patches[kMaxNumPatches];
  int32_t numPatches = 0;
};

} // namespace Environment

//----------------------------------------------------------------------------------------------------------------------
// A hazard packaged for the brace modules: a contact position/velocity/normal plus the source
// patch (so each limb can find its own nearest point on it). Ported from the BraceHazard type.
struct BraceHazard
{
  Vector3 position{Vector3::InitZero};
  Vector3 velocity{Vector3::InitZero};
  Vector3 normal{Vector3::InitZero};
  Environment::Patch patch;
};

//----------------------------------------------------------------------------------------------------------------------
// The single most dangerous hazard found by ImpactPredictor, passed up to Brace/FreeFall.
struct Hazard
{
  Vector3 impactPosition{Vector3::InitZero};
  Vector3 contactNormal{Vector3::InitZero};
  Environment::Patch object;
  SphereTrajectory protectPath;
  float protectMass = 0.0f;
  float impactTime = 0.0f;
  float impactSpeed = 0.0f;
  float objectDistance = 0.0f;
  bool isDodgeable = false;
};

//----------------------------------------------------------------------------------------------------------------------
// ImpactPredictor behaviour-level parameters (ported from the ProtectParameters type).
struct ProtectParameters
{
  Vector3 offset{Vector3::InitZero};       ///< offset of the protect sphere from the tracked body part
  float headLookAmount = 0.0f;             ///< 0 disables the "look at the hazard" behaviour
  float sensitivityToCloseMovements = 0.0f;
  float supportIgnoreRadius = 0.0f;        ///< hazards within this radius of the support point are treated as "floor"
  float objectTrackingRadius = 0.0f;       ///< radius within which nearby-but-not-approaching objects are still tracked
  float hazardLookTime = 0.0f;             ///< how long to keep looking at a hazard after it's no longer seen
};

} // namespace eph
