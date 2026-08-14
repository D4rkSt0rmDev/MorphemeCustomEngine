#pragma once

// T3DPhysicsAsset: parses the subset of Unreal Engine's .t3d text export format needed to
// rebuild a ragdoll's physics bodies and joints from a PhysicsAsset (Edit -> Copy in the
// PhysicsAsset editor, or an equivalent .t3d export) - shape sizes and per-element local
// placement (Center/Rotation), per-body mass/damping/CCD overrides and per-joint cone/twist
// limits + anchor positions. Not a general T3D/UE property-text parser: it targets exactly
// PhysicsConstraintTemplate and SkeletalBodySetup objects and the specific properties
// AnimManRig.h needs, by locating "Key=" substrings and their balanced-paren value blocks
// rather than implementing UE's full property grammar.
//
// Coordinate frames: everything here stays in UE's own convention (left-handed, centimetres,
// FRotator Pitch/Yaw=Z... degrees) - the UE->engine conversion (mirror + cm->m) happens in
// AnimManRig.cpp, which validates the mirror choice against the constraint anchors (Pos1/Pos2
// must coincide in world space) before applying it, instead of hardcoding a guess.
//
// Deliberately NOT parsed as geometry: ConvexElems' raw vertex data (feet are approximated by
// the hull's ElemBox AABB - RigPhysXDef has no convex hull shape type; the vertices/indices are
// still read to get the hull's true volume for the mass estimate) and the parent-side constraint
// frame (PriAxis2/SecAxis2 - redundant with the child side at the bind pose, and the joints
// are placed at bone origins by the bind pose, Fred convention).

#include <string>
#include <vector>

namespace CustomEngine
{

struct T3DBodyShape
{
  enum Type { kNone, kCapsule, kBox, kBoundingBoxApprox };
  Type type = kNone;
  float radiusCm = 0.0f;     // capsule
  float halfLengthCm = 0.0f; // capsule cylinder half-length (excludes hemisphere caps, matches PxCapsuleGeometry.halfHeight)
  float halfExtentsCm[3] = { 0.0f, 0.0f, 0.0f }; // box, or convex ElemBox approximation
  // Local placement of the shape element, in the bone's own UE frame (centimetres for Center,
  // FRotator degrees for the rotation). Not set for convex (raw vertex soup - the ElemBox
  // center is stored in centerCm instead).
  float centerCm[3] = { 0.0f, 0.0f, 0.0f };
  float rotPitchDeg = 0.0f;
  float rotYawDeg = 0.0f;
  float rotRollDeg = 0.0f;
  bool hasTransform = false;
  // Convex hulls only (kBoundingBoxApprox): the hull's real volume, from its triangle soup.
  // The collision shape stays the ElemBox AABB (RigPhysXDef has no convex type), but a foot's
  // AABB is roughly twice the hull's volume, so using it for the density-based mass estimate
  // makes the feet twice as heavy as they should be. 0 = not available.
  float hullVolumeCm3 = 0.0f;
};

struct T3DBody
{
  std::string boneName;
  T3DBodyShape shape;
  // Additional shape elements of the same body, when the PhysicsAsset authors more than one
  // (e.g. spine_03's upper-chest capsule, a second SphylElem alongside the main one). Empty
  // for the common single-element body. Only extra SphylElems are captured; bodies whose
  // primary geometry is a box/convex have no extras in this asset.
  std::vector<T3DBodyShape> extraShapes;
  // MassInKgOverride is only meaningful when bOverrideMass is set (UE ignores the value
  // otherwise and computes the mass from shape volume x density) - this asset has bodies with
  // one and not the other, so both are kept and AnimManRig.cpp requires the pair.
  float massKgOverride = -1.0f; // -1 = not explicitly overridden in the file
  bool overrideMass = false;    // bOverrideMass=True in the body's DefaultInstance
  float linearDamping = -1.0f;  // -1 = not specified in the file (UE default is 0.01)
  float angularDamping = -1.0f; // -1 = not specified (UE default is 0.05)
  bool useCCD = false;
};

struct T3DConstraint
{
  std::string childBone;  // ConstraintBone1 (normally == JointName)
  std::string parentBone; // ConstraintBone2 - "root" for the pelvis's placement pseudo-joint,
                           // which AnimManRig.h skips (root isn't a physical body)
  // UE's FConstraintProfileProperties defaults, used when the exporter omits the value (it
  // only writes non-default properties; e.g. "Swing2Motion=ACM_Limited" with no
  // Swing2LimitDegrees means the default 45 degrees).
  float swing1LimitDeg = 45.0f;
  float swing2LimitDeg = 45.0f;
  float twistLimitDeg = 15.0f;
  bool swing1Locked = true;
  bool swing2Locked = true;
  bool twistLocked = true;
  // Joint anchor positions, in the child/parent bone's own UE frame (centimetres). Used by
  // AnimManRig.cpp to validate the UE->engine mirror choice (both anchors must coincide in
  // world space); omitted by the exporter when zero.
  float pos1Cm[3] = { 0.0f, 0.0f, 0.0f };
  float pos2Cm[3] = { 0.0f, 0.0f, 0.0f };
  // Constraint frame on the child side, in the child bone's own UE frame (unit vectors,
  // omitted by the exporter when they match the defaults below = the bone frame itself).
  // UE semantics: twist about PriAxis (X), swing2 about SecAxis (Y), swing1 about Pri x Sec
  // (Z). AnimManRig.cpp uses them to assign each UE limit to the engine D6 axis (identity
  // joint frames: twist=X, swing1=Y, swing2=Z) the constraint axis actually aligns with in
  // world space - without that remap the knee's 60-degree flexion lands on a sideways wobble
  // axis and the anatomical flexion axis stays locked.
  float priAxis1[3] = { 1.0f, 0.0f, 0.0f };
  float secAxis1[3] = { 0.0f, 1.0f, 0.0f };
};

struct T3DPhysicsAsset
{
  std::vector<T3DBody> bodies;
  std::vector<T3DConstraint> constraints;

  const T3DBody* findBody(const std::string& boneName) const;
  const T3DConstraint* findConstraint(const std::string& childBone) const;
};

bool ImportT3DPhysicsAsset(const char* path, T3DPhysicsAsset& outAsset, std::string& outError);

} // namespace CustomEngine
