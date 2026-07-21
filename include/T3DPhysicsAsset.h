#pragma once

// T3DPhysicsAsset: parses the subset of Unreal Engine's .t3d text export format needed to
// rebuild a ragdoll's physics bodies and joints from a PhysicsAsset (Edit -> Copy in the
// PhysicsAsset editor, or an equivalent .t3d export) - shape sizes, per-body mass overrides
// and per-joint cone/twist limits. Not a general T3D/UE property-text parser: it targets
// exactly PhysicsConstraintTemplate and SkeletalBodySetup objects and the specific properties
// AnimManRig.h needs, by locating "Key=" substrings and their balanced-paren value blocks
// rather than implementing UE's full property grammar.
//
// Deliberately NOT parsed: shape/joint local orientation and position (SphylElems' Center/
// Rotation, ConvexElems' vertex data, PhysicsConstraintTemplate's Pos1/2, PriAxis1/2,
// SecAxis1/2). Unreal's coordinates here are left-handed, Z-up, centimetres, in UE's own
// FRotator (Pitch/Yaw/Roll) convention - converting that faithfully into this engine's
// right-handed/Y-up/metres convention (already used by FbxImporter.h for the same character's
// skeleton) needs care this pass doesn't spend: AnimManRig.h instead derives shape placement/
// orientation directly from the already-converted, already-verified FBX skeleton's bind pose
// (capsules aligned bone-to-child, exactly the RigPhysXDef convention Fred's own rig uses -
// see RigPhysX.cpp), and only takes scalar, coordinate-frame-independent data from here: shape
// dimensions, per-body mass, and joint limit degrees/motion (locked/limited).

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
};

struct T3DBody
{
  std::string boneName;
  T3DBodyShape shape;
  float massKgOverride = -1.0f; // -1 = not explicitly overridden in the file
};

struct T3DConstraint
{
  std::string childBone;  // ConstraintBone1 (normally == JointName)
  std::string parentBone; // ConstraintBone2 - "root" for the pelvis's placement pseudo-joint,
                           // which AnimManRig.h skips (root isn't a physical body)
  float swing1LimitDeg = 0.0f;
  float swing2LimitDeg = 0.0f;
  float twistLimitDeg = 0.0f;
  bool swing1Locked = true;
  bool swing2Locked = true;
  bool twistLocked = true;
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
