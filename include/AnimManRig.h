#pragma once

// AnimManRigDef: builds a physics rig definition (parts + D6 joints, same shape as
// RigPhysXDef/RigPhysX::build) for the AnimMan character, from two independently imported real
// sources instead of hand-authored numbers like Fred's RigPhysXDef:
//  - Skeleton (see FbxImporter.h): bone hierarchy + bind-pose local positions, already verified
//    correct scale/handedness for a real AnimMan.FBX export.
//  - T3DPhysicsAsset (see T3DPhysicsAsset.h): real per-bone shape sizes, per-body mass
//    overrides and per-joint cone/twist limits, from a real Unreal PhysicsAsset .t3d export.
//
// Deliberate scope/simplifications (see T3DPhysicsAsset.h for why position/orientation isn't
// read from the .t3d at all):
//  - Shape orientation and placement are derived purely from the Skeleton's bind pose: a
//    capsule's local X axis is aligned bone-to-child (exactly RigPhysXDef's own convention,
//    e.g. Fred's legCapsuleRot), not from the .t3d's Rotation/Center fields. Bones with zero or
//    more than one physical child (a fork, e.g. pelvis has 3) fall back to an unaligned capsule
//    along local X - a cosmetic-only simplification, it doesn't affect joint connectivity.
//  - Convex hull feet (ConvexElems in the .t3d) are approximated as a box from the hull's own
//    AABB (RigPhysXDef has no convex hull shape type).
//  - Twist limits are symmetric (T3D's TwistLimitDegrees already only ever gives one symmetric
//    value, so this isn't actually a reduction in fidelity vs Fred's asymmetric hip/knee twist).
//  - Bodies without an explicit MassInKgOverride get a mass estimated from shape volume at an
//    assumed density of 1000 kg/m^3 (human-tissue-ish, matches UE's default physical material).
//
// Not covered by this pass (see PROGRESO.md): this only builds a *passive* physics rig,
// verified by dropping it under gravity - it is not wired into the eph:: Euphoria behaviour
// network, which is hardcoded to Fred's specific 19-part topology throughout (Leg.cpp,
// Spine.cpp, GetUpController.cpp, etc.) and would need real retargeting work of its own.

#include "epinephrine/rig/RigPhysX.h"

#include <string>
#include <vector>

namespace CustomEngine
{

struct Skeleton;
struct T3DPhysicsAsset;

class AnimManRigDef : public eph::RigPhysXDef
{
public:
  // Builds the part/joint table from skeleton + physicsAsset. If a physical body (from
  // physicsAsset.bodies) has no matching Skeleton joint, or a constraint references a bone with
  // no body, that bone is skipped (logged by the caller via getNumParts() vs.
  // physicsAsset.bodies.size() - see the CE_ANIMMAN_TEST hook in GameLoop.cpp).
  //
  // rootWorldOffset is added directly to the root part's (pelvis) bind-pose position, which
  // RigPhysX::build() uses as-is for the root's world spawn transform (see RigPhysX.cpp) - lets
  // the caller place/drop the rig without needing a separate post-spawn move step.
  AnimManRigDef(const Skeleton& skeleton, const T3DPhysicsAsset& physicsAsset,
    const float rootWorldOffset[3] = nullptr);

private:
  // RigPhysXDef::PartDef::name is a raw const char*, not a std::string (Fred's own rig passes
  // string literals, which live forever) - these names come from parsed runtime data instead, so
  // they need storage that outlives this constructor. Kept alive for the whole RigPhysXDef's
  // lifetime since getPartName()/PartDef::name reference it throughout (e.g. getPartActorByName).
  std::vector<std::string> m_boneNames;
};

} // namespace CustomEngine
