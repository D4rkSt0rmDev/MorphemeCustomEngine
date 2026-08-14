#pragma once

// AnimManRigDef: builds a physics rig definition (parts + D6 joints, same shape as
// RigPhysXDef/RigPhysX::build) for the AnimMan character, from two independently imported real
// sources instead of hand-authored numbers like Fred's RigPhysXDef:
//  - Skeleton (see FbxImporter.h): bone hierarchy + bind-pose local positions, already verified
//    correct scale/handedness for a real AnimMan.FBX export.
//  - T3DPhysicsAsset (see T3DPhysicsAsset.h): real per-bone shape sizes *and* local placement
//    (Center/Rotation), per-body mass/linear+angular damping/CCD overrides and per-joint
//    cone/twist limits + anchors, from a real Unreal PhysicsAsset .t3d export.
//
// Deliberate scope/simplifications:
//  - Shape placement/orientation come from the .t3d's Center/Rotation, converted from UE's
//    left-handed/cm bone frames with a signed axis permutation that is *not* hardcoded: the
//    constructor evaluates all 24 LH->RH candidates and keeps the one that makes every
//    constraint anchor (Pos1/Pos2) coincide in world space (logged at startup). If the best
//    match is still poor (>5cm average), it falls back to the old bone-to-child capsule
//    heuristic (a capsule's local X aligned bone-to-child, RigPhysXDef's own convention).
//    Both placements are computed in the bone's own (rotated) frame and then rotated into the
//    identity-rotated part frame RigPhysXDef uses, and part bind positions are the world-space
//    bind deltas (rotation-chained) - not the raw per-bone FBX locals, which live in each
//    parent bone's rotated frame.
//  - Convex hull feet (ConvexElems in the .t3d) are approximated as a box from the hull's own
//    AABB (ElemBox), placed at the AABB's converted center (RigPhysXDef has no convex hull
//    shape type).
//  - Angular limits are remapped per joint from the .t3d's constraint frame (twist about
//    PriAxis1, swing2 about SecAxis1, swing1 about Pri x Sec) to the engine's identity-frame
//    D6 axes (twist=X, swing1=Y, swing2=Z): each UE limit is assigned to the engine axis its
//    constraint axis best aligns with in world space at the bind pose. Without this, anatomical
//    flexion axes (e.g. the knee's 60-degree swing1, lateral in world) land on locked or wrong
//    engine axes and the eph IK cannot flex the joint. Limits stay symmetric (the .t3d only
//    gives one symmetric value per axis, so this isn't a reduction in fidelity vs Fred's
//    asymmetric hip/knee twist).
//  - Bodies without an explicit MassInKgOverride get a mass estimated from shape volume at an
//    assumed density of 1000 kg/m^3 (human-tissue-ish, matches UE's default physical material).
//
// Not covered by this pass (see PROGRESO.md): this only builds the *physics* rig. Driving it
// with the eph:: Euphoria behaviour network is done by retargeting the humanoid character def
// onto this rig's parts (eph::createHumanoidCharacterDefFromRig, which resolves the limb
// topology by part name and derives the locator offsets from the bind pose/shapes) - wired up
// in GameLoop via CE_ANIMMAN_EPH=1 / EphCharacterSystem::initialise's rigDefOverride path.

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
  //
  // adaptLimitsForActiveBalance: deliberate deviations from the PhysicsAsset's joint limits, for
  // rigs driven by the eph behaviour network (CE_ANIMMAN_EPH). A PhysicsAsset is authored for
  // animation-driven ragdolls, where the animation moves the bones and the limits only have to
  // stop gross nonsense; an actively balanced character drives itself against those limits every
  // frame, so two of them have to be adapted. Leave false (default) for the passive ragdoll,
  // which stays asset-faithful.
  //  - Ankles: the .t3d locks the foot joints completely, but the balance behaviours need an
  //    ankle (toe-off when stepping, ankle strategy when absorbing pushes) - without one the
  //    foot drags flat along the ground and recovery steps fail. Fully-locked foot constraints
  //    get Fred's ankle limits instead (twist +-0.6 rad, swings 0.3 rad).
  //  - Hips and knees: UE cone/twist limits are symmetric, so the authored 60-degree knee also
  //    permits 60 degrees of backwards hyperextension and the leg can buckle the wrong way under
  //    load. The authored magnitude is kept in the anatomical direction and the other side is
  //    closed (knee: heel-to-pelvis only; hip: far forwards, ~20 degrees back), matching the
  //    default rig's own hand-authored asymmetric leg limits.
  AnimManRigDef(const Skeleton& skeleton, const T3DPhysicsAsset& physicsAsset,
    const float rootWorldOffset[3] = nullptr, bool adaptLimitsForActiveBalance = false);

private:
  // Splits volume that several parts claim at once evenly between them, and scales their masses
  // by that share. A PhysicsAsset's shapes overlap heavily by design (the torso is a stack of fat
  // capsules covering the same flesh several times), so a per-shape volume double-counts it:
  // the torso ends up with too large a share of the body and, once everything is scaled to a
  // plausible total, the parts that *don't* overlap much come out too light (the head was 2.9kg
  // against a real ~4.5kg). Estimated by sampling points inside each part's shape and counting
  // how many parts contain each one; a point inside k parts contributes 1/k. Parts whose mass the
  // asset states explicitly (bOverrideMass) are left alone - that is authored data.
  void correctSharedVolumes(const std::vector<bool>& massIsAuthored);

  // RigPhysXDef::PartDef::name is a raw const char*, not a std::string (Fred's own rig passes
  // string literals, which live forever) - these names come from parsed runtime data instead, so
  // they need storage that outlives this constructor. Kept alive for the whole RigPhysXDef's
  // lifetime since getPartName()/PartDef::name reference it throughout (e.g. getPartActorByName).
  std::vector<std::string> m_boneNames;
};

} // namespace CustomEngine
