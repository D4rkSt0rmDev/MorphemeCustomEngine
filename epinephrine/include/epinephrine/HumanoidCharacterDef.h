#pragma once

// Humanoid character definition factory: builds the eph::BodyDef (19-part rig
// topology, limb definitions) and eph::CharacterDef for the engine's 19-bone
// humanoid rig (the same topology as rig/RigPhysXDef and the engine's native
// Fred rig): Hips, spine chain, head, 2 arms (clavicle/upper/fore/hand) and
// 2 legs (thigh/shin/foot), organised as 2 arms, 1 head, 2 legs and 1 spine
// limb (the canonical BodyDef limb ordering).
//
// The factory owns all the definition data in a single struct; the caller
// keeps it alive for as long as any Character built from it exists.

#include <malloc.h>

#include "epinephrine/core/BodyDef.h"
#include "epinephrine/core/CharacterDef.h"
#include "epinephrine/core/LimbDef.h"
#include "epinephrine/rig/RigPhysX.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
struct HumanoidCharacterDef
{
  enum
  {
    kNumLimbs = 6,         // 2 arms, 1 head, 2 legs, 1 spine (BodyDef canonical order)
    kMaxPartsPerLimb = 8,
    kMaxJointsPerLimb = 8,
  };

  // Limb indices within the body def.
  enum LimbIndex
  {
    kLeftArm = 0,
    kRightArm = 1,
    kHead = 2,
    kLeftLeg = 3,
    kRightLeg = 4,
    kSpine = 5,
  };

  RigPhysXDef    rigDef;
  BodyDef        bodyDef;
  CharacterDef   characterDef;
  LimbDef        limbDefs[kNumLimbs];
  LimbDef*       limbDefPtrs[kNumLimbs];

  // When built by createHumanoidCharacterDefFromRig (retarget path), the physics rig definition
  // lives outside this struct (owned by the caller) and this points to it; the by-value rigDef
  // above is then unused. bodyDef.m_physicsRigDef always points at the effective one.
  const RigPhysXDef* m_externalRigDef = nullptr;
  const RigPhysXDef* getRigDef() const { return m_externalRigDef ? m_externalRigDef : &rigDef; }

  // Backing arrays referenced by the limb defs.
  int     partIndices[kNumLimbs][kMaxPartsPerLimb];
  int     jointIndices[kNumLimbs][kMaxJointsPerLimb];
  bool    activeGuidePoseJoints[kNumLimbs][kMaxJointsPerLimb];
  float   positionWeights[kNumLimbs][kMaxJointsPerLimb];
  float   orientationWeights[kNumLimbs][kMaxJointsPerLimb];
  Quat    zeroSwivelPoseQuats[kNumLimbs][kMaxJointsPerLimb];
  Quat    negativeSwivelPoseQuats[kNumLimbs][kMaxJointsPerLimb];
  Quat    positiveSwivelPoseQuats[kNumLimbs][kMaxJointsPerLimb];
  Vector3 hamstringBendScaleWeights[kNumLimbs][kMaxJointsPerLimb];
  char    limbNames[kNumLimbs][16];

  // The definition data contains 16-byte aligned math types, which plain new
  // does not guarantee in 32-bit builds.
  static void* operator new(size_t size) { return _aligned_malloc(size, 16); }
  static void operator delete(void* ptr) { _aligned_free(ptr); }
};

//----------------------------------------------------------------------------------------------------------------------
/// Builds the humanoid character definition. The returned object is owned by the caller; free it
/// with destroyHumanoidCharacterDef(). behaviourDefs may be 0 until the behaviour definitions are
/// needed (Character::create requires them only when creating an instance).
HumanoidCharacterDef* createHumanoidCharacterDef(BehaviourDefsBase* behaviourDefs = 0);

void destroyHumanoidCharacterDef(HumanoidCharacterDef* def);

//----------------------------------------------------------------------------------------------------------------------
// Retarget description for createHumanoidCharacterDefFromRig: which physical parts of an
// external rig play each humanoid role (by RigPhysXDef part name), plus the few bind-pose
// world directions that cannot be derived from the physical rig alone. The character facing is
// derived from the clavicle positions, so the rig's bind pose must be a standing pose with
// world-up = +Y (bind part rotations must be identity, the RigPhysXDef/addPart convention -
// same requirement the default rig meets).
struct HumanoidRigRetargetInfo
{
  // Role -> part name in the external RigPhysXDef. Defaults are the UE Mannequin skeleton names
  // (the AnimMan rig - see the engine's AnimManRig.h). Every role is required.
  const char* pelvis = "pelvis";
  const char* spine1 = "spine_01";
  const char* spine2 = "spine_02";
  const char* spine3 = "spine_03";  // chest: spine limb end, head limb root
  const char* neck = "neck_01";
  const char* head = "head";
  const char* clavicleL = "clavicle_l";
  const char* upperArmL = "upperarm_l";
  const char* lowerArmL = "lowerarm_l";
  const char* handL = "hand_l";
  const char* clavicleR = "clavicle_r";
  const char* upperArmR = "upperarm_r";
  const char* lowerArmR = "lowerarm_r";
  const char* handR = "hand_r";
  const char* thighL = "thigh_l";
  const char* calfL = "calf_l";
  const char* footL = "foot_l";
  const char* thighR = "thigh_r";
  const char* calfR = "calf_r";
  const char* footR = "foot_r";

  // Bind-pose world-space direction from the wrist towards the fingers, per hand (the physical
  // rig has no finger parts, so this cannot be derived from it). Used for the hand end-locator
  // rotation (y along the fingers, x out of the back of the hand - same convention as the
  // default rig, whose T-pose values would be +X / -X).
  Vector3 fingersDirL = Vector3(1.0f, 0.0f, 0.0f);
  Vector3 fingersDirR = Vector3(-1.0f, 0.0f, 0.0f);
};

//----------------------------------------------------------------------------------------------------------------------
/// Builds the humanoid character definition for an external (data-driven) physics rig instead
/// of the built-in 19-part one, retargeting the same 6-limb topology (2 arms, 1 head, 2 legs,
/// 1 spine) onto the parts named by info. The limb structure mirrors the default factory:
/// arms = clavicle/upper/lower/hand (4 joints), legs = pelvis/thigh/calf/foot (3 joints),
/// spine = pelvis + 3 spine parts + both clavicles (3 joints, root limb), head = chest/neck/
/// head (2 joints - one more than the default rig's neck-only chain, supported by the generic
/// limb framework). Locator offsets (arm root, chest/head/hand/foot ends) are derived from the
/// rig's own bind pose and part shape placements rather than hand-authored.
///
/// rigDef must outlive the returned object (it is referenced, not copied). Returns 0 and logs
/// the missing role if any required part name is not found in rigDef.
HumanoidCharacterDef* createHumanoidCharacterDefFromRig(
  const RigPhysXDef* rigDef,
  const HumanoidRigRetargetInfo& info,
  BehaviourDefsBase* behaviourDefs = 0);

} // namespace eph
