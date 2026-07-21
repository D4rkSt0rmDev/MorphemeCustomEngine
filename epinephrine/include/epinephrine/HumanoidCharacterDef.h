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

} // namespace eph
