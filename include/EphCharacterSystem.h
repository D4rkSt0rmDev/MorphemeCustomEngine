#pragma once

// EphCharacterSystem: engine-side wrapper that owns the epinephrine character
// stack (humanoid def, PhysX rig, behaviour network and character) and drives
// it in the canonical fixed-step order:
//
//   character->prePhysicsStep(dt)  -> behaviour network update + limb/joint drive writes
//   scene->simulate(dt)            -> PhysX step (done by PhysXSystem)
//   character->postPhysicsStep(dt) -> post-physics feedback pass
//
// It also exposes the small surface the GameLoop needs: live balance params,
// balance state, part actors for impulses and the pelvis height used by the
// headless balance test.

#include <cstdint>

namespace physx
{
class PxPhysics;
class PxScene;
class PxRigidDynamic;
}

namespace eph
{
class Character;
class MyNetwork;
class RigPhysX;
class RigPhysXDef;
struct HumanoidCharacterDef;
struct HumanoidRigRetargetInfo;
struct BalanceBehaviourInterfaceParamsPlaceholder;
}

#include "epinephrine/behaviours/BalanceBehaviourInterface.h"
#include "epinephrine/behaviours/FreeFallManagement.h"
#include "epinephrine/behaviours/LookBehaviourInterface.h"
#include "epinephrine/behaviours/WritheBehaviourInterface.h"

namespace CustomEngine
{

class EphCharacterSystem
{
public:
  EphCharacterSystem() = default;
  ~EphCharacterSystem() = default;

  // Builds the rig, the behaviour network and the character, and registers the rig for
  // contact feedback. The physics SDK objects and scene are borrowed.
  //
  // With rigDefOverride = nullptr (default) the character is the built-in 19-part humanoid
  // (Fred). With a rigDefOverride (+ retargetInfo describing which of its parts play each
  // humanoid role) the behaviour network is retargeted onto that external rig instead (see
  // eph::createHumanoidCharacterDefFromRig) - e.g. the AnimMan rig built from an FBX skeleton +
  // a .t3d PhysicsAsset. The override def must outlive this object (it is referenced, not
  // copied). Spawn-overlapping part pairs also get their collisions disabled in that case (a
  // data-driven rig has no authored per-pair collision disables, unlike the hand-authored one).
  bool initialise(physx::PxPhysics* physics, physx::PxScene* scene,
    const eph::RigPhysXDef* rigDefOverride = nullptr,
    const eph::HumanoidRigRetargetInfo* retargetInfo = nullptr);

  // Tears the character stack down (deregisters contact feedback first).
  void shutdown();

  // Disables collisions between part pairs of the rig that overlap at the spawn pose (via the
  // PhysXSystem filter shader: word0 = part index, word2 = disable bitmask, word3 = group id).
  // Shared by the retargeted-character path above and GameLoop's passive AnimMan ragdoll test.
  static void disableSpawnOverlaps(eph::RigPhysX& rig, uint32_t filterGroup, const char* logTag);

  // Canonical fixed-step phases (PhysX simulate happens between them, in PhysXSystem).
  void prePhysicsStep(float timeDelta);
  void postPhysicsStep(float timeDelta);

  // Live access to the balance behaviour parameters (for the tuning UI).
  eph::BalanceBehaviourInterface::Params& balanceParams();
  // Live access to the look behaviour parameters (for the tuning UI).
  eph::LookBehaviourInterface::Params& lookParams();
  // Live access to the writhe behaviour parameters (for the tuning UI).
  eph::WritheBehaviourInterface::Params& writheParams();
  // Live access to the free-fall behaviour parameters (for the tuning UI).
  eph::FreeFallManagement::Params& freeFallParams();
  // True while the free-fall network reports the character as airborne with no ground nearby.
  bool isInFreefall() const;

  // True while the balance network reports the character as balancing (not fallen).
  bool isBalanced() const;
  // Current balance amount in [0, 1] (0 = fallen).
  float balanceAmount() const;
  // Emitted balance messages since the last call (clears them): bitmask of
  // eph::BalanceBehaviourInterface::Message.
  uint32_t consumeBalanceMessages();

  // Rig part actor access (for impulses / debug): parts in rig def order.
  physx::PxRigidDynamic* getPartActor(uint32_t partIndex) const;
  physx::PxRigidDynamic* getPartActorByName(const char* partName) const;
  // Height of the root part (pelvis) in world space - used by the balance test verdict.
  float getPelvisHeight() const;

  // Role-based part names (rig-agnostic: Fred's "Hips"/"Spine2" or the retargeted rig's
  // "pelvis"/"spine_03", resolved through the character def's spine limb).
  const char* pelvisPartName() const;
  const char* chestPartName() const;

  eph::Character* getCharacter() const { return m_character; }
  eph::MyNetwork* getNetwork() const { return m_network; }
  eph::RigPhysX* getRig() const { return m_rig; }
  const eph::HumanoidCharacterDef* getDef() const { return m_def; }

private:
  // Builds the potential-hazard patch set for ImpactPredictor from nearby dynamic PhysX actors
  // (a scene query, so it lives on the engine side of the eph:: boundary - see HazardManagement.h).
  void updateEnvironmentHazards();

  eph::HumanoidCharacterDef* m_def = nullptr;
  eph::RigPhysX*             m_rig = nullptr;
  eph::MyNetwork*            m_network = nullptr;
  eph::Character*            m_character = nullptr;
  physx::PxScene*            m_scene = nullptr; // borrowed
  void*                      m_emptyBehaviourDefs = nullptr; // BehaviourDefsBase with zero defs
};

} // namespace CustomEngine
