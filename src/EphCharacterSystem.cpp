// EphCharacterSystem: engine-side wrapper that owns and drives the epinephrine
// character stack.

#include "EphCharacterSystem.h"

#include <cstdlib>
#include <iostream>
#include <vector>

#include "PxPhysicsAPI.h"

#include "epinephrine/HumanoidCharacterDef.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/Body.h"
#include "epinephrine/core/Character.h"
#include "epinephrine/core/Limb.h"
#include "epinephrine/core/ContactFeedback.h"
#include "epinephrine/core/NetworkInterface.h"
#include "epinephrine/rig/RigPhysX.h"

namespace CustomEngine
{

namespace
{

// The character framework requires a behaviour-def table even when the network drives
// itself (the Balance behaviour lives inside MyNetwork); an empty table is enough.
class EmptyBehaviourDefs : public eph::BehaviourDefsBase
{
public:
  unsigned int getNumBehaviourDefs() const override { return 0; }
  eph::BehaviourDef* getBehaviourDef(unsigned int) const override { return 0; }
};

} // anonymous namespace

//----------------------------------------------------------------------------------------------------------------------
bool EphCharacterSystem::initialise(physx::PxPhysics* physics, physx::PxScene* scene,
  const eph::RigPhysXDef* rigDefOverride, const eph::HumanoidRigRetargetInfo* retargetInfo)
{
  if (!physics || !scene)
  {
    std::cerr << "[EphCharacterSystem] FATAL: physics or scene is null!\n";
    return false;
  }

  m_scene = scene;

  m_emptyBehaviourDefs = new EmptyBehaviourDefs();
  if (rigDefOverride)
  {
    if (!retargetInfo)
    {
      std::cerr << "[EphCharacterSystem] FATAL: rigDefOverride requires retargetInfo!\n";
      return false;
    }
    m_def = eph::createHumanoidCharacterDefFromRig(
      rigDefOverride, *retargetInfo, (eph::BehaviourDefsBase*)m_emptyBehaviourDefs);
    if (!m_def)
    {
      std::cerr << "[EphCharacterSystem] FATAL: createHumanoidCharacterDefFromRig failed!\n";
      return false;
    }
  }
  else
  {
    m_def = eph::createHumanoidCharacterDef((eph::BehaviourDefsBase*)m_emptyBehaviourDefs);
  }

  // Build the physics rig (parts + D6 joints from the def table).
  m_rig = new eph::RigPhysX();
  if (!m_rig->build(physics, scene, *m_def->getRigDef()))
  {
    std::cerr << "[EphCharacterSystem] FATAL: RigPhysX::build failed!\n";
    return false;
  }

  // Route solver contacts into the rig parts' user data (needed by the limb shared state).
  eph::ContactFeedback::registerRig(m_rig);

  // A data-driven rig (e.g. AnimMan from a .t3d PhysicsAsset) has no authored per-pair
  // collision disables, so parts that overlap at the bind pose would keep pushing each other
  // (depenetration) and the character would never settle - disable those pairs (same handling
  // as GameLoop's passive AnimMan ragdoll, but with a distinct filter group so the two rigs can
  // coexist in one scene without cross-rig mask suppression).
  if (rigDefOverride)
  {
    disableSpawnOverlaps(*m_rig, 0x414E4D45 /* 'ANME' */, "EphCharacterSystem");
  }

  if (::getenv("CE_DEBUG_EPH"))
  {
    float authoredTotal = 0.0f, actorTotal = 0.0f;
    for (uint32_t i = 0; i < m_rig->getNumParts(); ++i)
    {
      const float authored = m_rig->getPart(i)->getMass();
      const float actorMass = m_rig->getPartPhysX(i)->getActor()->getMass();
      authoredTotal += authored;
      actorTotal += actorMass;
      std::printf("[MassDbg] part=%-12s authored=%.2f actor=%.2f\n",
        m_rig->getRigDef()->getPartName(i), (double)authored, (double)actorMass);
    }
    std::printf("[MassDbg] TOTAL authored=%.1f actor=%.1f\n", (double)authoredTotal, (double)actorTotal);
  }

  // Isolation experiment: CE_NO_JLIMITS=1 disables the hard joint limits (used to bisect
  // limit-vs-drive fights).
  if (::getenv("CE_NO_JLIMITS"))
  {
    for (uint32_t i = 0; i < m_rig->getNumJoints(); ++i)
    {
      static_cast<eph::RigJointPhysX*>(m_rig->getJoint(i))->enableLimit(false);
    }
  }

  // Behaviour network + character.
  m_network = new eph::MyNetwork(0);
  m_character = m_def->characterDef.createInstance(
    m_rig,
    scene,
    m_network,
    0,     // collisionIgnoreGroups
    false, // addPartsToScene (interaction user data, not needed)
    0);    // debug interface

  // Populate the balance/ready poses from the character's default pose (end-locator transforms
  // relative to the root locator, per limb, in network limb indexing). Without these the balance
  // network balances towards a degenerate all-identity pose.
  {
    eph::BalanceBehaviourInterface::Params& params = m_network->balanceBehaviourInterface.params;
    for (int i = 0; i < eph::HumanoidCharacterDef::kNumLimbs; ++i)
    {
      params.balancePose.m_poseEndRelativeToRoots[i] =
        m_def->bodyDef.m_limbDefs[i]->m_defaultPoseEndRelativeToRoot;
      params.readyPose.m_poseEndRelativeToRoots[i] =
        m_def->bodyDef.m_limbDefs[i]->m_defaultPoseEndRelativeToRoot;
    }

    // Engine configuration: the balance assistance (pelvis forces/torques) is enabled at gentle,
    // clamped levels (the native stack used a similar assist to hold its pushes). The behaviour
    // XML defaults leave all assistance amounts at zero; higher values made the assistant's
    // position/velocity springs oscillate against the muscles on this rig.
    params.orientationAssistanceAmount = 1.0f;
    params.positionAssistanceAmount = 0.5f;
    params.velocityAssistanceAmount = 0.2f;
    params.maxAngularAccelerationAssistance = 20.0f;
    params.maxLinearAccelerationAssistance = 5.0f;
    params.useCounterForceOnFeet = false;
    // The effective-gravity deceleration term is far too hot for this network (it yanks the
    // desired pelvis by half a metre at walking sway speeds), so it stays at the authored 0.
    // It was briefly raised to 0.7 for the retargeted AnimMan rig, to brake a COM that would
    // otherwise never stop after a push; that turned out to be compensation for three rig bugs
    // (arms 2.4x too light, feet 2.4x too heavy and 5.6cm too short, knees free to hyperextend -
    // see AnimManRig.h / T3DPhysicsAsset.cpp). With those fixed the term is not just unnecessary
    // but harmful: the CE_PUSH sweep passes 0/1.0/2.0/2.5/3.0 at 0.0 and degrades monotonically
    // as it is raised (0.7 loses 2.5, 0.9 loses 2.0).
    params.decelerationAmount = 0.0f;
    eph::g_supportForceMultipler = 1.0f;

    // Tuning experiment (CE_PUSH=3.0 recovery chain), for isolation only: CE_STEP_ABORT_VEL=<m/s>
    // overrides the authored 1.0 m/s downward-root-speed step-abort threshold (Step.h's "leg has
    // collapsed" guard). Tried raising this default to reduce premature step aborts observed mid-
    // swing under a hard push; empirically it made the first push recovery *worse* (collapses by
    // t=~8s instead of holding), so the guard is left at its authored default unless overridden.
    if (const char* stepAbortVelEnv = std::getenv("CE_STEP_ABORT_VEL"))
    {
      params.steppingRootDownSpeedToAbort = static_cast<float>(std::atof(stepAbortVelEnv));
    }

    // AnimMan (rigDefOverride) tuning hooks, for finding per-rig step/balance values before
    // baking them (see AnimManRig.h's driveSpringRadius note). All default to the authored
    // Balance.behaviour values above when unset.
    if (rigDefOverride)
    {
      if (const char* e = std::getenv("CE_AM_STEP_PRED_B"))
        params.stepPredictionTimeBackward = static_cast<float>(std::atof(e));
      if (const char* e = std::getenv("CE_AM_STEP_STR"))
        params.strengthScale = static_cast<float>(std::atof(e));
      if (const char* e = std::getenv("CE_AM_STEP_UP"))
        params.stepUpDistance = static_cast<float>(std::atof(e));
      if (const char* e = std::getenv("CE_AM_POS_ASSIST"))
        params.positionAssistanceAmount = static_cast<float>(std::atof(e));
      if (const char* e = std::getenv("CE_AM_VEL_ASSIST"))
        params.velocityAssistanceAmount = static_cast<float>(std::atof(e));
      if (const char* e = std::getenv("CE_AM_FOOT_BAL"))
        params.footBalanceAmount = static_cast<float>(std::atof(e));
      if (const char* e = std::getenv("CE_AM_DECEL"))
        params.decelerationAmount = static_cast<float>(std::atof(e));
      // footLength inflates the support polygon (BodyBalance adds half of it forwards and a
      // quarter sideways) and is the fade distance for balanceAmount, so it directly sets how
      // far the COM may stray before the network decides it has to step.
      if (const char* e = std::getenv("CE_AM_FOOT_LEN"))
        params.footLength = static_cast<float>(std::atof(e));
    }
  }

  // Look behaviour: default target a few metres in front of the character at roughly head height,
  // so the pipeline has something sensible to look at out of the box (Look.behaviour ships no
  // default look position - it is normally driven by the game via a control-parameter pin).
  {
    eph::LookBehaviourInterface::Params& lookParams = m_network->lookBehaviourInterface.params;
    lookParams.lookPosition = eph::Vector3(0.0f, 1.5f, 3.0f);
  }

  // Writhe behaviour: the reference gates writhe per limb on an animated "DefaultPose" input's
  // per-limb weight; this engine has no animation layer, so it is populated once from the
  // character's bind pose (full weight), same pattern as balancePose/readyPose above. The per-limb
  // importance is left at 0 so writhe stays inert (and doesn't fight Balance for control) unless
  // explicitly enabled via the tuning UI / writheParams().
  {
    eph::WritheBehaviourInterface::Params& writheParams = m_network->writheBehaviourInterface.params;
    writheParams.defaultPose.m_poseWeight = 1.0f;
    for (int i = 0; i < eph::HumanoidCharacterDef::kNumLimbs; ++i)
    {
      writheParams.defaultPose.m_poseWeights[i] = 1.0f;
      writheParams.defaultPose.m_poseEndRelativeToRoots[i] =
        m_def->bodyDef.m_limbDefs[i]->m_defaultPoseEndRelativeToRoot;
    }
    for (uint32_t i = 0; i < eph::NetworkConstants::networkMaxNumArms; ++i)
      writheParams.importanceArm[i] = 0.0f;
    for (uint32_t i = 0; i < eph::NetworkConstants::networkMaxNumLegs; ++i)
      writheParams.importanceLeg[i] = 0.0f;
    for (uint32_t i = 0; i < eph::NetworkConstants::networkMaxNumSpines; ++i)
      writheParams.importanceSpine[i] = 0.0f;
    for (uint32_t i = 0; i < eph::NetworkConstants::networkMaxNumHeads; ++i)
      writheParams.importanceHead[i] = 0.0f;

    // Isolation experiment: CE_FORCE_WRITHE=1 turns writhe on from the start (bypassing the UI
    // checkbox), for headless verification.
    if (::getenv("CE_FORCE_WRITHE"))
    {
      for (uint32_t i = 0; i < eph::NetworkConstants::networkMaxNumArms; ++i)
        writheParams.importanceArm[i] = 1.0f;
      for (uint32_t i = 0; i < eph::NetworkConstants::networkMaxNumLegs; ++i)
        writheParams.importanceLeg[i] = 1.0f;
      for (uint32_t i = 0; i < eph::NetworkConstants::networkMaxNumSpines; ++i)
        writheParams.importanceSpine[i] = 1.0f;
      for (uint32_t i = 0; i < eph::NetworkConstants::networkMaxNumHeads; ++i)
        writheParams.importanceHead[i] = 1.0f;
    }
  }

  // Enable every module in the network (runs their entry()).
  m_network->enableModuleAndChildren(0);

  // IdleAwake (idle stance drift + random glances) is opt-in, keeping the verified balance
  // baseline untouched: CE_IDLE_AWAKE=1 enables it from the start (same as the ImGui checkbox).
  if (::getenv("CE_IDLE_AWAKE"))
    m_network->idleAwakeBehaviourInterface.params.enabled = true;

  // Test hook: CE_FREEFALL_SPIN=1 turns the freefall windmill/pedal requests up
  // (armsAmount/legsAmount default to 0, as authored in the reference FreeFall behaviour).
  if (::getenv("CE_FREEFALL_SPIN"))
  {
    m_network->hazardManagement.m_freeFallManagement.params.armsAmount = 1.0f;
    m_network->hazardManagement.m_freeFallManagement.params.legsAmount = 1.0f;
  }

  // The character framework initialises every limb as "externally supported" (in the reference
  // runtime the character starts under animation control until the animate system hands over).
  // There is no animation layer here, so no limb is externally supported: clear the flags or the
  // balance network would think the character is permanently held up.
  eph::Body& body = m_character->getBody();
  for (int i = 0; i < body.getNumLimbs(); ++i)
  {
    body.getLimb(i).setIsRootExternallySupported(false);
    body.getLimb(i).setIsEndExternallySupported(false);
  }
  if (::getenv("CE_DEBUG_EPH"))
  {
    std::printf("[EphDbg] post-init limb0 enabled=%d\n",
      (int)body.getLimb(0).getIsOutputEnabledOnAnyJoint());
    for (int i = 0; i < eph::HumanoidCharacterDef::kNumLimbs; ++i)
    {
      const eph::Matrix34& p = m_def->bodyDef.m_limbDefs[i]->m_defaultPoseEndRelativeToRoot;
      std::printf("[EphDbg] limb %s defaultPoseEndRelRoot t=(%.3f %.3f %.3f) r0=(%.2f %.2f %.2f) r1=(%.2f %.2f %.2f) r2=(%.2f %.2f %.2f)\n",
        m_def->bodyDef.m_limbDefs[i]->m_name,
        (double)p.translation().x, (double)p.translation().y, (double)p.translation().z,
        (double)p.r[0].x, (double)p.r[0].y, (double)p.r[0].z,
        (double)p.r[1].x, (double)p.r[1].y, (double)p.r[1].z,
        (double)p.r[2].x, (double)p.r[2].y, (double)p.r[2].z);
    }
  }
  if (::getenv("CE_NO_GRAVCOMP"))
  {
    body.setFeatureFlag(eph::Body::kFeatureGravityCompensation, false);
  }

  std::cout << "[EphCharacterSystem] epinephrine character initialised ("
            << m_rig->getNumParts() << " parts, " << m_network->getNumModules() << " modules)\n";
  return true;
}

//----------------------------------------------------------------------------------------------------------------------
void EphCharacterSystem::shutdown()
{
  if (m_rig)
  {
    eph::ContactFeedback::deregisterRig(m_rig);
  }
  if (m_character && m_def)
  {
    m_def->characterDef.destroyInstance(m_character);
    m_character = 0;
  }
  delete m_network;
  m_network = 0;
  delete m_rig;
  m_rig = 0;
  if (m_def)
  {
    eph::destroyHumanoidCharacterDef(m_def);
    m_def = 0;
  }
  delete (EmptyBehaviourDefs*)m_emptyBehaviourDefs;
  m_emptyBehaviourDefs = 0;
}

//----------------------------------------------------------------------------------------------------------------------
namespace
{
// Maps an actor PxShape back to its PartDef entry (index 0 = primary shape, k>0 =
// extraShapes[k-1], matching RigPhysX::build's attach order) and returns its
// collideWithRigParts flag.
bool shapeCollidesWithRigParts(const eph::RigDef* rigDef, uint32_t partIndex,
  const physx::PxShape* shape, const std::vector<physx::PxShape*>& shapesOfPart)
{
  const eph::RigPhysXDef* def = static_cast<const eph::RigPhysXDef*>(rigDef);
  const eph::RigPhysXDef::PartDef& pd = def->getPartDef(partIndex);
  for (size_t k = 0; k < shapesOfPart.size(); ++k)
  {
    if (shapesOfPart[k] == shape)
      return (k == 0) ? pd.shape.collideWithRigParts : pd.extraShapes[k - 1].collideWithRigParts;
  }
  return true;
}
} // namespace

//----------------------------------------------------------------------------------------------------------------------
void EphCharacterSystem::disableSpawnOverlaps(eph::RigPhysX& rig, uint32_t filterGroup, const char* logTag)
{
  const uint32_t n = rig.getNumParts();
  if (n > 32)
  {
    std::cerr << "[" << logTag << "] disableSpawnOverlaps: rig has " << n
              << " parts (> 32), bitmask filtering not possible - overlaps left enabled\n";
    return;
  }
  const eph::RigDef* rigDef = rig.getRigDef();
  uint32_t disableMask[32] = {};
  // Parts can carry more than one shape (PartDef::extraShapes, e.g. spine_03's second
  // capsule) - test every shape of every part pair.
  std::vector<std::vector<physx::PxShape*>> partShapes(n);
  for (uint32_t i = 0; i < n; ++i)
  {
    physx::PxRigidDynamic* a = rig.getPartPhysX(i)->getActor();
    partShapes[i].resize(a->getNbShapes());
    a->getShapes(partShapes[i].data(), (physx::PxU32)partShapes[i].size());
  }
  for (uint32_t i = 0; i < n; ++i)
  {
    physx::PxRigidDynamic* a = rig.getPartPhysX(i)->getActor();
    for (uint32_t j = i + 1; j < n; ++j)
    {
      physx::PxRigidDynamic* b = rig.getPartPhysX(j)->getActor();
      physx::PxF32 bestDepth = 0.0f;
      for (const physx::PxShape* sa : partShapes[i])
      {
        if (!shapeCollidesWithRigParts(rigDef, i, sa, partShapes[i]))
          continue; // garnish shape (see PartShape::collideWithRigParts) - no rig pairs from it
        const physx::PxTransform pa = a->getGlobalPose() * sa->getLocalPose();
        for (const physx::PxShape* sb : partShapes[j])
        {
          if (!shapeCollidesWithRigParts(rigDef, j, sb, partShapes[j]))
            continue;
          const physx::PxTransform pb = b->getGlobalPose() * sb->getLocalPose();
          physx::PxVec3 dir;
          physx::PxF32 depth = 0.0f;
          if (physx::PxGeometryQuery::computePenetration(dir, depth,
                  sa->getGeometry().any(), pa, sb->getGeometry().any(), pb) &&
              depth > bestDepth)
          {
            bestDepth = depth;
          }
        }
      }
      if (bestDepth > 0.005f)
      {
        disableMask[i] |= (1u << j);
        disableMask[j] |= (1u << i);
        std::cout << "[" << logTag << "] overlap at spawn: "
                  << rigDef->getPartName(i) << " <-> " << rigDef->getPartName(j)
                  << " depth=" << bestDepth << " (collision disabled)\n";
      }
    }
  }
  for (uint32_t i = 0; i < n; ++i)
  {
    for (physx::PxShape* shape : partShapes[i])
    {
      // Garnish shapes (PartShape::collideWithRigParts=false) ignore every rig part but still
      // collide with the environment; the rest get the spawn-overlap mask.
      const uint32_t mask = shapeCollidesWithRigParts(rigDef, i, shape, partShapes[i])
        ? disableMask[i] : 0xFFFFFFFFu;
      shape->setSimulationFilterData(physx::PxFilterData(i, 0, mask, filterGroup));
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void EphCharacterSystem::prePhysicsStep(float timeDelta)
{
  if (m_character)
  {
    // Isolation experiment: CE_POSE_HOLD=1 bypasses the behaviour network and just drives every
    // joint to its bind orientation with strong absolute drives, to prove the PhysX rig can hold
    // itself up without any balance intelligence.
    if (::getenv("CE_POSE_HOLD"))
    {
      const uint32_t numJoints = m_rig->getNumJoints();
      for (uint32_t i = 0; i < numJoints; ++i)
      {
        eph::RigJoint* joint = m_rig->getJoint(i);
        joint->setStrength(20000.0f);
        joint->setDamping(1000.0f);
        joint->setTargetOrientation(eph::Quat(eph::Quat::kIdentity));
      }
      m_character->getBody().prePhysicsStep(timeDelta, 0);
      return;
    }
    // Isolation experiment: CE_RIGID_TORSO=1 holds the spine/head/arm joints (0-11) at bind with
    // strong drives, and lets the network control the legs.
    if (::getenv("CE_RIGID_TORSO"))
    {
      static const bool useJoint[18] =
      {
        false, false, false, false, false, false, false, false, false, false, false, false,
        true, true, true, true, true, true
      };
      m_character->handlePhysicsJointMask(0, useJoint, 18);
      for (uint32_t i = 0; i < 12; ++i)
      {
        eph::RigJoint* joint = m_rig->getJoint(i);
        joint->setStrength(20000.0f);
        joint->setDamping(1000.0f);
        joint->setTargetOrientation(eph::Quat(eph::Quat::kIdentity));
      }
      m_character->prePhysicsStep(timeDelta);
      return;
    }

    // Body::postPhysicsStep disables the joint outputs at the end of every step ("get ready for
    // next update"); in the reference runtime the animation layer then re-enables them each frame
    // through the physics joint mask. There is no animation layer here and the balance behaviour
    // drives the whole rig, so re-enable every joint before the update (the canonical
    // handlePhysicsJointMask path).
    static const int maxNumJoints = 64;
    bool useJoint[maxNumJoints];
    const uint32_t numJoints = m_rig->getNumJoints();
    for (uint32_t i = 0; i < numJoints && i < (uint32_t)maxNumJoints; ++i)
    {
      useJoint[i] = true;
    }
    m_character->handlePhysicsJointMask(0, useJoint, (int)numJoints);

    m_character->prePhysicsStep(timeDelta);
  }
}

//----------------------------------------------------------------------------------------------------------------------
void EphCharacterSystem::postPhysicsStep(float timeDelta)
{
  if (m_character)
  {
    updateEnvironmentHazards();
    m_character->postPhysicsStep(timeDelta);
  }
}

//----------------------------------------------------------------------------------------------------------------------
// Scene query feeding HazardManagement's ImpactPredictor: any dynamic actor within range of the
// chest that isn't part of the character's own rig is a potential hazard, approximated as a
// sphere (see epinephrine/behaviours/Environment.h for why the eph:: layer only models spheres).
void EphCharacterSystem::updateEnvironmentHazards()
{
    eph::Environment::PatchSet& patchSet = m_network->hazardManagement.data.potentialEnvironmentHazards;
    patchSet.numPatches = 0;

    physx::PxRigidDynamic* chestActor = getPartActorByName(chestPartName());
    if (!chestActor || !m_scene)
    {
        return;
    }
    const physx::PxVec3 chestPos = chestActor->getGlobalPose().p;
    const float searchRadius = 3.0f; // metres; matches a generous objectTrackingRadius

    const physx::PxU32 count = m_scene->getNbActors(physx::PxActorTypeFlag::eRIGID_DYNAMIC);
    if (count == 0)
    {
        return;
    }
    std::vector<physx::PxActor*> actors(count);
    m_scene->getActors(physx::PxActorTypeFlag::eRIGID_DYNAMIC, actors.data(), count);

    float slotDistSqr[eph::Environment::kMaxNumPatches] = {};
    int32_t numSlotsUsed = 0;

    for (physx::PxU32 i = 0; i < count; ++i)
    {
        physx::PxRigidDynamic* actor = actors[i]->is<physx::PxRigidDynamic>();
        if (!actor)
        {
            continue;
        }

        // Skip the character's own rig parts.
        bool isOwnPart = false;
        for (uint32_t p = 0; p < m_rig->getNumParts() && !isOwnPart; ++p)
        {
            isOwnPart = (m_rig->getPartPhysX(p)->getActor() == actor);
        }
        if (isOwnPart)
        {
            continue;
        }
        // Kinematic/gravity-off helper actors (character controller shells etc.) aren't hazards.
        if (actor->getRigidBodyFlags() & physx::PxRigidBodyFlag::eKINEMATIC)
        {
            continue;
        }

        const physx::PxVec3 pos = actor->getGlobalPose().p;
        const float distSqr = (pos - chestPos).magnitudeSquared();
        if (distSqr > searchRadius * searchRadius)
        {
            continue;
        }

        // Keep the kMaxNumPatches closest actors found, compacted into slots [0, numSlotsUsed).
        int targetSlot;
        if (numSlotsUsed < eph::Environment::kMaxNumPatches)
        {
            targetSlot = numSlotsUsed++;
        }
        else
        {
            int worstSlot = 0;
            for (int s = 1; s < eph::Environment::kMaxNumPatches; ++s)
            {
                if (slotDistSqr[s] > slotDistSqr[worstSlot])
                {
                    worstSlot = s;
                }
            }
            if (distSqr >= slotDistSqr[worstSlot])
            {
                continue;
            }
            targetSlot = worstSlot;
        }

        const physx::PxBounds3 bounds = actor->getWorldBounds();
        const float boundingRadius = bounds.getExtents().magnitude();

        eph::Environment::Patch patch;
        patch.corner = eph::Vector3(pos.x, pos.y, pos.z);
        patch.radius = boundingRadius;
        patch.state.position = patch.corner;
        const physx::PxVec3 linVel = actor->getLinearVelocity();
        const physx::PxVec3 angVel = actor->getAngularVelocity();
        patch.state.velocity = eph::Vector3(linVel.x, linVel.y, linVel.z);
        patch.state.angularVelocity = eph::Vector3(angVel.x, angVel.y, angVel.z);
        patch.state.acceleration.setToZero(); // not tracked frame-to-frame; treated as constant velocity
        patch.state.mass = actor->getMass();
        patch.state.shapeID = reinterpret_cast<int64_t>(actor);
        patch.state.isStatic = false;

        slotDistSqr[targetSlot] = distSqr;
        patchSet.patches[targetSlot] = patch;
    }

    patchSet.numPatches = numSlotsUsed;
}

//----------------------------------------------------------------------------------------------------------------------
eph::BalanceBehaviourInterface::Params& EphCharacterSystem::balanceParams()
{
  return m_network->balanceBehaviourInterface.params;
}

//----------------------------------------------------------------------------------------------------------------------
eph::LookBehaviourInterface::Params& EphCharacterSystem::lookParams()
{
  return m_network->lookBehaviourInterface.params;
}

//----------------------------------------------------------------------------------------------------------------------
eph::WritheBehaviourInterface::Params& EphCharacterSystem::writheParams()
{
  return m_network->writheBehaviourInterface.params;
}

//----------------------------------------------------------------------------------------------------------------------
eph::FreeFallManagement::Params& EphCharacterSystem::freeFallParams()
{
  return m_network->hazardManagement.m_freeFallManagement.params;
}

//----------------------------------------------------------------------------------------------------------------------
bool EphCharacterSystem::isInFreefall() const
{
  return m_network->hazardManagement.m_freeFallManagement.data.isInFreefall;
}

//----------------------------------------------------------------------------------------------------------------------
bool EphCharacterSystem::isBalanced() const
{
  return balanceAmount() > 0.0f;
}

//----------------------------------------------------------------------------------------------------------------------
float EphCharacterSystem::balanceAmount() const
{
  return m_network ? m_network->balanceBehaviourInterface.feedOut.balanceAmount : 0.0f;
}

//----------------------------------------------------------------------------------------------------------------------
uint32_t EphCharacterSystem::consumeBalanceMessages()
{
  if (!m_network)
    return 0;
  uint32_t messages = m_network->balanceBehaviourInterface.data.messages;
  m_network->balanceBehaviourInterface.data.messages = 0;
  return messages;
}

//----------------------------------------------------------------------------------------------------------------------
physx::PxRigidDynamic* EphCharacterSystem::getPartActor(uint32_t partIndex) const
{
  if (!m_rig || partIndex >= m_rig->getNumParts())
    return nullptr;
  return m_rig->getPartPhysX(partIndex)->getActor();
}

//----------------------------------------------------------------------------------------------------------------------
physx::PxRigidDynamic* EphCharacterSystem::getPartActorByName(const char* partName) const
{
  if (!m_rig || !partName)
    return nullptr;
  const eph::RigDef* rigDef = m_rig->getRigDef();
  for (uint32_t i = 0; i < m_rig->getNumParts(); ++i)
  {
    if (rigDef->getPartName(i) && strcmp(rigDef->getPartName(i), partName) == 0)
      return m_rig->getPartPhysX(i)->getActor();
  }
  return nullptr;
}

//----------------------------------------------------------------------------------------------------------------------
float EphCharacterSystem::getPelvisHeight() const
{
  // The root part of the root (spine) limb is the pelvis.
  if (!m_def || !m_rig)
    return 0.0f;
  const int32_t pelvisIndex = m_def->limbDefs[eph::HumanoidCharacterDef::kSpine].m_rootIndex;
  physx::PxRigidDynamic* actor = getPartActor((uint32_t)pelvisIndex);
  return actor ? actor->getGlobalPose().p.y : 0.0f;
}

//----------------------------------------------------------------------------------------------------------------------
const char* EphCharacterSystem::pelvisPartName() const
{
  if (!m_def || !m_rig)
    return "";
  const int32_t pelvisIndex = m_def->limbDefs[eph::HumanoidCharacterDef::kSpine].m_rootIndex;
  return m_rig->getRigDef()->getPartName((uint32_t)pelvisIndex);
}

//----------------------------------------------------------------------------------------------------------------------
const char* EphCharacterSystem::chestPartName() const
{
  if (!m_def || !m_rig)
    return "";
  const int32_t chestIndex = m_def->limbDefs[eph::HumanoidCharacterDef::kSpine].m_endIndex;
  return m_rig->getRigDef()->getPartName((uint32_t)chestIndex);
}

} // namespace CustomEngine
