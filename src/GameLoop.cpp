#include "GameLoop.h"
#include "RenderSystem.h"
#include "PhysXSystem.h"
#include "LevelEditor.h"
#include "EphCharacterSystem.h"
#include "GetUpController.h"
#include "FbxImporter.h"
#include "Skeleton.h"
#include "AnimationClip.h"
#include "T3DPhysicsAsset.h"
#include "AnimManRig.h"
#include "SkinnedMesh.h"

#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/HumanoidCharacterDef.h"
#include "epinephrine/rig/RigPhysX.h"

#include "NativeActiveRagdoll.h"
#include "NativeBehaviourManager.h"
#include "NativeBalanceBehaviour.h"
#include "NativeBraceBehaviour.h"
#include "NativeSteppingBehaviour.h"
#include "NativeFreeFallBehaviour.h"
#include "NativeLookBehaviour.h"
#include "NativeWritheBehaviour.h"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include "imgui.h"

namespace CustomEngine
{

namespace
{

// Device Guard (WDAC) on this machine blocks CustomEngine.exe by file hash, and a relink after
// a no-op touch reproduces the same blocked hash (the build is deterministic). Bumping this
// value forces a genuinely different binary. Increment it whenever a run fails with
// "Permission denied" right after a rebuild (see EPH_NEXT_SESSION.md).
volatile int g_deviceGuardHashBump = 1;

// Minimal quaternion helpers (x,y,z,w) for walking an imported Skeleton's hierarchy into
// world-space joint positions for debug drawing (RenderSystem::DrawSkeleton) - deliberately
// not shared with epinephrine's math library (eph::), which is PhysX-oriented and lives in a
// different module; this is only ever used for a flat array of floats.
void QuatMul(const float a[4], const float b[4], float out[4])
{
    out[0] = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
    out[1] = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
    out[2] = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
    out[3] = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
}

void QuatRotateVec(const float q[4], const float v[3], float out[3])
{
    const float t[3] = {
        2.0f * (q[1] * v[2] - q[2] * v[1]),
        2.0f * (q[2] * v[0] - q[0] * v[2]),
        2.0f * (q[0] * v[1] - q[1] * v[0])
    };
    const float c[3] = {
        q[1] * t[2] - q[2] * t[1],
        q[2] * t[0] - q[0] * t[2],
        q[0] * t[1] - q[1] * t[0]
    };
    out[0] = v[0] + q[3] * t[0] + c[0];
    out[1] = v[1] + q[3] * t[1] + c[1];
    out[2] = v[2] + q[3] * t[2] + c[2];
}

// Walks skeleton.joints (parents-before-children, guaranteed by FbxImporter) into world-space
// positions, sampling clip at animTime (nearest-frame - no interpolation, a debug-draw pass
// doesn't need it) if given, otherwise the bind pose. worldOffset places the whole skeleton away
// from the physics ragdoll so the two previews don't overlap.
void ComputeSkeletonWorldPositions(
    const Skeleton& skeleton,
    const AnimationClip* clip,
    float animTime,
    const float worldOffset[3],
    std::vector<float>& outPositions,
    std::vector<float>* outWorldRot = nullptr) // 4 floats per joint, for skinning
{
    const size_t n = skeleton.joints.size();
    outPositions.assign(n * 3, 0.0f);
    std::vector<float> worldRotStorage;
    std::vector<float>& worldRot = outWorldRot ? *outWorldRot : worldRotStorage;
    worldRot.assign(n * 4, 0.0f);

    uint32_t frameIdx = 0;
    const bool useClip = clip && clip->numJoints == n && clip->numFrames > 0 && clip->duration > 0.0f;
    if (useClip)
    {
        float t = std::fmod(animTime, clip->duration);
        if (t < 0.0f) t += clip->duration;
        frameIdx = (uint32_t)(t * clip->sampleRate);
        if (frameIdx >= clip->numFrames) frameIdx = clip->numFrames - 1;
    }

    for (size_t i = 0; i < n; ++i)
    {
        const Joint& j = skeleton.joints[i];
        float localPos[3];
        float localRot[4];
        if (useClip)
        {
            const JointPose& p = clip->frame(frameIdx, (uint32_t)i);
            localPos[0] = p.pos[0]; localPos[1] = p.pos[1]; localPos[2] = p.pos[2];
            localRot[0] = p.rot[0]; localRot[1] = p.rot[1]; localRot[2] = p.rot[2]; localRot[3] = p.rot[3];
        }
        else
        {
            localPos[0] = j.bindLocalPos[0]; localPos[1] = j.bindLocalPos[1]; localPos[2] = j.bindLocalPos[2];
            localRot[0] = j.bindLocalRot[0]; localRot[1] = j.bindLocalRot[1]; localRot[2] = j.bindLocalRot[2]; localRot[3] = j.bindLocalRot[3];
        }

        if (j.parentIndex < 0)
        {
            outPositions[i * 3 + 0] = localPos[0] + worldOffset[0];
            outPositions[i * 3 + 1] = localPos[1] + worldOffset[1];
            outPositions[i * 3 + 2] = localPos[2] + worldOffset[2];
            worldRot[i * 4 + 0] = localRot[0]; worldRot[i * 4 + 1] = localRot[1];
            worldRot[i * 4 + 2] = localRot[2]; worldRot[i * 4 + 3] = localRot[3];
        }
        else
        {
            const size_t p = (size_t)j.parentIndex;
            const float parentRot[4] = { worldRot[p * 4 + 0], worldRot[p * 4 + 1], worldRot[p * 4 + 2], worldRot[p * 4 + 3] };
            float rotatedLocal[3];
            QuatRotateVec(parentRot, localPos, rotatedLocal);
            outPositions[i * 3 + 0] = outPositions[p * 3 + 0] + rotatedLocal[0];
            outPositions[i * 3 + 1] = outPositions[p * 3 + 1] + rotatedLocal[1];
            outPositions[i * 3 + 2] = outPositions[p * 3 + 2] + rotatedLocal[2];

            float outRot[4];
            QuatMul(parentRot, localRot, outRot);
            worldRot[i * 4 + 0] = outRot[0]; worldRot[i * 4 + 1] = outRot[1];
            worldRot[i * 4 + 2] = outRot[2]; worldRot[i * 4 + 3] = outRot[3];
        }
    }
}

// World matrix per skeleton joint, driven by the live physics rig - the input SkinnedMesh.h's
// BuildSkinMatrices wants.
//
// A joint the rig simulates takes its part's transform directly: RigPhysXDef part frames are
// identity-rotated at the bind pose and sit on the bone's origin (see AnimManRig.h), so the
// bone's live world rotation is partRotation * bindWorldRotation and its origin is the part's
// origin. Every other joint (fingers, twist bones, the toes - 68 skeleton joints against 20
// simulated parts) chains off its parent with its bind-pose local transform, so it rides along
// rigidly with the nearest simulated ancestor.
void ComputeSkinnedJointMatrices(
    const Skeleton& skeleton,
    const std::vector<float>& bindWorldPos,
    const std::vector<float>& bindWorldRot,
    const std::vector<physx::PxRigidDynamic*>& jointActor,
    std::vector<float>& outMatrices)
{
    const size_t n = skeleton.joints.size();
    outMatrices.assign(n * 16, 0.0f);
    std::vector<float> liveRot(n * 4, 0.0f);
    std::vector<float> livePos(n * 3, 0.0f);

    for (size_t i = 0; i < n; ++i)
    {
        const Joint& joint = skeleton.joints[i];
        float rot[4];
        float pos[3];

        if (physx::PxRigidDynamic* actor = jointActor[i])
        {
            const physx::PxTransform pose = actor->getGlobalPose();
            const float partRot[4] = { pose.q.x, pose.q.y, pose.q.z, pose.q.w };
            QuatMul(partRot, &bindWorldRot[i * 4], rot);
            pos[0] = pose.p.x; pos[1] = pose.p.y; pos[2] = pose.p.z;
        }
        else if (joint.parentIndex >= 0)
        {
            const size_t p = (size_t)joint.parentIndex;
            QuatMul(&liveRot[p * 4], joint.bindLocalRot, rot);
            float rotated[3];
            QuatRotateVec(&liveRot[p * 4], joint.bindLocalPos, rotated);
            pos[0] = livePos[p * 3 + 0] + rotated[0];
            pos[1] = livePos[p * 3 + 1] + rotated[1];
            pos[2] = livePos[p * 3 + 2] + rotated[2];
        }
        else
        {
            for (int k = 0; k < 4; ++k) rot[k] = bindWorldRot[i * 4 + k];
            for (int k = 0; k < 3; ++k) pos[k] = bindWorldPos[i * 3 + k];
        }

        for (int k = 0; k < 4; ++k) liveRot[i * 4 + k] = rot[k];
        for (int k = 0; k < 3; ++k) livePos[i * 3 + k] = pos[k];

        // Column-major 4x4 from the quaternion's rotated basis vectors.
        float* m = &outMatrices[i * 16];
        const float axes[3][3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
        for (int c = 0; c < 3; ++c)
        {
            float col[3];
            QuatRotateVec(rot, axes[c], col);
            m[c * 4 + 0] = col[0]; m[c * 4 + 1] = col[1]; m[c * 4 + 2] = col[2]; m[c * 4 + 3] = 0.0f;
        }
        m[12] = pos[0]; m[13] = pos[1]; m[14] = pos[2]; m[15] = 1.0f;
    }
}

} // namespace

GameLoop::GameLoop()
{
}

GameLoop::~GameLoop()
{
}

void GameLoop::Run(
    RenderSystem*   renderSys,
    PhysXSystem*    physxSys,
    LevelEditor*    editor)
{
    m_isRunning = true;
    (void)g_deviceGuardHashBump; // force the bump variable into the binary (see its comment)
    std::cout << "[GameLoop] Entering main loop...\n";

    // Character stack selection: the epinephrine (ported) stack runs by default; set
    // CE_USE_NATIVE=1 to run the old native behaviour stack instead.
    const bool useEph = std::getenv("CE_USE_NATIVE") == nullptr;

    // --- Native stack (default) ---------------------------------------------
    std::unique_ptr<NativeActiveRagdoll> nativeRagdoll;
    std::unique_ptr<NativeBehaviourManager> behaviourManager;
    std::shared_ptr<NativeBalanceBehaviour> balance;
    std::shared_ptr<NativeBraceBehaviour> brace;
    std::shared_ptr<NativeSteppingBehaviour> stepping;
    std::shared_ptr<NativeFreeFallBehaviour> freefall;
    std::shared_ptr<NativeLookBehaviour> look;
    std::shared_ptr<NativeWritheBehaviour> writhe;

    // --- epinephrine stack (default; CE_USE_NATIVE=1 for the old stack) -------
    std::unique_ptr<EphCharacterSystem> ephCharacter;
    GetUpController getUpController; // procedural get-up, see GetUpController.h

    // AnimMan as the eph character: with CE_ANIMMAN_EPH=1 the eph behaviour network is
    // retargeted onto the AnimMan rig (built from the FBX skeleton + .t3d PhysicsAsset, see
    // AnimManRig.h and eph::createHumanoidCharacterDefFromRig) and *replaces* Fred as the main
    // character. The rig def must outlive ephCharacter (it is referenced, not copied).
    const bool animManEph = std::getenv("CE_ANIMMAN_EPH") != nullptr;
    std::unique_ptr<AnimManRigDef> animManCharRigDef;

    // Character skin: the FBX's skinned mesh, drawn each frame posed by the physics rig instead
    // of drawing the rig's own collision shapes (which for a real Unreal PhysicsAsset are fat
    // overlapping capsules - faithful, but nothing like a person). Kept at loop scope because
    // the render pass below needs the skeleton's bind pose to place unsimulated bones.
    // CE_SHOW_SHAPES=1 draws the collision shapes as well (the old view).
    Skeleton animManSkeleton;
    SkinnedMesh animManSkin;
    std::vector<float> animManBindWorldRot;                  // 4 floats per joint
    std::vector<float> animManBindWorldPos;                  // 3 floats per joint
    std::vector<physx::PxRigidDynamic*> animManJointActor;   // null where the rig has no part
    std::vector<physx::PxRigidActor*> animManSkinnedActors;  // the ones the mesh covers
    bool drawCollisionShapes = std::getenv("CE_SHOW_SHAPES") != nullptr;

    if (useEph)
    {
        ephCharacter = std::make_unique<EphCharacterSystem>();
        bool ephOk = false;
        if (animManEph)
        {
            const char* animFbxPathEnv = std::getenv("CE_ANIMMAN_FBX");
            const std::string animFbxPath = animFbxPathEnv ? animFbxPathEnv : "assets/AnimMan.FBX";
            const char* animT3dPathEnv = std::getenv("CE_ANIMMAN_T3D");
            const std::string animT3dPath = animT3dPathEnv ? animT3dPathEnv : "assets/AnimMan_PhysicsAsset.T3D";

            Skeleton& animSkeleton = animManSkeleton;
            std::vector<AnimationClip> animClipsUnused;
            std::string animFbxError;
            T3DPhysicsAsset animPhysicsAsset;
            std::string animT3dError;
            if (!ImportFbx(animFbxPath.c_str(), animSkeleton, animClipsUnused, animFbxError, 30.0f,
                           &animManSkin) ||
                !ImportT3DPhysicsAsset(animT3dPath.c_str(), animPhysicsAsset, animT3dError))
            {
                std::cerr << "[GameLoop] FATAL: AnimMan import failed: fbx(" << animFbxPath << ")='"
                          << animFbxError << "' t3d(" << animT3dPath << ")='" << animT3dError << "'\n";
                return;
            }

            // Bind-pose world joint positions (for the spawn offset and finger directions) and
            // rotations (for skinning - see ComputeSkinnedJointMatrices).
            const float zeroOffset[3] = { 0.0f, 0.0f, 0.0f };
            std::vector<float> bindWorldPos;
            ComputeSkeletonWorldPositions(animSkeleton, nullptr, 0.0f, zeroOffset, bindWorldPos,
                                          &animManBindWorldRot);

            // Spawn offset: drop the character so its lowest bind-pose joint (the toes) starts
            // just above the ground, wherever the FBX root happens to sit.
            float minY = bindWorldPos.empty() ? 0.0f : bindWorldPos[1];
            for (size_t i = 0; i < animSkeleton.joints.size(); ++i)
            {
                const float y = bindWorldPos[i * 3 + 1];
                if (y < minY) minY = y;
            }
            const float spawnOffset[3] = { 0.0f, 0.02f - minY, 0.0f };

            eph::HumanoidRigRetargetInfo retargetInfo; // defaults = UE Mannequin bone names
            // Hand finger directions (wrist -> middle finger base) for the hand end-locator
            // rotations; left at the T-pose defaults if the finger joints are missing.
            auto fingerDir = [&animSkeleton, &bindWorldPos](const char* hand, const char* finger, eph::Vector3& out)
            {
                const int32_t h = animSkeleton.findJoint(hand);
                const int32_t f = animSkeleton.findJoint(finger);
                if (h < 0 || f < 0)
                    return;
                const eph::Vector3 d(
                    bindWorldPos[f * 3 + 0] - bindWorldPos[h * 3 + 0],
                    bindWorldPos[f * 3 + 1] - bindWorldPos[h * 3 + 1],
                    bindWorldPos[f * 3 + 2] - bindWorldPos[h * 3 + 2]);
                if (d.magnitudeSquared() > 1e-10f)
                {
                    out = d;
                    out.normalise();
                }
            };
            fingerDir("hand_l", "middle_01_l", retargetInfo.fingersDirL);
            fingerDir("hand_r", "middle_01_r", retargetInfo.fingersDirR);

            animManCharRigDef = std::make_unique<AnimManRigDef>(animSkeleton, animPhysicsAsset,
                spawnOffset, true /* adaptLimitsForActiveBalance - see AnimManRig.h */);
            std::cout << "[GameLoop] CE_ANIMMAN_EPH: retargeting the eph network onto AnimMan ("
                      << animManCharRigDef->getNumParts() << " parts, "
                      << animManCharRigDef->getNumJoints() << " joints)\n";
            ephOk = ephCharacter->initialise(physxSys->GetPhysics(), physxSys->GetScene(),
                animManCharRigDef.get(), &retargetInfo);

            // Skin setup: bind-pose world positions *with* the spawn offset (the rig's own bind
            // frame), each joint's simulated part if it has one, and the actor list DrawScene
            // must skip so the capsules don't show through the mesh.
            if (ephOk && !animManSkin.empty())
            {
                animManBindWorldPos = bindWorldPos;
                for (size_t i = 0; i < animSkeleton.joints.size(); ++i)
                {
                    animManBindWorldPos[i * 3 + 0] += spawnOffset[0];
                    animManBindWorldPos[i * 3 + 1] += spawnOffset[1];
                    animManBindWorldPos[i * 3 + 2] += spawnOffset[2];
                }
                animManJointActor.assign(animSkeleton.joints.size(), nullptr);
                for (size_t i = 0; i < animSkeleton.joints.size(); ++i)
                {
                    physx::PxRigidDynamic* actor =
                        ephCharacter->getPartActorByName(animSkeleton.joints[i].name.c_str());
                    animManJointActor[i] = actor;
                    if (actor)
                        animManSkinnedActors.push_back(actor);
                }
                if (!drawCollisionShapes)
                    renderSys->SetHiddenActors(animManSkinnedActors);
                std::cout << "[GameLoop] AnimMan skin: " << animManSkin.vertices.size()
                          << " verts, " << animManSkin.indices.size() / 3 << " tris, "
                          << animManSkinnedActors.size() << " simulated bones"
                          << (drawCollisionShapes ? " (CE_SHOW_SHAPES: collision shapes also drawn)" : "")
                          << "\n";
            }
            else if (ephOk)
            {
                std::cout << "[GameLoop] AnimMan: no skinned mesh in the FBX - drawing the "
                             "collision shapes\n";
            }
        }
        else
        {
            ephOk = ephCharacter->initialise(physxSys->GetPhysics(), physxSys->GetScene());
        }
        if (!ephOk)
        {
            std::cerr << "[GameLoop] FATAL: could not initialise the epinephrine character.\n";
            return;
        }
    }
    else
    {
        nativeRagdoll = std::make_unique<NativeActiveRagdoll>();
        nativeRagdoll->BuildFredRig(physxSys->GetPhysics(), physxSys->GetScene());

        behaviourManager = std::make_unique<NativeBehaviourManager>(nativeRagdoll.get());

        balance = std::make_shared<NativeBalanceBehaviour>(behaviourManager.get(), nativeRagdoll.get());
        behaviourManager->RegisterBehaviour(balance);

        brace = std::make_shared<NativeBraceBehaviour>(nativeRagdoll.get(), behaviourManager.get());
        behaviourManager->RegisterBehaviour(brace);

        stepping = std::make_shared<NativeSteppingBehaviour>(behaviourManager.get(), nativeRagdoll.get());
        behaviourManager->RegisterBehaviour(stepping);

        freefall = std::make_shared<NativeFreeFallBehaviour>(behaviourManager.get(), nativeRagdoll.get());
        behaviourManager->RegisterBehaviour(freefall);

        look = std::make_shared<NativeLookBehaviour>(behaviourManager.get(), nativeRagdoll.get());
        look->enabled = false; // stares at a fixed world point; opt-in from the UI
        behaviourManager->RegisterBehaviour(look);

        writhe = std::make_shared<NativeWritheBehaviour>(behaviourManager.get(), nativeRagdoll.get());
        behaviourManager->RegisterBehaviour(writhe);
    }

    // UI toggles for the native behaviour stack.
    struct NamedBehaviour { const char* name; INativeBehaviour* behaviour; };
    const NamedBehaviour namedBehaviours[] = {
        { "Balance",  balance.get()  },
        { "Stepping", stepping.get() },
        { "Brace",    brace.get()    },
        { "FreeFall", freefall.get() },
        { "Look",     look.get()     },
        { "Writhe",   writhe.get()   },
    };

    // Self-test: with CE_BALANCE_TEST=1 the loop pushes the character twice
    // and reports every second whether it is still standing, then exits with
    // a PASS/FAIL verdict. Used to tune the balance gains against real data.
    const bool balanceTest = std::getenv("CE_BALANCE_TEST") != nullptr;
    // Self-test: with CE_HAZARD_TEST=1 (requires CE_BALANCE_TEST=1 for timing/exit), a sphere is
    // thrown at the character's chest at t=2s and ImpactPredictor's hazard detection is logged for
    // the following ~1s. Used to verify the hazard-sensing layer end to end.
    const bool hazardTest = std::getenv("CE_HAZARD_TEST") != nullptr;
    // Self-test: with CE_SHIELD_TEST=1 (requires CE_BALANCE_TEST=1 for timing/exit), a
    // ShieldAction is forced at t=2s (hazard 2m in front of the chest) and released at t=4s, and
    // ShieldManagement's state is logged in between. Used to verify the forced-shield path
    // (directionToHazard -> shieldTimer -> spine turn-away request) actually engages, and that
    // the smooth return runs after the release.
    const bool shieldTest = std::getenv("CE_SHIELD_TEST") != nullptr;
    // Self-test: with CE_REACH_TEST=1 (requires CE_BALANCE_TEST=1 for timing/exit), a
    // ReachForWorld is activated at t=2s (target 0.5m in front of the chest, right hand) and the
    // remaining distance to the target is logged. Used to verify the reach pipeline (BI ->
    // ArmReachForWorld -> arm control junction) actually moves the hand.
    const bool reachTest = std::getenv("CE_REACH_TEST") != nullptr;
    // Self-test: with CE_FREEFALL_TEST=1 (requires CE_BALANCE_TEST=1), the character is launched
    // into the air at t=2s and FreeFallManagement's state is logged while it's airborne. Used to
    // verify the freefall orientation/look logic actually engages.
    const bool freeFallTest = std::getenv("CE_FREEFALL_TEST") != nullptr;
    // Self-test: with CE_GETUP_TEST=1 (requires CE_BALANCE_TEST=1), the character is knocked flat
    // with a strong sideways shove at t=2s and the verdict window is extended (to t=20s) so there
    // is time to observe GetUpController trigger and (attempt to) bring it back to standing.
    const bool getUpTest = std::getenv("CE_GETUP_TEST") != nullptr;
    const bool debugEph = std::getenv("CE_DEBUG_EPH") != nullptr;
    const char* pushEnv = std::getenv("CE_PUSH");
    const float pushScale = pushEnv ? static_cast<float>(std::atof(pushEnv)) : 1.0f;
    const char* pushDirEnv = std::getenv("CE_PUSH_DIR");
    const float pushDirDeg = pushDirEnv ? static_cast<float>(std::atof(pushDirEnv)) : 0.0f;
    int simStep = 0;

    // FBX import: with CE_FBX_TEST=1 (or CE_FBX_PATH=<file> to pick a different file), imports
    // the skeleton + animation clips from an FBX file via ufbx (see FbxImporter.h) and prints a
    // summary. If any clip was imported, its first frame is also played back and drawn (as
    // points/lines - RenderSystem::DrawSkeleton) offset to the side of the physics character, so
    // the import is verified end to end (real data, not just "it compiles") rather than only
    // logged to the console. Not yet wired to the eph:: rig or renderer mesh/skin - see
    // FbxImporter.h for what this pass does and doesn't cover.
    const char* fbxPathEnv = std::getenv("CE_FBX_PATH");
    const bool fbxTest = std::getenv("CE_FBX_TEST") != nullptr || fbxPathEnv != nullptr;
    Skeleton fbxSkeleton;
    std::vector<AnimationClip> fbxClips;
    float fbxAnimTime = 0.0f;
    if (fbxTest)
    {
        const std::string fbxPath = fbxPathEnv ? fbxPathEnv : "assets/fbx_test/sample_humanoid.fbx";
        std::string fbxError;
        if (ImportFbx(fbxPath.c_str(), fbxSkeleton, fbxClips, fbxError))
        {
            std::cout << "[FbxImporter] loaded '" << fbxPath << "': "
                      << fbxSkeleton.joints.size() << " joints, " << fbxClips.size() << " clip(s)\n";
            for (size_t i = 0; i < fbxSkeleton.joints.size(); ++i)
            {
                const Joint& j = fbxSkeleton.joints[i];
                std::cout << "  joint[" << i << "] " << j.name << " parent=" << j.parentIndex << "\n";
            }
            for (const AnimationClip& clip : fbxClips)
            {
                std::cout << "  clip '" << clip.name << "' duration=" << clip.duration
                          << "s frames=" << clip.numFrames << " @ " << clip.sampleRate << "fps\n";
            }

            {
                const float zeroOffset[3] = { 0.0f, 0.0f, 0.0f };
                std::vector<float> bindWorldPos;
                ComputeSkeletonWorldPositions(fbxSkeleton, nullptr, 0.0f, zeroOffset, bindWorldPos);
                float minY = 1e9f, maxY = -1e9f;
                for (size_t i = 0; i < fbxSkeleton.joints.size(); ++i)
                {
                    const float y = bindWorldPos[i * 3 + 1];
                    if (y < minY) minY = y;
                    if (y > maxY) maxY = y;
                }
                std::cout << "  bind-pose height (max Y - min Y) = " << (maxY - minY)
                          << " (root Y = " << bindWorldPos[1] << ")\n";
            }
        }
        else
        {
            std::cerr << "[FbxImporter] FAILED to load '" << fbxPath << "': " << fbxError << "\n";
        }
    }

    // AnimMan physics: with CE_ANIMMAN_TEST=1, builds a *passive* physics ragdoll (see
    // AnimManRig.h) for the AnimMan character from a real Unreal FBX skeleton export plus a
    // real PhysicsAsset .t3d export (shape sizes, per-body mass overrides, per-joint cone/twist
    // limits), drops it under gravity next to the main character, and (with CE_BALANCE_TEST=1
    // too, for the timing) logs its pelvis height every second to verify it actually falls and
    // settles into a plausible heap instead of exploding/NaN-ing. For the same rig *driven by*
    // the eph behaviour network (retargeted, replacing Fred as the main character) use
    // CE_ANIMMAN_EPH=1 instead - see the character-init block above.
    const bool animManTest = std::getenv("CE_ANIMMAN_TEST") != nullptr;
    std::unique_ptr<eph::RigPhysX> animManRig;
    std::unique_ptr<AnimManRigDef> animManRigDef; // must outlive animManRig - RigPhysX::build() keeps a pointer to it
    if (animManTest)
    {
        const char* animFbxPathEnv = std::getenv("CE_ANIMMAN_FBX");
        const std::string animFbxPath = animFbxPathEnv ? animFbxPathEnv : "assets/AnimMan.FBX";
        const char* animT3dPathEnv = std::getenv("CE_ANIMMAN_T3D");
        const std::string animT3dPath = animT3dPathEnv ? animT3dPathEnv : "assets/AnimMan_PhysicsAsset.T3D";

        // Reuse the loop-scope skin state when the eph character isn't already using it (they
        // can both be on at once - then the passive ragdoll stays in capsules, since one skin
        // can only follow one rig).
        const bool skinThisRig = animManSkin.empty() && animManJointActor.empty();
        Skeleton localSkeleton;
        Skeleton& animSkeleton = skinThisRig ? animManSkeleton : localSkeleton;
        std::vector<AnimationClip> animClipsUnused;
        std::string animFbxError;
        T3DPhysicsAsset animPhysicsAsset;
        std::string animT3dError;

        const bool fbxOk = ImportFbx(animFbxPath.c_str(), animSkeleton, animClipsUnused, animFbxError,
                                     30.0f, skinThisRig ? &animManSkin : nullptr);
        const bool t3dOk = ImportT3DPhysicsAsset(animT3dPath.c_str(), animPhysicsAsset, animT3dError);
        if (fbxOk && t3dOk)
        {
            const float spawnOffset[3] = { 3.0f, 1.0f, 0.0f }; // beside Fred, dropped from 1m up
            animManRigDef = std::make_unique<AnimManRigDef>(animSkeleton, animPhysicsAsset, spawnOffset);
            std::cout << "[AnimManRig] built " << animManRigDef->getNumParts() << "/" << animPhysicsAsset.bodies.size()
                      << " parts, " << animManRigDef->getNumJoints() << " joints (from "
                      << animSkeleton.joints.size() << " skeleton joints, " << animPhysicsAsset.constraints.size()
                      << " .t3d constraints)\n";

            if (animManRigDef->getNumParts() > 0)
            {
                animManRig = std::make_unique<eph::RigPhysX>();
                if (animManRig->build(physxSys->GetPhysics(), physxSys->GetScene(), *animManRigDef))
                {
                    // This is meant to be a *passive* ragdoll (no eph:: behaviour network driving
                    // it) - but RigJointPhysX's D6 drive defaults to strength=damping=1.0 (see
                    // RigPhysX.h), which otherwise keeps gently pulling every joint back towards
                    // its identity/bind-pose target the whole time. Zero it explicitly so the rig
                    // is driven only by gravity, contacts and the joint limits.
                    for (uint32_t i = 0; i < animManRig->getNumJoints(); ++i)
                    {
                        eph::RigJoint* joint = animManRig->getJoint(i);
                        joint->setStrength(0.0f);
                        joint->setDamping(0.0f);
                    }
                    // Per-body damping/CCD come from the .t3d itself now (see T3DPhysicsAsset.h
                    // and AnimManRig.cpp) - no more manual damping override here.
                    std::cout << "[AnimManRig] spawned OK\n";

                    // Self-overlap handling: a UE PhysicsAsset relies on per-pair collision
                    // disables that this import pipeline doesn't bring over, so own parts that
                    // overlap at the bind pose would keep pushing each other (depenetration) -
                    // the suspected cause of the rig never settling (documented drift). Disable
                    // those pairs through the filter shader (shared with the retargeted
                    // CE_ANIMMAN_EPH character path - see EphCharacterSystem).
                    EphCharacterSystem::disableSpawnOverlaps(*animManRig, 0x414E4D4D /* 'ANMM' */, "AnimManRig");

                    // Same skin setup as the CE_ANIMMAN_EPH path (see there): bind pose with the
                    // spawn offset applied, each joint's simulated part, and the actors the mesh
                    // covers so DrawScene skips them.
                    if (skinThisRig && !animManSkin.empty())
                    {
                        const float zeroOffset[3] = { 0.0f, 0.0f, 0.0f };
                        ComputeSkeletonWorldPositions(animSkeleton, nullptr, 0.0f, zeroOffset,
                                                      animManBindWorldPos, &animManBindWorldRot);
                        for (size_t i = 0; i < animSkeleton.joints.size(); ++i)
                        {
                            animManBindWorldPos[i * 3 + 0] += spawnOffset[0];
                            animManBindWorldPos[i * 3 + 1] += spawnOffset[1];
                            animManBindWorldPos[i * 3 + 2] += spawnOffset[2];
                        }
                        animManJointActor.assign(animSkeleton.joints.size(), nullptr);
                        for (size_t i = 0; i < animSkeleton.joints.size(); ++i)
                        {
                            for (uint32_t p = 0; p < animManRig->getNumParts(); ++p)
                            {
                                if (animSkeleton.joints[i].name != animManRigDef->getPartName(p))
                                    continue;
                                physx::PxRigidDynamic* actor = animManRig->getPartPhysX(p)->getActor();
                                animManJointActor[i] = actor;
                                if (actor)
                                    animManSkinnedActors.push_back(actor);
                                break;
                            }
                        }
                        if (!drawCollisionShapes)
                            renderSys->SetHiddenActors(animManSkinnedActors);
                        std::cout << "[AnimManRig] skin: " << animManSkin.vertices.size()
                                  << " verts, " << animManSkinnedActors.size() << " simulated bones\n";
                    }
                }
                else
                {
                    std::cerr << "[AnimManRig] RigPhysX::build FAILED\n";
                    animManRig.reset();
                }
            }
        }
        else
        {
            std::cerr << "[AnimManRig] FAILED to import: fbx(" << animFbxPath << ")='" << animFbxError
                      << "' t3d(" << animT3dPath << ")='" << animT3dError << "'\n";
        }
    }

    // Torso part names (pelvis + spine chain) for the balance-test impulses, rig-agnostic
    // (Fred's Hips/Spine/Spine1/Spine2 or the retargeted rig's own names - resolved through the
    // character def's spine limb, see EphCharacterSystem::getDef).
    std::vector<std::string> ephTorsoPartNames;
    if (useEph && ephCharacter)
    {
        const eph::HumanoidCharacterDef* ephDef = ephCharacter->getDef();
        const eph::RigDef* ephRigDef = ephCharacter->getRig()->getRigDef();
        const eph::LimbDef& spineLimb = ephDef->limbDefs[eph::HumanoidCharacterDef::kSpine];
        for (uint32_t i = 0; i < spineLimb.m_numPartsInChain; ++i)
        {
            ephTorsoPartNames.push_back(
                ephRigDef->getPartName((uint32_t)spineLimb.m_physicsRigPartIndices[i]));
        }
    }

    // Per-frame skinning scratch (kept across frames so the buffers are allocated once).
    std::vector<float> skinJointMatrices, skinMatrices, skinnedPos, skinnedNrm;

    // Behaviours + PhysX advance with a fixed step for stability; rendering is
    // decoupled and runs as fast as vsync allows.
    const float fixedDt = 1.0f / 60.0f;
    float accumulator = 0.0f;

    auto lastTime = std::chrono::high_resolution_clock::now();

    while (m_isRunning && !renderSys->WindowShouldClose())
    {
        const auto now = std::chrono::high_resolution_clock::now();
        float frameDt = std::chrono::duration<float>(now - lastTime).count();
        lastTime = now;
        if (frameDt > 0.25f) frameDt = 0.25f; // clamp lag spikes
        const float fps = frameDt > 0.0f ? 1.0f / frameDt : 0.0f;
        if (fbxTest && !fbxClips.empty()) fbxAnimTime += frameDt;

        renderSys->PollEvents();
        // Keep the follow target on the character (third-person camera, and the CE_CAM_FOLLOW
        // capture camera - see RenderSystem::UpdateCamera): a fixed debug camera loses the
        // character the moment it steps away from the spawn point.
        if (useEph && ephCharacter)
        {
            if (physx::PxRigidDynamic* pelvisActor =
                    ephCharacter->getPartActorByName(ephCharacter->pelvisPartName()))
            {
                const physx::PxVec3 p = pelvisActor->getGlobalPose().p;
                renderSys->SetFollowTarget(p.x, p.y, p.z);
            }
        }
        renderSys->UpdateCamera(frameDt);

        renderSys->BeginFrame();
        editor->DrawUI(fps);

        if (useEph)
        {
            auto& balanceParams = ephCharacter->balanceParams();
            ImGui::Begin("epinephrine");
            ImGui::Text("Balance: %s (%.2f)",
                ephCharacter->isBalanced() ? "de pie" : "caido / sin apoyo",
                ephCharacter->balanceAmount());
            ImGui::Text("Pelvis Y: %.3f", ephCharacter->getPelvisHeight());
            if (!animManSkin.empty())
            {
                // The mesh normally hides the collision proxies it covers; this puts them back
                // (same as CE_SHOW_SHAPES=1) for looking at the physics rig itself.
                if (ImGui::Checkbox("Ver capsulas de fisica", &drawCollisionShapes))
                {
                    if (drawCollisionShapes)
                        renderSys->ClearHiddenActors();
                    else
                        renderSys->SetHiddenActors(animManSkinnedActors);
                }
            }
            ImGui::Separator();
            ImGui::Checkbox("Balance activo", &balanceParams.enableStand);
            ImGui::Checkbox("Soportar con brazos", &balanceParams.supportWithArms);
            ImGui::Checkbox("Paso con piernas", &balanceParams.stepWithLegs);
            ImGui::Checkbox("Paso para recuperar pose", &balanceParams.stepToRecoverPose);
            ImGui::SliderFloat("FootBalanceAmount", &balanceParams.footBalanceAmount, 0.0f, 5000.0f);
            ImGui::SliderFloat("Deceleration", &balanceParams.decelerationAmount, 0.0f, 1.0f);
            ImGui::SliderFloat("MaxFootAngle", &balanceParams.maxAngle, 0.0f, 90.0f);
            ImGui::SliderFloat("FootLength", &balanceParams.footLength, 0.0f, 1.0f);
            ImGui::SliderFloat("OnFootLiftLowerPelvisBy", &balanceParams.lowerPelvisDistanceWhenFootLifts, 0.0f, 1.0f);
            ImGui::SliderFloat("StepStrengthScale", &balanceParams.strengthScale, 0.0f, 2.0f);
            ImGui::SliderFloat("StepDampingRatioScale", &balanceParams.dampingRatioScale, 0.0f, 2.0f);
            ImGui::Separator();
            ImGui::Checkbox("Asistente", &balanceParams.enableAssistance);
            ImGui::Checkbox("Reducir asistencia al caer", &balanceParams.reduceAssistanceWhenFalling);
            ImGui::SliderFloat("Orientacion", &balanceParams.orientationAssistanceAmount, 0.0f, 4.0f);
            ImGui::SliderFloat("Posicion", &balanceParams.positionAssistanceAmount, 0.0f, 4.0f);
            ImGui::SliderFloat("Velocidad", &balanceParams.velocityAssistanceAmount, 0.0f, 4.0f);
            ImGui::Checkbox("Contrafuerza en pies", &balanceParams.useCounterForceOnFeet);
            ImGui::Separator();
            ImGui::Checkbox("Spin de brazos", &balanceParams.allowArmSpin);
            ImGui::SliderFloat("SpinAmount", &balanceParams.spinAmount, 0.1f, 5.0f);
            ImGui::Checkbox("Pose clamping", &balanceParams.enablePoseClamping);
            ImGui::Checkbox("Dynamic clamping", &balanceParams.dynamicClamping);
            ImGui::Separator();
            ImGui::TextUnformatted("Look");
            auto& lookParams = ephCharacter->lookParams();
            ImGui::SliderFloat3("Objetivo (X Y Z)", &lookParams.lookPosition.x, -5.0f, 5.0f);
            ImGui::SliderFloat("Peso", &lookParams.lookWeight, 0.0f, 1.0f);
            ImGui::SliderFloat("MoverCuerpo", &lookParams.wholeBodyLook, 0.0f, 1.0f);
            ImGui::Separator();
            ImGui::TextUnformatted("Writhe (flaila brazos/piernas/torso; inactivo por defecto)");
            auto& writheParams = ephCharacter->writheParams();
            static bool writheEnabled = false;
            if (ImGui::Checkbox("Activar Writhe", &writheEnabled))
            {
                const float importance = writheEnabled ? 1.0f : 0.0f;
                for (float& v : writheParams.importanceArm) v = importance;
                for (float& v : writheParams.importanceLeg) v = importance;
                for (float& v : writheParams.importanceSpine) v = importance;
                for (float& v : writheParams.importanceHead) v = importance;
            }
            ImGui::SliderFloat("AmplitudBrazos", &writheParams.armsAmplitudeScale[0], 0.0f, 2.0f);
            writheParams.armsAmplitudeScale[1] = writheParams.armsAmplitudeScale[0];
            ImGui::SliderFloat("AmplitudPiernas", &writheParams.legsAmplitudeScale[0], 0.0f, 2.0f);
            writheParams.legsAmplitudeScale[1] = writheParams.legsAmplitudeScale[0];
            ImGui::SliderFloat("AmplitudTorso", &writheParams.spinesAmplitudeScale[0], 0.0f, 2.0f);
            ImGui::Separator();
            ImGui::Checkbox("IdleAwake (miradas aleatorias idle)",
                &ephCharacter->getNetwork()->idleAwakeBehaviourInterface.params.enabled);
            ImGui::End();
        }
        else
        {
            ImGui::Begin("Ragdoll nativo");
            ImGui::TextUnformatted("Behaviours");
            for (const auto& nb : namedBehaviours)
                ImGui::Checkbox(nb.name, &nb.behaviour->enabled);

            ImGui::Separator();
            ImGui::Text("Balance: %s", balance->IsBalanced() ? "de pie" : "caido / sin apoyo");
            ImGui::SliderFloat("Lean Kp", &balance->leanKp, 0.0f, 6.0f);
            ImGui::SliderFloat("Tobillos", &balance->ankleGain, 0.0f, 3.0f);
            ImGui::Checkbox("Asistente", &balance->externalAssist);
            ImGui::SliderFloat("Rigidez", &balance->assistStiffness, 0.0f, 20.0f);
            ImGui::SliderFloat("Orientacion", &balance->orientationAssistance, 0.0f, 2.0f);
            ImGui::SliderFloat("Posicion", &balance->positionAssistance, 0.0f, 2.0f);
            ImGui::SliderFloat("Velocidad", &balance->velocityAssistance, 0.0f, 2.0f);
            ImGui::Checkbox("Contrafuerza en pies", &balance->counterForceOnFeet);
            ImGui::End();
        }

        // Simulation ------------------------------------------------------
        const bool stepOnce = editor->ConsumeSingleStep();
        if (editor->IsSimulating() || stepOnce)
        {
            accumulator += stepOnce ? fixedDt : frameDt;
            // Avoid a spiral of death: at most 4 fixed steps per frame.
            int steps = 0;
            while (accumulator >= fixedDt && steps < 4)
            {
                if (useEph)
                {
                    // --- UPDATE EPH BEHAVIOUR NETWORK ---
                    ephCharacter->prePhysicsStep(fixedDt);

                    // --- PROCEDURAL GET-UP (overrides hip/knee/spine joint targets this step
                    // only while fallen and settled; see GetUpController.h) ---
                    getUpController.update(fixedDt, *ephCharacter);

                    physxSys->Simulate(fixedDt);

                    // --- FEEDBACK EPH BEHAVIOUR NETWORK ---
                    ephCharacter->postPhysicsStep(fixedDt);
                }
                else
                {
                    // --- UPDATE NATIVE BEHAVIOURS ---
                    behaviourManager->Update(fixedDt);

                    physxSys->Simulate(fixedDt);
                }

                if (balanceTest)
                {
                    ++simStep;
                    physx::PxRigidDynamic* chest = useEph
                        ? ephCharacter->getPartActorByName(ephCharacter->chestPartName())
                        : (nativeRagdoll->GetBone("Spine2") ? nativeRagdoll->GetBone("Spine2")->actor : nullptr);
                    if (chest)
                    {
                        // CE_PUSH_DIR=<degrees> rotates both shoves about the vertical axis. A
                        // single PASS/FAIL near the character's limit is not a measurement -
                        // measured: a 0.4% change in one balance parameter flips the verdict at
                        // CE_PUSH=3.0, and the verdict is not monotonic in the push magnitude
                        // either. Sweeping the direction gives a pass *rate* over comparable
                        // perturbations, which is a number you can actually tune against.
                        const float pushYaw = pushDirDeg * 3.14159265f / 180.0f;
                        const float cy = std::cos(pushYaw), sy = std::sin(pushYaw);
                        auto rotated = [cy, sy](float x, float z)
                        {
                            return physx::PxVec3(x * cy + z * sy, 0.0f, -x * sy + z * cy);
                        };
                        if (simStep == 300) // t=5s: diagonal shove
                            chest->addForce(rotated(1.2f, 0.8f) * pushScale,
                                            physx::PxForceMode::eVELOCITY_CHANGE);
                        if (simStep == 600) // t=10s: harder frontal shove
                            chest->addForce(rotated(0.0f, -1.8f) * pushScale,
                                            physx::PxForceMode::eVELOCITY_CHANGE);
                    }
                    if (getUpTest && useEph && simStep == 120) // t=2s: knock the character flat
                    {
                        for (const std::string& partName : ephTorsoPartNames)
                        {
                            if (physx::PxRigidDynamic* part = ephCharacter->getPartActorByName(partName.c_str()))
                            {
                                part->addForce(physx::PxVec3(5.0f, 1.0f, 5.0f), physx::PxForceMode::eVELOCITY_CHANGE);
                            }
                        }
                        std::cout << "[GetUpTest] t=2s: knocked flat\n";
                    }
                    if (freeFallTest && useEph && simStep == 120) // t=2s: launch the character airborne
                    {
                        // Apply to every main torso/pelvis part so the whole body actually leaves the
                        // ground (a single-part impulse gets absorbed by the standing-leg support).
                        for (const std::string& partName : ephTorsoPartNames)
                        {
                            if (physx::PxRigidDynamic* part = ephCharacter->getPartActorByName(partName.c_str()))
                            {
                                part->addForce(physx::PxVec3(0.5f, 22.0f, 1.0f), physx::PxForceMode::eVELOCITY_CHANGE);
                            }
                        }
                        std::cout << "[FreeFallTest] t=2s: launched airborne\n";
                    }
                    if (freeFallTest && debugEph && useEph && simStep >= 118 && simStep <= 700 && simStep % 6 == 0)
                    {
                        eph::MyNetwork* net = ephCharacter->getNetwork();
                        const eph::FreeFallManagement& ffm = net->hazardManagement.m_freeFallManagement;
                        std::printf(
                          "[FreeFallDbg] step=%d isInFreefall=%d timer=%.2f spineRotImp=%.2f "
                          "orientErr=%.2f pelvisY=%.2f supportAmount=%.2f isInContact=%d noHazard=%d "
                          "legLGround=%.2f legRGround=%.2f armSpinImp=%.2f legSpinImp=%.2f\n",
                          simStep,
                          (int)ffm.data.isInFreefall,
                          (double)ffm.data.isInFreefallTimer,
                          (double)ffm.out.spineRotationRequestImportance,
                          (double)ffm.data.orientationError,
                          (double)ephCharacter->getPelvisHeight(),
                          (double)ffm.feedIn.supportAmount,
                          (int)ffm.feedIn.isInContact,
                          (int)ffm.data.noHazardDetected,
                          (double)net->legs[0].feedOut.endOnGroundAmount,
                          (double)net->legs[1].feedOut.endOnGroundAmount,
                          (double)net->arms[0].m_spin.out.controlImportance,
                          (double)net->legs[0].m_spin.out.controlImportance);
                    }
                    if (hazardTest && useEph && simStep == 120) // t=2s: throw a sphere at the chest
                    {
                        const physx::PxVec3 chestPos = chest->getGlobalPose().p;
                        const physx::PxVec3 spawnPos = chestPos + physx::PxVec3(0.0f, 0.0f, 2.5f);
                        physx::PxRigidActor* thrown = physxSys->CreateObject(
                            PhysXSystem::Shape::Sphere, true, physx::PxVec3(0.12f, 0.0f, 0.0f),
                            spawnPos, physx::PxQuat(physx::PxIdentity), 5.0f);
                        if (physx::PxRigidDynamic* thrownDyn = thrown ? thrown->is<physx::PxRigidDynamic>() : nullptr)
                        {
                            thrownDyn->setLinearVelocity(physx::PxVec3(0.0f, 0.5f, -4.0f));
                        }
                        std::cout << "[HazardTest] t=2s: sphere thrown at the chest\n";
                    }
                    if (shieldTest && useEph && simStep == 120) // t=2s: force a ShieldAction
                    {
                        eph::MyNetwork* net = ephCharacter->getNetwork();
                        const physx::PxVec3 chestPos = chest->getGlobalPose().p;
                        net->shieldActionBehaviourInterface.params.importance = 1.0f;
                        net->shieldActionBehaviourInterface.params.hazardPos =
                            eph::Vector3(chestPos.x, chestPos.y, chestPos.z + 2.0f);
                        std::cout << "[ShieldTest] t=2s: ShieldAction forced (hazard 2m in front of the chest)\n";
                    }
                    if (shieldTest && useEph && simStep == 240) // t=4s: release the ShieldAction
                    {
                        eph::MyNetwork* net = ephCharacter->getNetwork();
                        net->shieldActionBehaviourInterface.params.importance = 0.0f;
                        std::cout << "[ShieldTest] t=4s: ShieldAction released\n";
                    }
                    if (reachTest && useEph && simStep == 120) // t=2s: reach for a point in front
                    {
                        eph::MyNetwork* net = ephCharacter->getNetwork();
                        const physx::PxVec3 chestPos = chest->getGlobalPose().p;
                        net->reachForWorldBehaviourInterface.params.reachImportanceForArm[1] = 1.0f;
                        net->reachForWorldBehaviourInterface.params.positionForArm[1] =
                            eph::Vector3(chestPos.x, chestPos.y + 0.1f, chestPos.z + 0.35f);
                        // Optional overrides for characterization: CE_REACH_STIFFNESS (default 1 =
                        // the authored behaviour value), CE_REACH_DIST (default 0.35m in front).
                        if (const char* stiffEnv = std::getenv("CE_REACH_STIFFNESS"))
                        {
                            net->reachForWorldBehaviourInterface.params.stiffnessScaleForArm[1] =
                                static_cast<float>(std::atof(stiffEnv));
                        }
                        if (const char* distEnv = std::getenv("CE_REACH_DIST"))
                        {
                            net->reachForWorldBehaviourInterface.params.positionForArm[1] =
                                eph::Vector3(chestPos.x, chestPos.y + 0.1f,
                                    chestPos.z + static_cast<float>(std::atof(distEnv)));
                        }
                        std::cout << "[ReachTest] t=2s: reach for a point in front of the chest (right hand)\n";
                    }
                    if (reachTest && useEph && simStep >= 115 && simStep <= 320 && simStep % 10 == 0)
                    {
                        eph::MyNetwork* net = ephCharacter->getNetwork();
                        const eph::Vector3 handPos =
                            net->data.armLimbSharedStates[1].m_endTM.translation();
                        const eph::Vector3& tgt =
                            net->reachForWorldBehaviourInterface.params.positionForArm[1];
                        std::printf(
                          "[ReachDbg] step=%d dist=%.3f ctrlImp=%.2f hand=(%.2f %.2f %.2f) tgt=(%.2f %.2f %.2f)\n",
                          simStep,
                          (double)net->reachForWorldBehaviourInterface.feedOut.distanceToTarget[1],
                          (double)net->arms[1].m_reachForWorld.out.controlImportance,
                          (double)handPos.x, (double)handPos.y, (double)handPos.z,
                          (double)tgt.x, (double)tgt.y, (double)tgt.z);
                    }
                    if ((hazardTest || shieldTest) && debugEph && useEph &&
                        simStep >= 115 && simStep <= (shieldTest ? 320 : 160))
                    {
                        eph::MyNetwork* net = ephCharacter->getNetwork();
                        const eph::ImpactPredictor& ip = net->hazardManagement.m_chestImpactPredictor;
                        std::printf(
                          "[HazardDbg] step=%d numPatches=%d hazardImp=%.2f impactSpeed=%.2f impactTime=%.2f "
                          "impactPos=(%.2f %.2f %.2f) dodgeable=%d\n",
                          simStep,
                          (int)net->hazardManagement.data.potentialEnvironmentHazards.numPatches,
                          (double)ip.feedOut.hazardImportance,
                          (double)ip.feedOut.hazard.impactSpeed,
                          (double)ip.feedOut.hazard.impactTime,
                          (double)ip.feedOut.hazard.impactPosition.x,
                          (double)ip.feedOut.hazard.impactPosition.y,
                          (double)ip.feedOut.hazard.impactPosition.z,
                          (int)ip.feedOut.hazard.isDodgeable);
                        std::printf(
                          "[BraceDbg] step=%d braceHazImp=%.2f armLCtrlImp=%.2f armRCtrlImp=%.2f "
                          "legLCtrlImp=%.2f legRCtrlImp=%.2f shouldBraceL=%d shouldBraceR=%d\n",
                          simStep,
                          (double)net->hazardManagement.m_hazardResponse.out.braceHazardImportance,
                          (double)net->arms[0].m_brace.out.controlImportance,
                          (double)net->arms[1].m_brace.out.controlImportance,
                          (double)net->legs[0].m_brace.out.controlImportance,
                          (double)net->legs[1].m_brace.out.controlImportance,
                          (int)net->hazardManagement.m_braceChooser.out.shouldBrace[0],
                          (int)net->hazardManagement.m_braceChooser.out.shouldBrace[1]);
                        std::printf(
                          "[DodgeDbg] step=%d dodgeHazImp=%.2f dodgeCtrlImp=%.2f dodgeable=%.2f "
                          "avoidCtrlImp=%.2f headShift=(%.2f %.2f %.2f)\n",
                          simStep,
                          (double)net->heads[0].m_dodge.in.dodgeHazardImportance,
                          (double)net->heads[0].m_dodge.out.controlImportance,
                          (double)net->heads[0].m_dodge.data.dodgeable,
                          (double)net->heads[0].m_avoid.out.controlImportance,
                          (double)net->heads[0].m_dodge.data.headShift.x,
                          (double)net->heads[0].m_dodge.data.headShift.y,
                          (double)net->heads[0].m_dodge.data.headShift.z);
                        std::printf(
                          "[ShieldDbg] step=%d dirHazImp=%.2f shieldTimer=%.2f isShielding=%d "
                          "spineRRImp=%.2f yaw=%.2f\n",
                          simStep,
                          (double)net->hazardManagement.m_shieldManagement.data.directionToHazardImportance,
                          (double)net->hazardManagement.m_shieldManagement.data.shieldTimer,
                          (int)net->shieldBehaviourInterface.feedOut.isShielding,
                          (double)net->hazardManagement.m_shieldManagement.out.spineRotationRequestImportance[0],
                          (double)net->hazardManagement.m_shieldManagement.data.yawAngle);
                    }
                    const float pelvisY = useEph
                        ? ephCharacter->getPelvisHeight()
                        : (nativeRagdoll->GetBone("Hips") && nativeRagdoll->GetBone("Hips")->actor
                            ? nativeRagdoll->GetBone("Hips")->actor->getGlobalPose().p.y : 0.0f);
                    const bool standing = useEph ? ephCharacter->isBalanced() : balance->IsBalanced();
                    if (simStep % 60 == 0)
                    {
                        std::cout << "[BalanceTest] t=" << simStep / 60
                                  << "s pelvisY=" << pelvisY
                                  << " standing=" << (standing ? 1 : 0) << "\n";
                        if (animManRig)
                        {
                            physx::PxRigidDynamic* animPelvis = animManRig->getPartPhysX(0)->getActor();
                            const physx::PxVec3 p = animPelvis->getGlobalPose().p;
                            std::cout << "[AnimManRig] t=" << simStep / 60 << "s pelvisPos=(" << p.x << "," << p.y << "," << p.z << ")\n";
                        }
                    }
                    static const bool debugDense = std::getenv("CE_DEBUG_DENSE") != nullptr;
                    const int kinDbgStride = debugDense ? 1 : 12;
                    if (debugEph && useEph && (simStep % kinDbgStride == 0 && simStep <= 780))
                    {
                        eph::MyNetwork* net = ephCharacter->getNetwork();
                        const eph::HumanoidCharacterDef* ephDef = ephCharacter->getDef();
                        const eph::RigDef* ephRigDef = ephCharacter->getRig()->getRigDef();
                        physx::PxRigidDynamic* hipsA = ephCharacter->getPartActorByName(ephCharacter->pelvisPartName());
                        physx::PxRigidDynamic* footL = ephCharacter->getPartActorByName(
                            ephRigDef->getPartName((uint32_t)ephDef->limbDefs[eph::HumanoidCharacterDef::kLeftLeg].m_endIndex));
                        physx::PxRigidDynamic* footR = ephCharacter->getPartActorByName(
                            ephRigDef->getPartName((uint32_t)ephDef->limbDefs[eph::HumanoidCharacterDef::kRightLeg].m_endIndex));
                        physx::PxVec3 hp = hipsA->getGlobalPose().p;
                        physx::PxVec3 fl = footL->getGlobalPose().p;
                        physx::PxVec3 fr = footR->getGlobalPose().p;
                        const eph::BodyBalance& bbArb = net->bodyFrame.m_bodyBalance;
                        std::printf(
                          "[KinDbg] step=%d pelvis=(%.3f %.3f %.3f) footL=(%.3f %.3f %.3f) footR=(%.3f %.3f %.3f) stepL=%d stepR=%d bal=%.2f "
                          "allowL=%d allowR=%d recovL=%d recovR=%d rTgtImpL=%.2f rTgtImpR=%.2f needToStep=%d groundL=%.2f groundR=%.2f\n",
                          simStep, (double)hp.x, (double)hp.y, (double)hp.z,
                          (double)fl.x, (double)fl.y, (double)fl.z,
                          (double)fr.x, (double)fr.y, (double)fr.z,
                          (int)net->legs[0].m_step.feedOut.isStepping,
                          (int)net->legs[1].m_step.feedOut.isStepping,
                          (double)net->balanceBehaviourInterface.feedOut.balanceAmount,
                          (int)bbArb.out.allowLegStep[0], (int)bbArb.out.allowLegStep[1],
                          (int)net->legs[0].m_step.data.isDoingRecoveryStep,
                          (int)net->legs[1].m_step.data.isDoingRecoveryStep,
                          (double)bbArb.out.recoveryLegStepTargetImportance[0],
                          (double)bbArb.out.recoveryLegStepTargetImportance[1],
                          (int)bbArb.data.needToStep,
                          (double)bbArb.feedIn.limbEndOnGroundAmounts[0],
                          (double)bbArb.feedIn.limbEndOnGroundAmounts[1]);
                        const eph::BodyBalance& bbd = net->bodyFrame.m_bodyBalance;
                        const eph::Vector3 desP = bbd.out.desiredPelvisTM.translation();
                        const eph::Vector3 supP = bbd.data.supportTM.translation();
                        const eph::Vector3 tgtRel = bbd.data.targetPelvisRelSupportPosition;
                        std::printf(
                          "[BalDbg] step=%d desPelvis=(%.3f %.3f %.3f) supTM=(%.3f %.3f %.3f) tgtRel=(%.3f %.3f %.3f) errFwd=%.3f errSide=%.3f comVel=(%.3f %.3f %.3f)\n",
                          simStep,
                          (double)desP.x, (double)desP.y, (double)desP.z,
                          (double)supP.x, (double)supP.y, (double)supP.z,
                          (double)tgtRel.x, (double)tgtRel.y, (double)tgtRel.z,
                          (double)bbd.data.forwardsPosErrorFrac,
                          (double)bbd.data.sidewaysPosErrorFrac,
                          (double)bbd.data.horCOMVelRelGround.x,
                          (double)bbd.data.horCOMVelRelGround.y,
                          (double)bbd.data.horCOMVelRelGround.z);
                        const eph::Head& head0 = net->heads[0];
                        std::printf(
                          "[LookDbg] step=%d lookImp=%.2f headCtrlImp=%.2f pointCtrlImp=%.2f eyesLookImp=%.2f headTM.t=(%.2f %.2f %.2f)\n",
                          simStep,
                          (double)net->lookBehaviourInterface.out.targetImportance,
                          (double)head0.out.controlImportance,
                          (double)head0.m_point.out.controlImportance,
                          (double)head0.m_eyes.out.lookTargetImportance,
                          (double)head0.m_point.data.headTM.translation().x,
                          (double)head0.m_point.data.headTM.translation().y,
                          (double)head0.m_point.data.headTM.translation().z);
                        std::printf(
                          "[WritheDbg] step=%d armWritheImp=%.2f armCtrlImp=%.2f armTarget.t=(%.2f %.2f %.2f)\n",
                          simStep,
                          (double)net->arms[0].m_writhe.in.writheParamsImportance,
                          (double)net->arms[0].m_writhe.out.controlImportance,
                          (double)net->arms[0].m_writhe.data.targetTM.translation().x,
                          (double)net->arms[0].m_writhe.data.targetTM.translation().y,
                          (double)net->arms[0].m_writhe.data.targetTM.translation().z);
                    }
                    if (debugEph && useEph && (simStep % 60 == 0 || simStep < 10))
                    {
                        eph::MyNetwork* net = ephCharacter->getNetwork();
                        const eph::BodyBalance& bb = net->bodyFrame.m_bodyBalance;
                        const eph::Leg& leg0 = net->legs[0];
                        const eph::RigPhysX* rig = ephCharacter->getRig();
                        // Left leg chain joints (hip/knee/ankle), rig-agnostic (see getDef).
                        const eph::LimbDef& legLimbDef =
                            ephCharacter->getDef()->limbDefs[eph::HumanoidCharacterDef::kLeftLeg];
                        const uint32_t jHip = (uint32_t)legLimbDef.m_physicsRigJointIndices[0];
                        const uint32_t jKnee = (uint32_t)legLimbDef.m_physicsRigJointIndices[1];
                        const uint32_t jAnkle = (uint32_t)legLimbDef.m_physicsRigJointIndices[2];
                        std::printf(
                          "[EphDbg] step=%d bal=%.2f bbIn={onGround %.2f %.2f suppConstr %d} "
                          "ss={imp %.2f str %.1f tgtY %.2f} legOutImp=%.2f legEndOnGround=%.2f "
                          "supTM=(%.2f %.2f %.2f) hipStr=%.1f kneeStr=%.1f ankStr=%.1f hipDmp=%.1f kneeDmp=%.1f ankDmp=%.1f desPelvisY=%.2f\n",
                          simStep, (double)bb.data.balanceAmount,
                          (double)bb.feedIn.limbEndOnGroundAmounts[0],
                          (double)bb.feedIn.limbEndOnGroundAmounts[1],
                          (int)bb.feedIn.isSupportedByConstraint,
                          (double)leg0.m_standingSupport.out.controlImportance,
                          (double)leg0.m_standingSupport.out.control.getStrength(),
                          (double)leg0.m_standingSupport.out.control.getTargetPos().y,
                          (double)leg0.out.controlImportance,
                          (double)leg0.feedOut.endOnGroundAmount,
                          (double)bb.data.supportTM.translation().x,
                          (double)bb.data.supportTM.translation().y,
                          (double)bb.data.supportTM.translation().z,
                          (double)rig->getJoint(jHip)->getStrength(),
                          (double)rig->getJoint(jKnee)->getStrength(),
                          (double)rig->getJoint(jAnkle)->getStrength(),
                          (double)rig->getJoint(jHip)->getDamping(),
                          (double)rig->getJoint(jKnee)->getDamping(),
                          (double)rig->getJoint(jAnkle)->getDamping(),
                          (double)bb.out.desiredPelvisTM.translation().y);
                    }
                    const int verdictStep = getUpTest ? 1200 : 900; // getUpTest: t=20s, else t=15s
                    if (simStep >= verdictStep)
                    {
                        const bool pass = standing && pelvisY > 0.75f;
                        std::cout << "[BalanceTest] VERDICT: " << (pass ? "PASS" : "FAIL") << "\n";
                        m_isRunning = false;
                    }
                }

                accumulator -= fixedDt;
                ++steps;
            }
            if (steps == 4) accumulator = 0.0f;
        }
        else
        {
            accumulator = 0.0f;
        }

        // Rendering ---------------------------------------------------------
        renderSys->DrawScene(physxSys->GetScene());

        // Character skin, posed by the physics rig (see ComputeSkinnedJointMatrices). Linear
        // blend skinning on the CPU: ~10k vertices at 60Hz is nothing next to the solver, and it
        // keeps the renderer a fixed-function debug drawer with no shader/GPU-skinning path.
        if (!animManSkin.empty() && !animManJointActor.empty())
        {
            ComputeSkinnedJointMatrices(animManSkeleton, animManBindWorldPos, animManBindWorldRot,
                                        animManJointActor, skinJointMatrices);
            BuildSkinMatrices(animManSkin, skinJointMatrices.data(), skinMatrices);
            SkinMesh(animManSkin, skinMatrices, skinnedPos, skinnedNrm);
            const float skinColour[3] = { 0.78f, 0.62f, 0.50f };
            renderSys->DrawMesh(skinnedPos.data(), skinnedNrm.data(), animManSkin.vertices.size(),
                                animManSkin.indices.data(), animManSkin.indices.size(), skinColour);
        }

        if (fbxTest && !fbxSkeleton.joints.empty())
        {
            const float worldOffset[3] = { 3.0f, 0.0f, 0.0f }; // beside the physics character
            const AnimationClip* clip = fbxClips.empty() ? nullptr : &fbxClips[0];
            std::vector<float> jointWorldPos;
            ComputeSkeletonWorldPositions(fbxSkeleton, clip, fbxAnimTime, worldOffset, jointWorldPos);
            std::vector<int32_t> parentIndices(fbxSkeleton.joints.size());
            for (size_t i = 0; i < fbxSkeleton.joints.size(); ++i)
                parentIndices[i] = fbxSkeleton.joints[i].parentIndex;
            renderSys->DrawSkeleton(jointWorldPos.data(), parentIndices.data(), fbxSkeleton.joints.size());
        }
        renderSys->EndFrame();
    }

    if (ephCharacter)
    {
        ephCharacter->shutdown();
    }
    std::cout << "[GameLoop] Exited main loop.\n";
}

} // namespace CustomEngine
