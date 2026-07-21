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

#include "epinephrine/behaviours/MyNetwork.h"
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
    std::vector<float>& outPositions)
{
    const size_t n = skeleton.joints.size();
    outPositions.assign(n * 3, 0.0f);
    std::vector<float> worldRot(n * 4, 0.0f);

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

            float outWorldRot[4];
            QuatMul(parentRot, localRot, outWorldRot);
            worldRot[i * 4 + 0] = outWorldRot[0]; worldRot[i * 4 + 1] = outWorldRot[1];
            worldRot[i * 4 + 2] = outWorldRot[2]; worldRot[i * 4 + 3] = outWorldRot[3];
        }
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
    std::cout << "[GameLoop] Entering main loop...\n";

    // Character stack selection: the native behaviour stack runs by default; set
    // CE_USE_EPH=1 to run the epinephrine (ported) stack instead.
    const bool useEph = std::getenv("CE_USE_EPH") != nullptr;

    // --- Native stack (default) ---------------------------------------------
    std::unique_ptr<NativeActiveRagdoll> nativeRagdoll;
    std::unique_ptr<NativeBehaviourManager> behaviourManager;
    std::shared_ptr<NativeBalanceBehaviour> balance;
    std::shared_ptr<NativeBraceBehaviour> brace;
    std::shared_ptr<NativeSteppingBehaviour> stepping;
    std::shared_ptr<NativeFreeFallBehaviour> freefall;
    std::shared_ptr<NativeLookBehaviour> look;
    std::shared_ptr<NativeWritheBehaviour> writhe;

    // --- epinephrine stack (CE_USE_EPH=1) -----------------------------------
    std::unique_ptr<EphCharacterSystem> ephCharacter;
    GetUpController getUpController; // procedural get-up, see GetUpController.h

    if (useEph)
    {
        ephCharacter = std::make_unique<EphCharacterSystem>();
        if (!ephCharacter->initialise(physxSys->GetPhysics(), physxSys->GetScene()))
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
    // settles into a plausible heap instead of exploding/NaN-ing. Not wired to eph::/Euphoria -
    // see AnimManRig.h for why this pass stops at a passive rig.
    const bool animManTest = std::getenv("CE_ANIMMAN_TEST") != nullptr;
    std::unique_ptr<eph::RigPhysX> animManRig;
    std::unique_ptr<AnimManRigDef> animManRigDef; // must outlive animManRig - RigPhysX::build() keeps a pointer to it
    if (animManTest)
    {
        const char* animFbxPathEnv = std::getenv("CE_ANIMMAN_FBX");
        const std::string animFbxPath = animFbxPathEnv ? animFbxPathEnv : "E:\\UnrealProjetcs\\MyProject3\\AnimMan.FBX";
        const char* animT3dPathEnv = std::getenv("CE_ANIMMAN_T3D");
        const std::string animT3dPath = animT3dPathEnv ? animT3dPathEnv : "E:\\UnrealProjetcs\\AnimMan_PhysicsAsset.T3D";

        Skeleton animSkeleton;
        std::vector<AnimationClip> animClipsUnused;
        std::string animFbxError;
        T3DPhysicsAsset animPhysicsAsset;
        std::string animT3dError;

        const bool fbxOk = ImportFbx(animFbxPath.c_str(), animSkeleton, animClipsUnused, animFbxError);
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
                    // RigPhysX::build() applies the same flat linear/angular damping
                    // (kLinearDamping=0.1, kAngularDamping=0.2 in RigPhysX.cpp) to every rig it
                    // builds regardless of source, which doesn't reflect this character: the .t3d
                    // specifies AngularDamping=50-100 per body (not currently imported into
                    // T3DBody/AnimManRigDef - see T3DPhysicsAsset.h). Verified (with drives
                    // already zeroed above) that the mismatch is what caused the rig to settle at
                    // a stable height almost immediately but then keep slowly sliding/rotating in
                    // a large, slow circle for well over 15s instead of coming to rest: PhysX's
                    // default-scale angular damping is nowhere near enough to arrest whatever
                    // spin the fall imparted. Applying the .t3d's typical magnitude directly here
                    // (rather than plumbing per-body values through the importer, out of scope
                    // for this pass) fixes it.
                    for (uint32_t i = 0; i < animManRig->getNumParts(); ++i)
                    {
                        if (physx::PxRigidDynamic* actor = animManRig->getPartPhysX(i)->getActor())
                        {
                            actor->setAngularDamping(75.0f);
                            actor->setLinearDamping(0.5f);
                        }
                    }
                    std::cout << "[AnimManRig] spawned OK\n";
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
            }
            ImGui::SliderFloat("AmplitudBrazos", &writheParams.armsAmplitudeScale[0], 0.0f, 2.0f);
            writheParams.armsAmplitudeScale[1] = writheParams.armsAmplitudeScale[0];
            ImGui::SliderFloat("AmplitudPiernas", &writheParams.legsAmplitudeScale[0], 0.0f, 2.0f);
            writheParams.legsAmplitudeScale[1] = writheParams.legsAmplitudeScale[0];
            ImGui::SliderFloat("AmplitudTorso", &writheParams.spinesAmplitudeScale[0], 0.0f, 2.0f);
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
                        ? ephCharacter->getPartActorByName("Spine2")
                        : (nativeRagdoll->GetBone("Spine2") ? nativeRagdoll->GetBone("Spine2")->actor : nullptr);
                    if (chest)
                    {
                        if (simStep == 300) // t=5s: diagonal shove
                            chest->addForce(physx::PxVec3(1.2f, 0.0f, 0.8f) * pushScale,
                                            physx::PxForceMode::eVELOCITY_CHANGE);
                        if (simStep == 600) // t=10s: harder frontal shove
                            chest->addForce(physx::PxVec3(0.0f, 0.0f, -1.8f) * pushScale,
                                            physx::PxForceMode::eVELOCITY_CHANGE);
                    }
                    if (getUpTest && useEph && simStep == 120) // t=2s: knock the character flat
                    {
                        for (const char* partName : { "Hips", "Spine", "Spine1", "Spine2" })
                        {
                            if (physx::PxRigidDynamic* part = ephCharacter->getPartActorByName(partName))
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
                        for (const char* partName : { "Hips", "Spine", "Spine1", "Spine2" })
                        {
                            if (physx::PxRigidDynamic* part = ephCharacter->getPartActorByName(partName))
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
                          "legLGround=%.2f legRGround=%.2f\n",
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
                          (double)net->legs[1].feedOut.endOnGroundAmount);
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
                    if (hazardTest && debugEph && useEph && simStep >= 115 && simStep <= 160)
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
                        physx::PxRigidDynamic* hipsA = ephCharacter->getPartActorByName("Hips");
                        physx::PxRigidDynamic* footL = ephCharacter->getPartActorByName("LeftFoot");
                        physx::PxRigidDynamic* footR = ephCharacter->getPartActorByName("RightFoot");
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
                          (double)rig->getJoint(12)->getStrength(),
                          (double)rig->getJoint(13)->getStrength(),
                          (double)rig->getJoint(14)->getStrength(),
                          (double)rig->getJoint(12)->getDamping(),
                          (double)rig->getJoint(13)->getDamping(),
                          (double)rig->getJoint(14)->getDamping(),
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
