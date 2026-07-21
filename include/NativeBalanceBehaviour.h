#pragma once

#include <PxPhysicsAPI.h>
#include "NativeBehaviourManager.h"

namespace CustomEngine
{

class NativeActiveRagdoll;

class NativeBalanceBehaviour : public INativeBehaviour
{
public:
    explicit NativeBalanceBehaviour(NativeBehaviourManager* manager, NativeActiveRagdoll* ragdoll);
    ~NativeBalanceBehaviour() override;

    void Update(float dt) override;

    // Whether the character is currently upright with feet on the ground
    // (updated every step; false while fallen, so other systems can react).
    bool IsBalanced() const { return m_balanced; }

    // Tuning, exposed in the UI ------------------------------------------
    // Joint-space correction: how hard the torso/hips lean against the
    // center-of-mass error (rad per meter of error).
    float leanKp = 2.0f;
    // Ankle strategy: fraction of the lean angle fed to the ankle joints so
    // the planted feet lever the body back over the support area.
    float ankleGain = 1.2f;

    // Balance assistant, ported from the reference BalanceAssistant implementation:
    // critically damped springs on the pelvis (strength = stiffness^2,
    // damping = 2*stiffness), accelerations clamped and scaled by the pelvis
    // mass/inertia so tuning is rig-independent, force split between pelvis
    // and chest, and an equal counter-force pushed into the stance feet so
    // the assist adds no net momentum (it reads as internal muscle action).
    bool  externalAssist = true;
    float assistStiffness = 10.0f;       // spring frequency, 1/s
    float orientationAssistance = 1.0f;  // scales the keep-upright torque
    float positionAssistance = 1.0f;     // scales the CoM-over-feet spring
    float velocityAssistance = 0.4f;     // extra damping of CoM velocity
    float maxAngAccelAssist = 40.0f;     // rad/s^2 clamp
    float maxLinAccelAssist = 25.0f;     // m/s^2 clamp
    float chestToPelvisRatio = 0.3f;     // share of the force sent to the chest
    bool  counterForceOnFeet = true;     // keep the assist momentum-free

private:
    NativeBehaviourManager* m_manager;
    NativeActiveRagdoll* m_ragdoll;
    bool m_balanced = false;
};

} // namespace CustomEngine
