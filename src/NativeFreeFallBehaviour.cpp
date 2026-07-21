#include "NativeFreeFallBehaviour.h"
#include <cmath>

namespace CustomEngine
{

NativeFreeFallBehaviour::NativeFreeFallBehaviour(NativeBehaviourManager* manager, NativeActiveRagdoll* ragdoll)
    : m_manager(manager)
    , m_ragdoll(ragdoll)
    , m_phase(0.0f)
{
}

void NativeFreeFallBehaviour::Update(float dt)
{
    if (!m_ragdoll || !m_manager)
        return;

    NativeActiveRagdoll::Bone* hips = m_ragdoll->GetBone("Hips");
    if (!hips || !hips->actor)
    {
        return;
    }

    physx::PxVec3 velocity = hips->actor->getLinearVelocity();
    physx::PxVec3 position = hips->actor->getGlobalPose().p;

    // Check if falling: Hips moving downwards fast and high enough above ground
    if (velocity.y < -2.0f && position.y > 1.5f)
    {
        // Increase phase for windmilling arms and flailing legs
        m_phase += dt * 15.0f;

        float weight = 2.5f;
        float stiffness = 2500.0f;
        float damping = 250.0f;

        // Arm windmilling math
        float armAngleX = std::sin(m_phase) * 3.14159f;
        float armAngleZ = std::cos(m_phase) * 3.14159f;

        physx::PxQuat lArmQuat(armAngleX, physx::PxVec3(1.0f, 0.0f, 0.0f));
        lArmQuat = lArmQuat * physx::PxQuat(armAngleZ, physx::PxVec3(0.0f, 0.0f, 1.0f));

        physx::PxQuat rArmQuat(-armAngleX, physx::PxVec3(1.0f, 0.0f, 0.0f));
        rArmQuat = rArmQuat * physx::PxQuat(-armAngleZ, physx::PxVec3(0.0f, 0.0f, 1.0f));

        ControlRequest reqLeftArm(lArmQuat, stiffness, damping, weight);
        ControlRequest reqRightArm(rArmQuat, stiffness, damping, weight);

        m_manager->SubmitRequest("LeftShoulder", reqLeftArm);
        m_manager->SubmitRequest("LeftArm", reqLeftArm);
        m_manager->SubmitRequest("RightShoulder", reqRightArm);
        m_manager->SubmitRequest("RightArm", reqRightArm);

        // Leg flailing math (out of phase with arms, slower)
        float legAngleX = std::sin(m_phase * 0.7f) * 1.5f;
        float legAngleZ = std::cos(m_phase * 0.7f) * 0.5f;

        physx::PxQuat lLegQuat(legAngleX, physx::PxVec3(1.0f, 0.0f, 0.0f));
        lLegQuat = lLegQuat * physx::PxQuat(legAngleZ, physx::PxVec3(0.0f, 0.0f, 1.0f));

        physx::PxQuat rLegQuat(-legAngleX, physx::PxVec3(1.0f, 0.0f, 0.0f));
        rLegQuat = rLegQuat * physx::PxQuat(-legAngleZ, physx::PxVec3(0.0f, 0.0f, 1.0f));

        ControlRequest reqLeftLeg(lLegQuat, stiffness, damping, weight);
        ControlRequest reqRightLeg(rLegQuat, stiffness, damping, weight);

        m_manager->SubmitRequest("LeftUpLeg", reqLeftLeg);
        m_manager->SubmitRequest("LeftLeg", reqLeftLeg);
        m_manager->SubmitRequest("RightUpLeg", reqRightLeg);
        m_manager->SubmitRequest("RightLeg", reqRightLeg);
    }
    else
    {
        // Reset phase when not falling to ensure fresh start next time
        m_phase = 0.0f;
    }
}

} // namespace CustomEngine
