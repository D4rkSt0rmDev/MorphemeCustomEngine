#include "NativeWritheBehaviour.h"
#include <cmath>

namespace CustomEngine
{

NativeWritheBehaviour::NativeWritheBehaviour(NativeBehaviourManager* manager, NativeActiveRagdoll* ragdoll)
    : m_manager(manager), m_ragdoll(ragdoll), m_time(0.0f)
{
}

void NativeWritheBehaviour::Update(float dt)
{
    if (!m_ragdoll || !m_manager)
        return;

    m_time += dt;

    const char* targetBones[] = { "Spine", "Spine1", "LeftArm", "RightArm" };
    float phases[] = { 0.0f, 1.0f, 2.0f, 3.0f };
    
    for (int i = 0; i < 4; ++i)
    {
        const char* boneName = targetBones[i];
        
        auto* bone = m_ragdoll->GetBone(boneName);
        if (!bone || !bone->actor)
            continue;
            
        // Evaluate the ragdoll state (velocity) to modulate the writhe effect
        physx::PxVec3 velocity = bone->actor->getLinearVelocity();
        float speed = velocity.magnitude();
        
        // Slightly decrease writhe amplitude if the bone is moving fast
        float amplitude = 0.15f * (1.0f / (1.0f + speed * 0.1f));
        float phase = phases[i];
        
        // Generate continuous sinusoidal waves for ambient "alive" motion
        float angleX = std::sin(m_time * 1.5f + phase) * amplitude;
        float angleY = std::cos(m_time * 1.2f + phase * 1.2f) * amplitude;
        float angleZ = std::sin(m_time * 2.0f + phase * 0.5f) * amplitude;
        
        physx::PxQuat rotX(angleX, physx::PxVec3(1.0f, 0.0f, 0.0f));
        physx::PxQuat rotY(angleY, physx::PxVec3(0.0f, 1.0f, 0.0f));
        physx::PxQuat rotZ(angleZ, physx::PxVec3(0.0f, 0.0f, 1.0f));
        
        physx::PxQuat targetRot = rotX * rotY * rotZ;
        targetRot.normalize();

        ControlRequest request;
        request.targetLocalRot = targetRot;
        request.stiffness = 2000.0f;
        request.damping = 200.0f;
        request.weight = 0.3f;

        m_manager->SubmitRequest(boneName, request);
    }
}

} // namespace CustomEngine
