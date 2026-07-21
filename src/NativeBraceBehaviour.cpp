#include "NativeBraceBehaviour.h"
#include <PxPhysicsAPI.h>

namespace CustomEngine
{

NativeBraceBehaviour::NativeBraceBehaviour(NativeActiveRagdoll* ragdoll, NativeBehaviourManager* manager)
    : m_ragdoll(ragdoll), m_manager(manager)
{
}

void NativeBraceBehaviour::Update(float dt)
{
    if (!m_ragdoll || !m_manager)
        return;

    NativeActiveRagdoll::Bone* head = m_ragdoll->GetBone("Head");
    if (head && head->actor)
    {
        physx::PxVec3 velocity = head->actor->getLinearVelocity();
        if (velocity.magnitude() > 2.5f)
        {
            // Arms reach out in front of the body: the arm bones lie along
            // +/-X (T-pose), so swinging them forward (+Z) is a rotation
            // about Y — mirrored per side. A slight elbow bend keeps the
            // hands leading the impact.
            const physx::PxVec3 up(0.0f, 1.0f, 0.0f);

            ControlRequest lArmReq(physx::PxQuat(-1.2f, up), 5000.0f, 400.0f, 2.0f);
            ControlRequest rArmReq(physx::PxQuat( 1.2f, up), 5000.0f, 400.0f, 2.0f);
            m_manager->SubmitRequest("LeftArm", lArmReq);
            m_manager->SubmitRequest("RightArm", rArmReq);

            ControlRequest lElbowReq(physx::PxQuat(-0.5f, up), 4000.0f, 300.0f, 2.0f);
            ControlRequest rElbowReq(physx::PxQuat( 0.5f, up), 4000.0f, 300.0f, 2.0f);
            m_manager->SubmitRequest("LeftForeArm", lElbowReq);
            m_manager->SubmitRequest("RightForeArm", rElbowReq);
        }
    }
}

} // namespace CustomEngine
