#include "NativeLookBehaviour.h"
#include "NativeActiveRagdoll.h"
#include <iostream>

using namespace physx;

namespace CustomEngine
{

NativeLookBehaviour::NativeLookBehaviour(NativeBehaviourManager* manager, NativeActiveRagdoll* ragdoll)
    : m_manager(manager)
    , m_ragdoll(ragdoll)
{
}

NativeLookBehaviour::~NativeLookBehaviour()
{
}

void NativeLookBehaviour::Update(float dt)
{
    if (!m_ragdoll || !m_manager)
        return;

    PxVec3 targetPt(0.0f, 1.5f, 5.0f);

    auto computeLookAt = [&](const char* boneName) -> PxQuat {
        NativeActiveRagdoll::Bone* bone = m_ragdoll->GetBone(boneName);
        if (!bone || !bone->actor || !bone->parentJoint) return PxIdentity;

        PxTransform globalPose = bone->actor->getGlobalPose();
        PxVec3 dir = (targetPt - globalPose.p).getNormalized();
        
        PxVec3 up(0.0f, 1.0f, 0.0f);
        PxVec3 right = up.cross(dir);
        if (right.magnitudeSquared() < 1e-6f)
        {
            right = PxVec3(1.0f, 0.0f, 0.0f);
        }
        right.normalize();
        up = dir.cross(right).getNormalized();

        PxMat33 rotMat(right, up, dir);
        PxQuat desiredWorldQ(rotMat);

        PxRigidActor* actor0 = nullptr;
        PxRigidActor* actor1 = nullptr;
        bone->parentJoint->getActors(actor0, actor1);

        PxQuat parentWorldQ = PxIdentity;
        if (actor0)
        {
            parentWorldQ = actor0->getGlobalPose().q;
        }

        return parentWorldQ.getConjugate() * desiredWorldQ;
    };

    PxQuat headTargetLocal = computeLookAt("Head");
    PxQuat spineTargetLocal = computeLookAt("Spine");

    float stiffness = 2000.0f;
    float damping = 200.0f;

    ControlRequest headReq(headTargetLocal, stiffness, damping, 0.8f);
    m_manager->SubmitRequest("Head", headReq);

    ControlRequest spineReq(spineTargetLocal, stiffness, damping, 0.4f);
    m_manager->SubmitRequest("Spine", spineReq);
}

} // namespace CustomEngine
