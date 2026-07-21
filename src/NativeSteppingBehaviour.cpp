#include "NativeSteppingBehaviour.h"
#include "NativeActiveRagdoll.h"

namespace CustomEngine
{

NativeSteppingBehaviour::NativeSteppingBehaviour(NativeBehaviourManager* manager, NativeActiveRagdoll* ragdoll)
    : m_manager(manager)
    , m_ragdoll(ragdoll)
{
}

NativeSteppingBehaviour::~NativeSteppingBehaviour() = default;

void NativeSteppingBehaviour::Update(float dt)
{
    if (!m_ragdoll || !m_manager)
        return;

    physx::PxVec3 comPos(0.0f);
    physx::PxVec3 comVel(0.0f);
    float totalMass = 0.0f;

    auto bones = m_ragdoll->GetBones();
    for (auto* bone : bones)
    {
        if (bone && bone->actor)
        {
            float mass = bone->actor->getMass();
            physx::PxTransform globalPose = bone->actor->getGlobalPose();
            physx::PxTransform cmLocalPose = bone->actor->getCMassLocalPose();
            physx::PxTransform globalCMPose = globalPose * cmLocalPose;

            comPos += globalCMPose.p * mass;
            comVel += bone->actor->getLinearVelocity() * mass;
            totalMass += mass;
        }
    }

    if (totalMass > 0.0f)
    {
        comPos /= totalMass;
        comVel /= totalMass;
    }

    physx::PxVec3 leftFootPos = m_ragdoll->GetBoneTransform("LeftFoot").p;
    physx::PxVec3 rightFootPos = m_ragdoll->GetBoneTransform("RightFoot").p;

    physx::PxVec3 supportCenter = (leftFootPos + rightFootPos) * 0.5f;

    // Project CoM and Support Center onto horizontal plane
    physx::PxVec3 error = comPos - supportCenter;
    error.y = 0.0f; 

    physx::PxVec3 horizVel = comVel;
    horizVel.y = 0.0f;

    // Basic heuristic: check if predicted CoM after some time exceeds a threshold
    physx::PxVec3 predictedCoM = error + horizVel * 0.5f;
    float distance = predictedCoM.magnitude();

    if (distance > 0.22f || horizVel.magnitude() > 1.8f)
    {
        physx::PxVec3 stepDir = predictedCoM;
        if (stepDir.magnitudeSquared() < 1e-4f)
        {
            stepDir = horizVel;
        }

        if (stepDir.magnitudeSquared() > 1e-4f)
        {
            stepDir.normalize();

            // Legs hang along -Y; rotating them about stepDir x up swings the
            // foot toward stepDir (up x stepDir would swing it the wrong way,
            // away from the fall).
            physx::PxVec3 up(0.0f, 1.0f, 0.0f);
            physx::PxVec3 swingAxis = stepDir.cross(up);

            if (swingAxis.magnitudeSquared() < 1e-4f)
            {
                swingAxis = physx::PxVec3(1.0f, 0.0f, 0.0f);
            }
            else
            {
                swingAxis.normalize();
            }

            // Target rotation for UpLeg to swing toward the fall
            physx::PxQuat swingQuat(0.8f, swingAxis); // ~45 degrees
            ControlRequest stepReq(swingQuat, 3500.0f, 300.0f, 1.5f);

            // Knee hinge is +twist about X (heel toward the pelvis): bend it
            // during the swing so the foot clears the ground.
            physx::PxQuat kneeQuat(1.2f, physx::PxVec3(1.0f, 0.0f, 0.0f));
            ControlRequest kneeReq(kneeQuat, 3000.0f, 250.0f, 1.5f);

            // Choose which leg to step with: pick the one furthest behind the step direction
            float leftDot = (leftFootPos - supportCenter).dot(stepDir);
            float rightDot = (rightFootPos - supportCenter).dot(stepDir);

            if (leftDot < rightDot)
            {
                // Left foot is behind in the direction of the step
                m_manager->SubmitRequest("LeftUpLeg", stepReq);
                m_manager->SubmitRequest("LeftLeg", kneeReq);
            }
            else
            {
                // Right foot is behind
                m_manager->SubmitRequest("RightUpLeg", stepReq);
                m_manager->SubmitRequest("RightLeg", kneeReq);
            }
        }
    }
}

} // namespace CustomEngine
