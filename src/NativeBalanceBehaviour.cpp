#include "NativeBalanceBehaviour.h"
#include "NativeActiveRagdoll.h"

namespace CustomEngine
{

NativeBalanceBehaviour::NativeBalanceBehaviour(NativeBehaviourManager* manager, NativeActiveRagdoll* ragdoll)
    : m_manager(manager)
    , m_ragdoll(ragdoll)
{
}

NativeBalanceBehaviour::~NativeBalanceBehaviour() = default;

void NativeBalanceBehaviour::Update(float dt)
{
    m_balanced = false;
    if (!m_ragdoll || !m_manager)
        return;

    NativeActiveRagdoll::Bone* hips = m_ragdoll->GetBone("Hips");
    NativeActiveRagdoll::Bone* chest = m_ragdoll->GetBone("Spine2");
    if (!hips || !hips->actor)
        return;
    physx::PxRigidDynamic* pelvisActor = hips->actor;
    physx::PxRigidDynamic* chestActor = (chest && chest->actor) ? chest->actor : pelvisActor;

    const physx::PxVec3 up(0.0f, 1.0f, 0.0f);
    const physx::PxTransform pelvisTM = pelvisActor->getGlobalPose();
    const physx::PxVec3 pelvisUp = pelvisTM.q.rotate(up);

    // 1. Center of mass (position + velocity)
    physx::PxVec3 centerOfMass(0.0f);
    physx::PxVec3 comVelocity(0.0f);
    float totalMass = 0.0f;

    for (auto* bone : m_ragdoll->GetBones())
    {
        if (bone && bone->actor)
        {
            const float mass = bone->actor->getMass();
            const physx::PxTransform globalCM =
                bone->actor->getGlobalPose() * bone->actor->getCMassLocalPose();
            centerOfMass += globalCM.p * mass;
            comVelocity += bone->actor->getLinearVelocity() * mass;
            totalMass += mass;
        }
    }
    if (totalMass <= 0.0f)
        return;
    centerOfMass /= totalMass;
    comVelocity /= totalMass;

    // 2. Feet: average position, and which ones are planted (stance feet).
    //    The stance-foot velocity is the ground reference for the damping.
    physx::PxVec3 avgFootPos(0.0f);
    physx::PxVec3 avgStanceVel(0.0f);
    int numFeet = 0;
    int numStance = 0;
    NativeActiveRagdoll::Bone* stanceFeet[4] = {};

    for (auto* foot : m_ragdoll->GetFootBones())
    {
        if (!foot || !foot->actor)
            continue;
        const physx::PxVec3 p = foot->actor->getGlobalPose().p;
        avgFootPos += p;
        numFeet++;
        if (p.y < 0.12f) // near the ground -> treated as planted
        {
            avgStanceVel += foot->actor->getLinearVelocity();
            if (numStance < 4)
                stanceFeet[numStance] = foot;
            numStance++;
        }
    }
    if (numFeet == 0)
        return;
    avgFootPos /= static_cast<float>(numFeet);
    if (numStance > 0)
        avgStanceVel /= static_cast<float>(numStance);

    // 3. State check: balancing only makes sense while roughly upright with
    //    at least one planted foot. Once fallen (pelvis low or tipped past
    //    ~70 degrees) stop fighting and let the body ragdoll naturally.
    const bool uprightEnough = pelvisUp.dot(up) > 0.35f && pelvisTM.p.y > 0.55f;
    if (numStance == 0 || !uprightEnough)
        return;
    m_balanced = true;

    // 4. Predicted ground-plane error (capture-point style) for the
    //    joint-space corrections.
    physx::PxVec3 posError = centerOfMass - avgFootPos;
    posError.y = 0.0f;
    physx::PxVec3 horizVel = comVelocity;
    horizVel.y = 0.0f;
    physx::PxVec3 error = posError + horizVel * 0.25f;

    // 5. Joint-space corrections: lean the torso against the error, swing the
    //    hips back over the feet, and press the planted feet (ankle strategy —
    //    the only place a standing body can push on the world).
    physx::PxQuat spineTarget(physx::PxIdentity);
    physx::PxQuat legTarget(physx::PxIdentity);
    physx::PxQuat ankleTarget(physx::PxIdentity);

    const float mag = error.magnitude();
    if (mag > 1e-3f)
    {
        physx::PxVec3 axis = up.cross(error / mag);
        if (axis.magnitudeSquared() > 1e-6f)
        {
            axis.normalize();
            const float angle = physx::PxMin(mag * leanKp, 0.45f);
            spineTarget = physx::PxQuat(-angle, axis);
            legTarget   = physx::PxQuat(angle * 0.6f, axis);
            // Leaning forward -> toes press down (plantarflex) and lever the
            // body back; leaning back -> toes lift. Clamped inside the ankle
            // joint limit.
            ankleTarget = physx::PxQuat(physx::PxMin(angle * ankleGain, 0.55f), axis);
        }
    }

    ControlRequest spineReq(spineTarget, 3500.0f, 350.0f, 1.0f);
    m_manager->SubmitRequest("Spine", spineReq);
    m_manager->SubmitRequest("Spine1", spineReq);

    ControlRequest legReq(legTarget, 4000.0f, 400.0f, 1.0f);
    m_manager->SubmitRequest("LeftUpLeg", legReq);
    m_manager->SubmitRequest("RightUpLeg", legReq);

    ControlRequest ankleReq(ankleTarget, 4500.0f, 400.0f, 1.0f);
    m_manager->SubmitRequest("LeftFoot", ankleReq);
    m_manager->SubmitRequest("RightFoot", ankleReq);

    // 6. Balance assistant (port of the reference BalanceAssistant implementation):
    //    critically damped springs on the pelvis supplying the ground-
    //    reaction correction that internal joint drives cannot produce.
    if (!externalAssist || assistStiffness <= 0.0f)
        return;

    const float orientationStiffness = assistStiffness * orientationAssistance;
    const float positionStiffness = assistStiffness * positionAssistance;
    const float velocityDamping = 2.0f * assistStiffness * velocityAssistance;

    // 6a. Orientation: spring rotating the pelvis up-vector back to vertical,
    //     torque scaled by the pelvis inertia (x2: neighbouring bodies bend
    //     with it), acceleration-clamped.
    if (orientationStiffness > 0.0f)
    {
        const float strength = orientationStiffness * orientationStiffness;
        const float damping = 2.0f * orientationStiffness;

        const physx::PxVec3 angleError = up.cross(pelvisUp);
        const physx::PxVec3 angVel = pelvisActor->getAngularVelocity();
        physx::PxVec3 angAcc = -angleError * strength - angVel * damping;

        const float angMag = angAcc.magnitude();
        if (angMag > maxAngAccelAssist)
            angAcc *= maxAngAccelAssist / angMag;

        const physx::PxVec3 inertia = pelvisActor->getMassSpaceInertiaTensor();
        pelvisActor->addTorque(angAcc * (2.0f * inertia.magnitude()));
    }

    // 6b. Position + velocity: horizontal spring pulling the CoM back over
    //     the feet, damped against the stance-foot velocity (the ground
    //     reference), then clamped and converted to a force by mass.
    physx::PxVec3 pelvisAcc(0.0f);
    float velDampingFromPosition = 0.0f;
    if (positionStiffness > 0.0f)
    {
        const float strength = positionStiffness * positionStiffness;
        velDampingFromPosition = 2.0f * positionStiffness;

        physx::PxVec3 comRelFeet = centerOfMass - avgFootPos;
        comRelFeet -= up * up.dot(comRelFeet); // flatten
        pelvisAcc -= comRelFeet * strength;
    }
    const physx::PxVec3 velError = comVelocity - avgStanceVel;
    pelvisAcc -= velError * (velDampingFromPosition + velocityDamping);
    pelvisAcc -= up * up.dot(pelvisAcc); // horizontal steering only

    const float linMag = pelvisAcc.magnitude();
    if (linMag > maxLinAccelAssist)
        pelvisAcc *= maxLinAccelAssist / linMag;

    const physx::PxVec3 force = pelvisAcc * pelvisActor->getMass();
    pelvisActor->addForce(force * (1.0f - chestToPelvisRatio));
    chestActor->addForce(force * chestToPelvisRatio);

    // 6c. Counter-force on the stance feet and shins: half the assist force
    //     pushed the opposite way through the legs, so the net external
    //     momentum injected into the character is (mostly) zero and the
    //     correction reads as the body pushing on the ground.
    if (counterForceOnFeet && numStance > 0)
    {
        const float scale = 0.5f / static_cast<float>(numStance);
        for (int i = 0; i < numStance && i < 4; ++i)
        {
            NativeActiveRagdoll::Bone* foot = stanceFeet[i];
            if (!foot || !foot->actor)
                continue;
            foot->actor->addForce(-force * scale);

            // Matching shin: LeftFoot -> LeftLeg, RightFoot -> RightLeg.
            std::string shinName = foot->name;
            const size_t at = shinName.rfind("Foot");
            if (at != std::string::npos)
            {
                shinName.replace(at, 4, "Leg");
                NativeActiveRagdoll::Bone* shin = m_ragdoll->GetBone(shinName.c_str());
                if (shin && shin->actor)
                    shin->actor->addForce(-force * scale);
            }
        }
    }

    (void)dt;
}

} // namespace CustomEngine
