#include "NativeActiveRagdoll.h"
#include <iostream>

using namespace physx;

namespace CustomEngine
{

NativeActiveRagdoll::NativeActiveRagdoll()
{
}

NativeActiveRagdoll::~NativeActiveRagdoll()
{
    // Clean up joints first
    for(auto& bone : m_bones)
    {
        if (bone->parentJoint)
        {
            bone->parentJoint->release();
            bone->parentJoint = nullptr;
        }
    }
    // Clean up actors
    for(auto& bone : m_bones)
    {
        if (bone->actor)
        {
            bone->actor->release();
            bone->actor = nullptr;
        }
    }
    if (m_material)
    {
        m_material->release();
        m_material = nullptr;
    }
}

NativeActiveRagdoll::Bone* NativeActiveRagdoll::CreateBone(PxPhysics* physics, PxScene* scene,
                                                           const std::string& name,
                                                           Bone* parent,
                                                           const PxTransform& localPose,
                                                           const PxGeometry& geom,
                                                           float mass,
                                                           const PxTransform& shapeLocalPose,
                                                           const JointLimits& limits)
{
    auto bone = std::make_unique<Bone>();
    bone->name = name;
    bone->bindPose = localPose;

    PxTransform globalPose = localPose;
    if (parent && parent->actor)
    {
        globalPose = parent->actor->getGlobalPose() * localPose;
    }

    PxRigidDynamic* actor = physics->createRigidDynamic(globalPose);

    PxShape* shape = physics->createShape(geom, *m_material);
    // The bone's origin sits at its joint pivot; the shape is offset (and, for
    // capsules, rotated — they default to lying along local X) so the volume
    // spans from this joint toward the child joint instead of being centered
    // on the pivot and overlapping the neighbouring bones.
    shape->setLocalPose(shapeLocalPose);
    actor->attachShape(*shape);
    shape->release();

    PxRigidBodyExt::updateMassAndInertia(*actor, mass);

    // Slight damping for active ragdoll stability; extra solver iterations and
    // a depenetration cap keep the many-jointed chain from exploding under the
    // strong muscle drives.
    actor->setLinearDamping(0.1f);
    actor->setAngularDamping(0.2f);
    actor->setSolverIterationCounts(16, 8);
    actor->setMaxDepenetrationVelocity(3.0f);

    scene->addActor(*actor);
    bone->actor = actor;

    if (parent && parent->actor)
    {
        // PxD6JointCreate(physics, actor0, localFrame0, actor1, localFrame1)
        PxD6Joint* joint = PxD6JointCreate(*physics, parent->actor, localPose, actor, PxTransform(PxIdentity));

        // Lock linear motion
        joint->setMotion(PxD6Axis::eX, PxD6Motion::eLOCKED);
        joint->setMotion(PxD6Axis::eY, PxD6Motion::eLOCKED);
        joint->setMotion(PxD6Axis::eZ, PxD6Motion::eLOCKED);

        // Limited angular motion: muscle drives still work through the limits,
        // but the limbs can no longer fold into impossible poses (legs inside
        // the torso, arms wrapping backwards). Ranges are anatomical, per joint.
        joint->setMotion(PxD6Axis::eTWIST, PxD6Motion::eLIMITED);
        joint->setMotion(PxD6Axis::eSWING1, PxD6Motion::eLIMITED);
        joint->setMotion(PxD6Axis::eSWING2, PxD6Motion::eLIMITED);
        joint->setTwistLimit(PxJointAngularLimitPair(limits.twistLower, limits.twistUpper));
        joint->setSwingLimit(PxJointLimitCone(limits.swing1, limits.swing2));

        // Projection snaps the child back if the solver lets the joint drift
        // apart under load (visible as "detached" limbs).
        joint->setConstraintFlag(PxConstraintFlag::ePROJECTION, true);
        joint->setProjectionLinearTolerance(0.02f);
        joint->setProjectionAngularTolerance(PxPi * 0.5f);

        bone->parentJoint = joint;
    }
    
    Bone* ptr = bone.get();
    m_boneMap[name] = ptr;
    m_bones.push_back(std::move(bone));
    
    return ptr;
}

void NativeActiveRagdoll::BuildFredRig(PxPhysics* physics, PxScene* scene)
{
    if (!physics || !scene)
    {
        std::cerr << "NativeActiveRagdoll::BuildFredRig FATAL ERROR: physics or scene is null!\n";
        return;
    }

    if (!m_material)
    {
        // High friction so the planted feet can lever the body (ankle
        // strategy); near-zero restitution so landings don't bounce.
        m_material = physics->createMaterial(0.9f, 0.85f, 0.05f);
    }
    
    // Hierarchy: Hips -> Spines -> Head, Arms (with clavicles), Legs.
    //
    // Proportions follow a ~1.7 m human: legs 0.84 m (thigh 0.42 + shin 0.42),
    // arm 0.54 m (upper 0.28 + forearm 0.26), chest wider than the waist.
    // Each bone's actor origin sits at its joint pivot, so every shape is
    // offset to span from that pivot toward the child joint. Capsule sizes are
    // chosen so total length (halfHeight*2 + radius*2) matches the distance to
    // the child joint — otherwise the volumes overlap at every joint and the
    // solver blows the rig apart on the first step.

    // Capsules default to lying along local X; leg bones extend along -Y, so
    // their capsules take a 90-degree rotation around Z to stand vertically.
    const PxQuat legCapsuleRot(PxHalfPi, PxVec3(0.0f, 0.0f, 1.0f));

    // Anatomical joint limits. For arm bones (built along +/-X) twist is the
    // rotation along the limb; for leg bones (built along -Y) twist(X) is the
    // forward/back swing, which lets knees/hips use asymmetric ranges.
    const JointLimits spineLim   { -0.30f, 0.30f, 0.30f, 0.30f };
    const JointLimits neckLim    { -0.70f, 0.70f, 0.60f, 0.60f };
    const JointLimits clavLim    { -0.15f, 0.15f, 0.30f, 0.30f };
    const JointLimits shoulderLim{ -0.90f, 0.90f, 1.50f, 1.50f };
    const JointLimits elbowLim   { -0.50f, 0.50f, 1.90f, 0.15f }; // near-hinge about Y
    const JointLimits wristLim   { -0.40f, 0.40f, 0.50f, 0.50f };
    const JointLimits hipLim     { -1.60f, 0.50f, 0.60f, 0.70f }; // flexes far forward, little back
    const JointLimits kneeLim    { -0.05f, 2.20f, 0.15f, 0.10f }; // hinge: heel toward the pelvis only
    const JointLimits ankleLim   { -0.60f, 0.60f, 0.30f, 0.30f };

    // Pelvis (root: box centered on the hips origin)
    PxTransform hipsPose(PxVec3(0.0f, 1.0f, 0.0f), PxQuat(PxIdentity));
    Bone* hips = CreateBone(physics, scene, "Hips", nullptr, hipsPose, PxBoxGeometry(0.13f, 0.08f, 0.09f), 12.0f);

    // Spine chain: waist -> ribcage, boxes widening toward the chest.
    PxTransform spinePose(PxVec3(0.0f, 0.10f, 0.0f), PxQuat(PxIdentity));
    Bone* spine = CreateBone(physics, scene, "Spine", hips, spinePose,
                             PxBoxGeometry(0.11f, 0.06f, 0.08f), 6.0f,
                             PxTransform(PxVec3(0.0f, 0.06f, 0.0f)), spineLim);

    PxTransform spine1Pose(PxVec3(0.0f, 0.12f, 0.0f), PxQuat(PxIdentity));
    Bone* spine1 = CreateBone(physics, scene, "Spine1", spine, spine1Pose,
                              PxBoxGeometry(0.115f, 0.06f, 0.085f), 6.0f,
                              PxTransform(PxVec3(0.0f, 0.06f, 0.0f)), spineLim);

    PxTransform spine2Pose(PxVec3(0.0f, 0.12f, 0.0f), PxQuat(PxIdentity));
    Bone* spine2 = CreateBone(physics, scene, "Spine2", spine1, spine2Pose,
                              PxBoxGeometry(0.13f, 0.07f, 0.09f), 8.0f,
                              PxTransform(PxVec3(0.0f, 0.07f, 0.0f)), spineLim);

    // Head (sphere raised above the neck joint)
    PxTransform headPose(PxVec3(0.0f, 0.14f, 0.0f), PxQuat(PxIdentity));
    CreateBone(physics, scene, "Head", spine2, headPose, PxSphereGeometry(0.105f), 4.5f,
               PxTransform(PxVec3(0.0f, 0.10f, 0.0f)), neckLim);

    // Arms: built in T-pose along +/-X (clavicle 0.10, upper arm 0.28,
    // forearm 0.26, flat hand boxes).

    // Left Arm
    PxTransform lShoulderPose(PxVec3(0.12f, 0.10f, 0.0f), PxQuat(PxIdentity));
    Bone* lShoulder = CreateBone(physics, scene, "LeftShoulder", spine2, lShoulderPose,
                                 PxBoxGeometry(0.05f, 0.035f, 0.035f), 1.5f,
                                 PxTransform(PxVec3(0.05f, 0.0f, 0.0f)), clavLim);

    PxTransform lArmPose(PxVec3(0.10f, 0.0f, 0.0f), PxQuat(PxIdentity));
    Bone* lArm = CreateBone(physics, scene, "LeftArm", lShoulder, lArmPose,
                            PxCapsuleGeometry(0.045f, 0.095f), 2.0f,
                            PxTransform(PxVec3(0.14f, 0.0f, 0.0f)), shoulderLim);

    PxTransform lForeArmPose(PxVec3(0.28f, 0.0f, 0.0f), PxQuat(PxIdentity));
    Bone* lForeArm = CreateBone(physics, scene, "LeftForeArm", lArm, lForeArmPose,
                                PxCapsuleGeometry(0.04f, 0.09f), 1.5f,
                                PxTransform(PxVec3(0.13f, 0.0f, 0.0f)), elbowLim);

    PxTransform lHandPose(PxVec3(0.26f, 0.0f, 0.0f), PxQuat(PxIdentity));
    CreateBone(physics, scene, "LeftHand", lForeArm, lHandPose,
               PxBoxGeometry(0.05f, 0.015f, 0.04f), 0.6f,
               PxTransform(PxVec3(0.05f, 0.0f, 0.0f)), wristLim);

    // Right Arm
    PxTransform rShoulderPose(PxVec3(-0.12f, 0.10f, 0.0f), PxQuat(PxIdentity));
    Bone* rShoulder = CreateBone(physics, scene, "RightShoulder", spine2, rShoulderPose,
                                 PxBoxGeometry(0.05f, 0.035f, 0.035f), 1.5f,
                                 PxTransform(PxVec3(-0.05f, 0.0f, 0.0f)), clavLim);

    PxTransform rArmPose(PxVec3(-0.10f, 0.0f, 0.0f), PxQuat(PxIdentity));
    Bone* rArm = CreateBone(physics, scene, "RightArm", rShoulder, rArmPose,
                            PxCapsuleGeometry(0.045f, 0.095f), 2.0f,
                            PxTransform(PxVec3(-0.14f, 0.0f, 0.0f)), shoulderLim);

    PxTransform rForeArmPose(PxVec3(-0.28f, 0.0f, 0.0f), PxQuat(PxIdentity));
    Bone* rForeArm = CreateBone(physics, scene, "RightForeArm", rArm, rForeArmPose,
                                PxCapsuleGeometry(0.04f, 0.09f), 1.5f,
                                PxTransform(PxVec3(-0.13f, 0.0f, 0.0f)), elbowLim);

    PxTransform rHandPose(PxVec3(-0.26f, 0.0f, 0.0f), PxQuat(PxIdentity));
    CreateBone(physics, scene, "RightHand", rForeArm, rHandPose,
               PxBoxGeometry(0.05f, 0.015f, 0.04f), 0.6f,
               PxTransform(PxVec3(-0.05f, 0.0f, 0.0f)), wristLim);

    // Legs: hip joints at +/-0.09 on the pelvis, thigh and shin 0.42 each,
    // vertical capsules spanning joint to joint, feet pointing forward (+Z).
    const PxTransform upLegShape(PxVec3(0.0f, -0.21f, 0.0f), legCapsuleRot);
    const PxTransform shinShape(PxVec3(0.0f, -0.21f, 0.0f), legCapsuleRot);
    const PxTransform footShape(PxVec3(0.0f, -0.02f, 0.05f));

    // Left Leg
    PxTransform lUpLegPose(PxVec3(0.09f, -0.06f, 0.0f), PxQuat(PxIdentity));
    Bone* lUpLeg = CreateBone(physics, scene, "LeftUpLeg", hips, lUpLegPose,
                              PxCapsuleGeometry(0.065f, 0.145f), 7.0f, upLegShape, hipLim);

    PxTransform lLegPose(PxVec3(0.0f, -0.42f, 0.0f), PxQuat(PxIdentity));
    Bone* lLeg = CreateBone(physics, scene, "LeftLeg", lUpLeg, lLegPose,
                            PxCapsuleGeometry(0.05f, 0.16f), 3.5f, shinShape, kneeLim);

    PxTransform lFootPose(PxVec3(0.0f, -0.42f, 0.0f), PxQuat(PxIdentity));
    CreateBone(physics, scene, "LeftFoot", lLeg, lFootPose,
               PxBoxGeometry(0.05f, 0.025f, 0.11f), 1.0f, footShape, ankleLim);

    // Right Leg
    PxTransform rUpLegPose(PxVec3(-0.09f, -0.06f, 0.0f), PxQuat(PxIdentity));
    Bone* rUpLeg = CreateBone(physics, scene, "RightUpLeg", hips, rUpLegPose,
                              PxCapsuleGeometry(0.065f, 0.145f), 7.0f, upLegShape, hipLim);

    PxTransform rLegPose(PxVec3(0.0f, -0.42f, 0.0f), PxQuat(PxIdentity));
    Bone* rLeg = CreateBone(physics, scene, "RightLeg", rUpLeg, rLegPose,
                            PxCapsuleGeometry(0.05f, 0.16f), 3.5f, shinShape, kneeLim);

    PxTransform rFootPose(PxVec3(0.0f, -0.42f, 0.0f), PxQuat(PxIdentity));
    CreateBone(physics, scene, "RightFoot", rLeg, rFootPose,
               PxBoxGeometry(0.05f, 0.025f, 0.11f), 1.0f, footShape, ankleLim);

    std::cout << "[NativeActiveRagdoll] Rig built: " << m_bones.size() << " bones\n";
}

void NativeActiveRagdoll::SetMuscleDrive(const char* jointName, const PxQuat& targetLocalRot, float stiffness, float damping)
{
    Bone* bone = GetBone(jointName);
    if (bone && bone->parentJoint)
    {
        PxD6Joint* joint = bone->parentJoint;
        
        // Create an acceleration drive (isAcceleration = true)
        PxD6JointDrive drive(stiffness, damping, PX_MAX_F32, true);
        joint->setDrive(PxD6Drive::eSLERP, drive);
        
        joint->setDrivePosition(PxTransform(PxVec3(0.0f), targetLocalRot));
    }
}

PxTransform NativeActiveRagdoll::GetBoneTransform(const char* boneName) const
{
    auto it = m_boneMap.find(boneName);
    if (it != m_boneMap.end() && it->second->actor)
    {
        return it->second->actor->getGlobalPose();
    }
    return PxTransform(PxIdentity);
}

float NativeActiveRagdoll::GetBoneMass(const char* boneName) const
{
    auto it = m_boneMap.find(boneName);
    if (it != m_boneMap.end() && it->second->actor)
    {
        return it->second->actor->getMass();
    }
    return 0.0f;
}

NativeActiveRagdoll::Bone* NativeActiveRagdoll::GetBone(const char* boneName)
{
    auto it = m_boneMap.find(boneName);
    if (it != m_boneMap.end())
    {
        return it->second;
    }
    return nullptr;
}

std::vector<NativeActiveRagdoll::Bone*> NativeActiveRagdoll::GetBones()
{
    std::vector<Bone*> bones;
    bones.reserve(m_bones.size());
    for (auto& b : m_bones)
    {
        bones.push_back(b.get());
    }
    return bones;
}

std::vector<NativeActiveRagdoll::Bone*> NativeActiveRagdoll::GetFootBones()
{
    std::vector<Bone*> feet;
    if (auto leftFoot = GetBone("LeftFoot")) feet.push_back(leftFoot);
    if (auto rightFoot = GetBone("RightFoot")) feet.push_back(rightFoot);
    return feet;
}

} // namespace CustomEngine
