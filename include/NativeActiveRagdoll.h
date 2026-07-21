#pragma once

#include "PxPhysicsAPI.h"
#include <string>
#include <vector>
#include <unordered_map>
#include <memory>

namespace CustomEngine
{

class NativeActiveRagdoll
{
public:
    struct Bone
    {
        std::string name;
        physx::PxRigidDynamic* actor = nullptr;
        physx::PxD6Joint* parentJoint = nullptr;
        physx::PxTransform bindPose; // Local pose relative to parent
    };

    // Angular limits for the D6 joint that binds a bone to its parent.
    // Twist is rotation about the joint's X axis (for arm bones that is along
    // the limb; for legs it is the forward/back swing), swing1/swing2 are the
    // cone half-angles about Y and Z.
    struct JointLimits
    {
        float twistLower = -physx::PxPi * 0.25f;
        float twistUpper =  physx::PxPi * 0.25f;
        float swing1     =  physx::PxPi * 0.35f;
        float swing2     =  physx::PxPi * 0.35f;
    };

    NativeActiveRagdoll();
    ~NativeActiveRagdoll();

    // Build the Fred humanoid hierarchy
    void BuildFredRig(physx::PxPhysics* physics, physx::PxScene* scene);

    // Drive a joint
    void SetMuscleDrive(const char* jointName, const physx::PxQuat& targetLocalRot, float stiffness, float damping);

    // Getters
    physx::PxTransform GetBoneTransform(const char* boneName) const;
    float GetBoneMass(const char* boneName) const;

    // Get bone by name
    Bone* GetBone(const char* boneName);

    std::vector<Bone*> GetBones();
    std::vector<Bone*> GetFootBones();

private:
    Bone* CreateBone(physx::PxPhysics* physics, physx::PxScene* scene,
                     const std::string& name,
                     Bone* parent,
                     const physx::PxTransform& localPose,
                     const physx::PxGeometry& geom,
                     float mass,
                     const physx::PxTransform& shapeLocalPose = physx::PxTransform(physx::PxIdentity),
                     const JointLimits& limits = JointLimits());

    std::vector<std::unique_ptr<Bone>> m_bones;
    std::unordered_map<std::string, Bone*> m_boneMap;
    
    physx::PxMaterial* m_material = nullptr;
};

} // namespace CustomEngine
