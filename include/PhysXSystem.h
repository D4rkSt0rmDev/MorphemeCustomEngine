#pragma once

#include <vector>

#include "PxPhysicsAPI.h"

namespace CustomEngine
{

// Owns the PhysX foundation/SDK, the scene and the ground plane, and provides
// helpers to create/destroy level geometry.
class PhysXSystem
{
public:
    enum class Shape { Box, Sphere, Capsule };

    PhysXSystem();
    ~PhysXSystem();

    bool Init();
    void Shutdown();

    void Simulate(float dt);

    // dims: Box = full extents, Sphere = (radius,-,-), Capsule = (radius, halfHeight,-)
    physx::PxRigidActor* CreateObject(
        Shape shape,
        bool dynamic,
        const physx::PxVec3& dims,
        const physx::PxVec3& position,
        const physx::PxQuat& rotation,
        float density);
    void DestroyObject(physx::PxRigidActor* actor);

    physx::PxScene* GetScene() const { return m_scene; }
    physx::PxPhysics* GetPhysics() const { return m_physics; }

private:
    physx::PxFoundation*           m_foundation = nullptr;
    physx::PxPhysics*              m_physics = nullptr;
    physx::PxCooking*              m_cooking = nullptr;
    physx::PxPvd*                  m_pvd = nullptr;
    physx::PxScene*                m_scene = nullptr;
    physx::PxDefaultCpuDispatcher* m_dispatcher = nullptr;
    physx::PxRigidActor*           m_groundPlane = nullptr;
    std::vector<physx::PxMaterial*> m_materials;
    bool m_isInitialized = false;
};

} // namespace CustomEngine
