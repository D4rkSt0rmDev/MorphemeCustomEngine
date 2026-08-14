#include "PhysXSystem.h"
#include "epinephrine/core/ContactFeedback.h"
#include <iostream>
#include <malloc.h>

namespace
{

// PhysX memory allocator: 16-byte aligned (required on Win32, where the CRT
// only guarantees 8).
class PxAllocator : public physx::PxAllocatorCallback
{
public:
    void* allocate(size_t size, const char*, const char*, int) override
    {
        return _aligned_malloc(size, 16);
    }
    void deallocate(void* ptr) override { _aligned_free(ptr); }
};

class PxErrorStream : public physx::PxErrorCallback
{
public:
    void reportError(physx::PxErrorCode::Enum code, const char* message,
                     const char* file, int line) override
    {
        std::cerr << "[PhysX error " << (int)code << "] " << file << "(" << line
                  << "): " << message << "\n";
    }
};

PxAllocator    g_pxAllocator;
PxErrorStream  g_pxErrorStream;

const float kSkinWidth = 0.01f;

// Default pass-through filter: everything collides with everything.
// The notify flags make the solver report contacts (with points/impulses) to
// the simulation-event callback; eph::ContactFeedback needs them to feed
// RigPartUserData. eCONTACT_DEFAULT already enables contact solving.
physx::PxFilterFlags FilterShader(
    physx::PxFilterObjectAttributes, physx::PxFilterData filterData0,
    physx::PxFilterObjectAttributes, physx::PxFilterData filterData1,
    physx::PxPairFlags& pairFlags, const void*, physx::PxU32)
{
    // Rig self-collision masks: shapes tagged with the same non-zero group id in word3 suppress
    // collision for pairs flagged in their word2 bitmask (bit index = the other part's word0).
    // Everything untagged (word3 == 0) passes through, as before.
    if (filterData0.word3 != 0 && filterData0.word3 == filterData1.word3)
    {
        if (((filterData0.word2 >> filterData1.word0) & 1) != 0 ||
            ((filterData1.word2 >> filterData0.word0) & 1) != 0)
        {
            return physx::PxFilterFlag::eSUPPRESS;
        }
    }
    pairFlags = physx::PxPairFlag::eCONTACT_DEFAULT
              | physx::PxPairFlag::eNOTIFY_TOUCH_FOUND
              | physx::PxPairFlag::eNOTIFY_TOUCH_PERSISTS
              | physx::PxPairFlag::eNOTIFY_CONTACT_POINTS;
    return physx::PxFilterFlag::eDEFAULT;
}

} // anonymous namespace

namespace CustomEngine
{

PhysXSystem::PhysXSystem()
{
}

PhysXSystem::~PhysXSystem()
{
    Shutdown();
}

bool PhysXSystem::Init()
{
    std::cout << "[PhysXSystem] Initializing...\n";

    m_foundation = PxCreateFoundation(PX_FOUNDATION_VERSION, g_pxAllocator, g_pxErrorStream);
    if (!m_foundation)
    {
        std::cerr << "[PhysXSystem] PxCreateFoundation failed!\n";
        return false;
    }

    // Optional: shows the simulation in the PhysX Visual Debugger if it is running.
    m_pvd = physx::PxCreatePvd(*m_foundation);
    if (m_pvd)
    {
        physx::PxPvdTransport* transport = physx::PxDefaultPvdSocketTransportCreate("127.0.0.1", 5425, 10);
        if (transport)
            m_pvd->connect(*transport, physx::PxPvdInstrumentationFlag::eALL);
    }

    m_physics = PxCreatePhysics(PX_PHYSICS_VERSION, *m_foundation,
                                physx::PxTolerancesScale(), true, m_pvd);
    if (!m_physics)
    {
        std::cerr << "[PhysXSystem] PxCreatePhysics failed!\n";
        return false;
    }

    physx::PxCookingParams cookingParams(m_physics->getTolerancesScale());
    cookingParams.skinWidth = kSkinWidth;
    m_cooking = PxCreateCooking(PX_PHYSICS_VERSION, *m_foundation, cookingParams);
    if (!m_cooking)
    {
        std::cerr << "[PhysXSystem] PxCreateCooking failed!\n";
        return false;
    }

    if (!PxInitExtensions(*m_physics, m_pvd))
    {
        std::cerr << "[PhysXSystem] PxInitExtensions failed!\n";
        return false;
    }

    // Scene ------------------------------------------------------------------
    physx::PxSceneDesc sceneDesc(m_physics->getTolerancesScale());
    sceneDesc.gravity = physx::PxVec3(0.0f, -9.81f, 0.0f);
    m_dispatcher = physx::PxDefaultCpuDispatcherCreate(0);
    sceneDesc.cpuDispatcher = m_dispatcher;
    sceneDesc.filterShader = FilterShader;

    m_scene = m_physics->createScene(sceneDesc);
    if (!m_scene)
    {
        std::cerr << "[PhysXSystem] Failed to create PhysX scene!\n";
        return false;
    }

    // Install the epinephrine contact-feedback callback: routes solver
    // contacts into RigPartUserData for every rig registered with
    // eph::ContactFeedback::registerRig (eph rigs, once the GameLoop builds
    // them; the native ragdoll stack does not use it).
    eph::ContactFeedback::initialise(m_scene, physx::PX_DEFAULT_CLIENT);

    // Ground plane: 2 m thick static box centred just below y=0 --------------
    {
        const float planeWidth = 200.0f;
        const float planeThickness = 2.0f;
        m_groundPlane = CreateObject(
            Shape::Box, false,
            physx::PxVec3(planeWidth, planeThickness, planeWidth),
            physx::PxVec3(0.0f, -planeThickness * 0.5f, 0.0f),
            physx::PxQuat(physx::PxIdentity),
            0.0f);
        if (!m_groundPlane)
        {
            std::cerr << "[PhysXSystem] Failed to create ground plane!\n";
            return false;
        }
    }

    m_isInitialized = true;
    std::cout << "[PhysXSystem] Initialization complete.\n";
    return true;
}

void PhysXSystem::Simulate(float dt)
{
    if (!m_scene || dt < 0.000001f) return;
    const float maxStep = 1.0f / 15.0f;
    if (dt > maxStep) dt = maxStep;
    m_scene->simulate(dt);
    m_scene->fetchResults(true);
}

physx::PxRigidActor* PhysXSystem::CreateObject(
    Shape shape,
    bool dynamic,
    const physx::PxVec3& dims,
    const physx::PxVec3& position,
    const physx::PxQuat& rotation,
    float density)
{
    if (!m_scene) return nullptr;

    physx::PxGeometryType::Enum geomType = physx::PxGeometryType::eBOX;
    physx::PxBoxGeometry boxGeom;
    physx::PxSphereGeometry sphereGeom;
    physx::PxCapsuleGeometry capsuleGeom;
    physx::PxGeometry* geometry = nullptr;

    switch (shape)
    {
    case Shape::Box:
        geomType = physx::PxGeometryType::eBOX;
        boxGeom = physx::PxBoxGeometry(dims.x * 0.5f, dims.y * 0.5f, dims.z * 0.5f);
        geometry = &boxGeom;
        break;
    case Shape::Sphere:
        geomType = physx::PxGeometryType::eSPHERE;
        sphereGeom = physx::PxSphereGeometry(dims.x);
        geometry = &sphereGeom;
        break;
    case Shape::Capsule:
        geomType = physx::PxGeometryType::eCAPSULE;
        capsuleGeom = physx::PxCapsuleGeometry(dims.x, dims.y);
        geometry = &capsuleGeom;
        break;
    }

    const physx::PxTransform globalPose(position, rotation);

    physx::PxRigidActor* actor = nullptr;
    if (dynamic)
    {
        physx::PxRigidDynamic* dyn = m_physics->createRigidDynamic(globalPose);
        dyn->setLinearDamping(0.0f);
        dyn->setAngularDamping(0.05f);
        dyn->setMaxAngularVelocity(60.0f);
        dyn->setSleepThreshold(0.05f);
        actor = dyn;
    }
    else
    {
        actor = m_physics->createRigidStatic(globalPose);
    }
    if (!actor) return nullptr;

    // Capsules are created along X; rotate the shape so they lie along Y.
    physx::PxTransform shapeLocalPose(physx::PxIdentity);
    if (geomType == physx::PxGeometryType::eCAPSULE)
        shapeLocalPose.q = physx::PxQuat(physx::PxHalfPi, physx::PxVec3(0.0f, 1.0f, 0.0f));

    physx::PxMaterial* material = m_physics->createMaterial(0.6f, 0.4f, 0.15f);
    material->setFrictionCombineMode(physx::PxCombineMode::eMULTIPLY);
    material->setRestitutionCombineMode(physx::PxCombineMode::eMULTIPLY);
    m_materials.push_back(material);

    physx::PxShape* pxShape = actor->createShape(*geometry, *material);
    pxShape->setLocalPose(shapeLocalPose);
    pxShape->setContactOffset(dynamic ? kSkinWidth : 0.0001f);
    pxShape->setRestOffset(0.0f);

    if (dynamic)
        physx::PxRigidBodyExt::updateMassAndInertia(*static_cast<physx::PxRigidDynamic*>(actor), density);

    m_scene->addActor(*actor);
    return actor;
}

void PhysXSystem::DestroyObject(physx::PxRigidActor* actor)
{
    if (m_scene && actor)
    {
        m_scene->removeActor(*actor);
        actor->release();
    }
}

void PhysXSystem::Shutdown()
{
    if (!m_foundation) return;

    std::cout << "[PhysXSystem] Shutting down...\n";

    if (m_groundPlane)
    {
        DestroyObject(m_groundPlane);
        m_groundPlane = nullptr;
    }

    if (m_scene)
    {
        eph::ContactFeedback::deinitialise(m_scene);
        m_scene->release();
        m_scene = nullptr;
    }
    if (m_dispatcher)
    {
        m_dispatcher->release();
        m_dispatcher = nullptr;
    }
    while (!m_materials.empty())
    {
        m_materials.back()->release();
        m_materials.pop_back();
    }

    PxCloseExtensions();

    if (m_cooking)
    {
        m_cooking->release();
        m_cooking = nullptr;
    }
    if (m_physics)
    {
        m_physics->release();
        m_physics = nullptr;
    }
    if (m_pvd)
    {
        m_pvd->release();
        m_pvd = nullptr;
    }
    m_foundation->release();
    m_foundation = nullptr;

    m_isInitialized = false;
    std::cout << "[PhysXSystem] Shut down.\n";
}

} // namespace CustomEngine
