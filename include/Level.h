#pragma once

#include <string>
#include <vector>
#include "PhysXSystem.h"

namespace physx { class PxRigidActor; }

namespace CustomEngine
{

// One editable object of the level. The authoritative state lives here;
// the PhysX actor is (re)created from it.
struct LevelObject
{
    std::string          name;
    PhysXSystem::Shape   shape = PhysXSystem::Shape::Box;
    bool                 dynamic = false;
    float                dims[3] = { 1.0f, 1.0f, 1.0f }; // box: full extents / sphere: r / capsule: r, halfHeight
    float                position[3] = { 0.0f, 0.5f, 0.0f };
    float                eulerDeg[3] = { 0.0f, 0.0f, 0.0f }; // XYZ euler, degrees
    float                scale[3] = { 1.0f, 1.0f, 1.0f };    // gizmo scale multiplier on dims
    float                density = 10.0f;
    physx::PxRigidActor* actor = nullptr; // runtime only
};

// Owns the level objects and keeps their PhysX actors in sync.
class Level
{
public:
    explicit Level(PhysXSystem* physx) : m_physx(physx) {}
    ~Level() { Clear(); }

    LevelObject& AddObject(PhysXSystem::Shape shape, bool dynamic);
    void RemoveObject(size_t index);
    void Clear();

    // Destroys and recreates the actor of one object (after editing).
    void RebuildObject(LevelObject& obj);
    // Re-places every dynamic object at its authored transform.
    void ResetDynamics();

    bool SaveToFile(const std::string& path) const;
    bool LoadFromFile(const std::string& path);

    std::vector<LevelObject>& Objects() { return m_objects; }

private:
    void CreateActor(LevelObject& obj);
    void DestroyActor(LevelObject& obj);

    PhysXSystem* m_physx;
    std::vector<LevelObject> m_objects;
    int m_nameCounter = 0;
};

} // namespace CustomEngine
