#include "Level.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <iostream>

#include <PxPhysicsAPI.h>

namespace
{
physx::PxQuat QuatFromEulerDeg(const float e[3])
{
    const float d2r = 3.14159265358979f / 180.0f;
    const physx::PxQuat qx(e[0] * d2r, physx::PxVec3(1, 0, 0));
    const physx::PxQuat qy(e[1] * d2r, physx::PxVec3(0, 1, 0));
    const physx::PxQuat qz(e[2] * d2r, physx::PxVec3(0, 0, 1));
    return qy * qx * qz;
}

const char* ShapeToString(CustomEngine::PhysXSystem::Shape s)
{
    switch (s)
    {
    case CustomEngine::PhysXSystem::Shape::Sphere:  return "sphere";
    case CustomEngine::PhysXSystem::Shape::Capsule: return "capsule";
    default:                                        return "box";
    }
}

CustomEngine::PhysXSystem::Shape ShapeFromString(const std::string& s)
{
    if (s == "sphere")  return CustomEngine::PhysXSystem::Shape::Sphere;
    if (s == "capsule") return CustomEngine::PhysXSystem::Shape::Capsule;
    return CustomEngine::PhysXSystem::Shape::Box;
}
} // anonymous namespace

namespace CustomEngine
{

LevelObject& Level::AddObject(PhysXSystem::Shape shape, bool dynamic)
{
    LevelObject obj;
    char name[64];
    std::snprintf(name, sizeof(name), "%s_%d", ShapeToString(shape), m_nameCounter++);
    obj.name = name;
    obj.shape = shape;
    obj.dynamic = dynamic;
    switch (shape)
    {
    case PhysXSystem::Shape::Box:
        obj.dims[0] = obj.dims[1] = obj.dims[2] = 1.0f;
        break;
    case PhysXSystem::Shape::Sphere:
        obj.dims[0] = 0.5f;
        break;
    case PhysXSystem::Shape::Capsule:
        obj.dims[0] = 0.3f; obj.dims[1] = 0.5f;
        break;
    }
    m_objects.push_back(obj);
    CreateActor(m_objects.back());
    return m_objects.back();
}

void Level::RemoveObject(size_t index)
{
    if (index >= m_objects.size()) return;
    DestroyActor(m_objects[index]);
    m_objects.erase(m_objects.begin() + index);
}

void Level::Clear()
{
    for (auto& obj : m_objects) DestroyActor(obj);
    m_objects.clear();
}

void Level::CreateActor(LevelObject& obj)
{
    const physx::PxQuat rot = QuatFromEulerDeg(obj.eulerDeg);
    // The gizmo scale multiplies the authored base dimensions.
    obj.actor = m_physx->CreateObject(
        obj.shape,
        obj.dynamic,
        physx::PxVec3(obj.dims[0] * obj.scale[0],
                      obj.dims[1] * obj.scale[1],
                      obj.dims[2] * obj.scale[2]),
        physx::PxVec3(obj.position[0], obj.position[1], obj.position[2]),
        rot,
        obj.density);
}

void Level::DestroyActor(LevelObject& obj)
{
    if (obj.actor)
    {
        m_physx->DestroyObject(obj.actor);
        obj.actor = nullptr;
    }
}

void Level::RebuildObject(LevelObject& obj)
{
    DestroyActor(obj);
    CreateActor(obj);
}

void Level::ResetDynamics()
{
    for (auto& obj : m_objects)
    {
        if (obj.dynamic) RebuildObject(obj);
    }
}

bool Level::SaveToFile(const std::string& path) const
{
    std::ofstream out(path.c_str());
    if (!out) return false;

    out << "# Epinephrine level v1\n";
    for (const auto& obj : m_objects)
    {
        out << "object " << ShapeToString(obj.shape)
            << " " << (obj.dynamic ? 1 : 0)
            << " " << obj.position[0] << " " << obj.position[1] << " " << obj.position[2]
            << " " << obj.eulerDeg[0] << " " << obj.eulerDeg[1] << " " << obj.eulerDeg[2]
            << " " << obj.dims[0] << " " << obj.dims[1] << " " << obj.dims[2]
            << " " << obj.density
            << " " << obj.name
            << " " << obj.scale[0] << " " << obj.scale[1] << " " << obj.scale[2] << "\n";
    }
    std::cout << "[Level] Saved " << m_objects.size() << " objects to " << path << "\n";
    return true;
}

bool Level::LoadFromFile(const std::string& path)
{
    std::ifstream in(path.c_str());
    if (!in) return false;

    Clear();
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        std::string tag, shapeStr;
        ss >> tag;
        if (tag != "object") continue;

        LevelObject obj;
        int dyn = 0;
        ss >> shapeStr >> dyn
           >> obj.position[0] >> obj.position[1] >> obj.position[2]
           >> obj.eulerDeg[0] >> obj.eulerDeg[1] >> obj.eulerDeg[2]
           >> obj.dims[0] >> obj.dims[1] >> obj.dims[2]
           >> obj.density >> obj.name;
        obj.shape = ShapeFromString(shapeStr);
        obj.dynamic = dyn != 0;
        if (obj.name.empty()) obj.name = shapeStr;

        // Scale is optional (v2+); older files leave it at the default 1,1,1.
        float s0, s1, s2;
        if (ss >> s0 >> s1 >> s2)
        {
            obj.scale[0] = s0; obj.scale[1] = s1; obj.scale[2] = s2;
        }

        m_objects.push_back(obj);
        CreateActor(m_objects.back());
        ++m_nameCounter;
    }
    std::cout << "[Level] Loaded " << m_objects.size() << " objects from " << path << "\n";
    return true;
}

} // namespace CustomEngine
