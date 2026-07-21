#pragma once

#include <string>

namespace physx
{
    class PxRigidBody;
    struct PxRaycastHit;
}

namespace CustomEngine
{

class Level;
class PhysXSystem;
class RenderSystem;

// Dear ImGui level editor panel, with an ImGuizmo gizmo to move/rotate
// objects directly in the 3D viewport.
class LevelEditor
{
public:
    LevelEditor(Level* level, PhysXSystem* physx, RenderSystem* render);

    // Builds the editor UI for this frame (call between Begin/EndFrame).
    void DrawUI(float fps);

    bool IsSimulating() const { return m_simulating; }
    bool ConsumeSingleStep();

private:
    void DrawLevelPanel();
    void DrawObjectInspector();
    void DrawGizmo();

    // Viewport mouse interaction (click-select, shoot, grab & drag).
    void UpdateMouseInteraction();
    bool RaycastScene(const float origin[3], const float dir[3],
                      physx::PxRaycastHit& outHit);
    void HandleMouseSelect(const physx::PxRaycastHit& hit);
    void HandleMouseShoot(const float dir[3], const physx::PxRaycastHit& hit);
    void HandleMouseGrab(const float origin[3], const physx::PxRaycastHit& hit);

    Level*          m_level;
    PhysXSystem*    m_physx;
    RenderSystem*   m_render;

    int   m_selected = -1;      // selected level object
    int   m_gizmoOp = 0;        // 0 = translate, 1 = rotate (ImGuizmo op)
    int   m_mouseMode = 0;      // 0 = select, 1 = shoot, 2 = grab

    // Grab & drag state (spring pulling the body towards the mouse ray).
    physx::PxRigidBody* m_dragBody = nullptr;
    float m_dragLocal[3] = { 0, 0, 0 }; // attach point in body space
    float m_dragDepth = 0.0f;           // distance along the pick ray
    bool  m_simulating = true;
    bool  m_singleStep = false;
    float m_shootImpulse = 80.0f;  // click-to-shoot impulse
    char  m_levelPath[260] = "assets/level.txt";
    std::string m_status;
};

} // namespace CustomEngine
