#include "LevelEditor.h"
#include "Level.h"
#include "PhysXSystem.h"
#include "RenderSystem.h"

#include "imgui.h"
#include "ImGuizmo.h"

#include <PxPhysicsAPI.h>
#include <extensions/PxRigidBodyExt.h>

#include <cmath>

namespace CustomEngine
{

LevelEditor::LevelEditor(Level* level, PhysXSystem* physx, RenderSystem* render)
    : m_level(level), m_physx(physx), m_render(render)
{
}

bool LevelEditor::ConsumeSingleStep()
{
    const bool step = m_singleStep;
    m_singleStep = false;
    return step;
}

void LevelEditor::DrawUI(float fps)
{
    ImGuizmo::BeginFrame();

    ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(360, 680), ImGuiCond_FirstUseEver);
    ImGui::Begin("Level Editor");

    ImGui::Text("FPS: %.1f", fps);
    ImGui::TextDisabled("Camera: WASD+QE move, right-click look, Shift sprint");
    ImGui::Separator();

    // Simulation controls -------------------------------------------------
    if (ImGui::Button(m_simulating ? "Pause simulation" : "Resume simulation"))
        m_simulating = !m_simulating;
    ImGui::SameLine();
    if (ImGui::Button("Step"))
        m_singleStep = true;
    ImGui::SameLine();
    if (ImGui::Button("Reset dynamics"))
    {
        m_dragBody = nullptr; // actors are recreated
        m_level->ResetDynamics();
    }

    // Gizmo mode ----------------------------------------------------------
    ImGui::Text("Gizmo:");
    ImGui::SameLine();
    ImGui::RadioButton("Move", &m_gizmoOp, 0);
    ImGui::SameLine();
    ImGui::RadioButton("Rotate", &m_gizmoOp, 1);
    ImGui::SameLine();
    ImGui::RadioButton("Scale", &m_gizmoOp, 2);

    // Mouse mode ------------------------------------------------------------
    ImGui::Text("Mouse:");
    ImGui::SameLine();
    ImGui::RadioButton("Select", &m_mouseMode, 0);
    ImGui::SameLine();
    ImGui::RadioButton("Shoot", &m_mouseMode, 1);
    ImGui::SameLine();
    ImGui::RadioButton("Grab", &m_mouseMode, 2);

    if (m_mouseMode == 1)
        ImGui::SliderFloat("Shoot force", &m_shootImpulse, 5.0f, 400.0f);

    bool showCtrl = m_render->GetShowControlActors();
    if (ImGui::Checkbox("Show kinematic actors (debug)", &showCtrl))
        m_render->SetShowControlActors(showCtrl);

    ImGui::Separator();
    DrawLevelPanel();
    ImGui::Separator();
    DrawObjectInspector();

    if (!m_status.empty())
    {
        ImGui::Separator();
        ImGui::TextWrapped("%s", m_status.c_str());
    }
    ImGui::End();

    DrawGizmo();
    UpdateMouseInteraction();
}

void LevelEditor::UpdateMouseInteraction()
{
    ImGuiIO& io = ImGui::GetIO();

    float origin[3], dir[3];
    m_render->GetMouseRay(origin, dir);

    // Ongoing drag: keep pulling the grabbed body towards the mouse ray.
    if (m_dragBody)
    {
        if (m_mouseMode != 2 || !ImGui::IsMouseDown(ImGuiMouseButton_Left) ||
            !m_dragBody->getScene())
        {
            m_dragBody = nullptr;
        }
        else
        {
            const physx::PxTransform pose = m_dragBody->getGlobalPose();
            const physx::PxVec3 attach = pose.transform(
                physx::PxVec3(m_dragLocal[0], m_dragLocal[1], m_dragLocal[2]));
            const physx::PxVec3 target(
                origin[0] + dir[0] * m_dragDepth,
                origin[1] + dir[1] * m_dragDepth,
                origin[2] + dir[2] * m_dragDepth);

            const physx::PxVec3 velocity =
                physx::PxRigidBodyExt::getVelocityAtPos(*m_dragBody, attach);
            float mass = m_dragBody->getMass();
            if (mass <= 0.0f) mass = 1.0f;

            // Damped spring; forces scaled by mass so light and heavy parts
            // feel the same.
            physx::PxVec3 force = ((target - attach) * 300.0f - velocity * 30.0f) * mass;
            const float maxForce = mass * 2500.0f;
            if (force.magnitude() > maxForce)
                force = force.getNormalized() * maxForce;
            physx::PxRigidBodyExt::addForceAtPos(*m_dragBody, force, attach);
            return;
        }
    }

    // New interactions only when the mouse is free (not on UI / gizmo).
    if (io.WantCaptureMouse || ImGuizmo::IsUsing() || ImGuizmo::IsOver())
        return;

    const bool clicked = ImGui::IsMouseClicked(ImGuiMouseButton_Left);
    // Grab keeps retrying while held.
    const bool grabWanted =
        (m_mouseMode == 2) && ImGui::IsMouseDown(ImGuiMouseButton_Left) && !m_dragBody;
    if (!clicked && !grabWanted)
        return;

    physx::PxRaycastHit hit;
    if (!RaycastScene(origin, dir, hit))
        return;

    switch (m_mouseMode)
    {
    case 0: if (clicked) HandleMouseSelect(hit); break;
    case 1: if (clicked) HandleMouseShoot(dir, hit); break;
    case 2: HandleMouseGrab(origin, hit); break;
    }
}

bool LevelEditor::RaycastScene(const float origin[3], const float dir[3],
                               physx::PxRaycastHit& outHit)
{
    physx::PxScene* scene = m_physx->GetScene();
    if (!scene) return false;

    physx::PxRaycastBuffer hit;
    if (!scene->raycast(physx::PxVec3(origin[0], origin[1], origin[2]),
                        physx::PxVec3(dir[0], dir[1], dir[2]), 500.0f, hit) || !hit.hasBlock)
        return false;
    outHit = hit.block;
    return true;
}

void LevelEditor::HandleMouseSelect(const physx::PxRaycastHit& hit)
{
    auto& objects = m_level->Objects();
    for (int i = 0; i < (int)objects.size(); ++i)
    {
        if (objects[i].actor == hit.actor)
        {
            m_selected = i;
            m_status = "Selected: " + objects[i].name;
            return;
        }
    }
    m_selected = -1; // clicked ground/empty: deselect
}

void LevelEditor::HandleMouseShoot(const float dir[3], const physx::PxRaycastHit& hit)
{
    physx::PxRigidBody* body = hit.actor ? hit.actor->is<physx::PxRigidBody>() : nullptr;
    if (body && body->getScene())
    {
        physx::PxRigidBodyExt::addForceAtPos(
            *body,
            physx::PxVec3(dir[0], dir[1], dir[2]) * m_shootImpulse,
            hit.position,
            physx::PxForceMode::eIMPULSE);
        m_status = "Shot";
    }
}

void LevelEditor::HandleMouseGrab(const float origin[3], const physx::PxRaycastHit& hit)
{
    physx::PxRigidBody* body = hit.actor ? hit.actor->is<physx::PxRigidBody>() : nullptr;
    if (!body || !body->getScene()) return;

    const physx::PxTransform pose = body->getGlobalPose();
    const physx::PxVec3 local = pose.transformInv(hit.position);
    m_dragBody = body;
    m_dragLocal[0] = local.x;
    m_dragLocal[1] = local.y;
    m_dragLocal[2] = local.z;
    const physx::PxVec3 o(origin[0], origin[1], origin[2]);
    m_dragDepth = (hit.position - o).magnitude();
}

void LevelEditor::DrawGizmo()
{
    ImGuiIO& io = ImGui::GetIO();
    ImGuizmo::SetOrthographic(false);
    ImGuizmo::SetRect(0, 0, io.DisplaySize.x, io.DisplaySize.y);

    ImGuizmo::OPERATION op = ImGuizmo::TRANSLATE;
    if (m_gizmoOp == 1)      op = ImGuizmo::ROTATE;
    else if (m_gizmoOp == 2) op = ImGuizmo::SCALE;

    // Scale is always applied in the object's local frame; translate/rotate
    // read nicer in world space.
    const ImGuizmo::MODE mode = (op == ImGuizmo::SCALE) ? ImGuizmo::LOCAL : ImGuizmo::WORLD;

    float model[16];

    // Gizmo on the selected level object. The object's persistent scale rides
    // in the matrix so ImGuizmo's SCALE mode accumulates correctly across the
    // drag instead of snapping back to 1.
    auto& objects = m_level->Objects();
    if (m_selected < 0 || m_selected >= (int)objects.size())
        return;

    LevelObject& obj = objects[m_selected];
    ImGuizmo::RecomposeMatrixFromComponents(obj.position, obj.eulerDeg, obj.scale, model);
    if (ImGuizmo::Manipulate(m_render->GetViewMatrix(), m_render->GetProjMatrix(),
                             op, mode, model))
    {
        ImGuizmo::DecomposeMatrixToComponents(model, obj.position, obj.eulerDeg, obj.scale);
        m_level->RebuildObject(obj);
    }
}

void LevelEditor::DrawLevelPanel()
{
    ImGui::Text("Level");

    if (ImGui::Button("+ Box"))
        m_level->AddObject(PhysXSystem::Shape::Box, false);
    ImGui::SameLine();
    if (ImGui::Button("+ Dynamic box"))
        m_level->AddObject(PhysXSystem::Shape::Box, true);
    ImGui::SameLine();
    if (ImGui::Button("+ Sphere"))
        m_level->AddObject(PhysXSystem::Shape::Sphere, true);
    ImGui::SameLine();
    if (ImGui::Button("+ Capsule"))
        m_level->AddObject(PhysXSystem::Shape::Capsule, true);

    ImGui::InputText("File", m_levelPath, sizeof(m_levelPath));
    if (ImGui::Button("Save level"))
    {
        m_status = m_level->SaveToFile(m_levelPath)
            ? std::string("Level saved to ") + m_levelPath
            : std::string("ERROR saving ") + m_levelPath;
    }
    ImGui::SameLine();
    if (ImGui::Button("Load level"))
    {
        m_dragBody = nullptr;
        m_status = m_level->LoadFromFile(m_levelPath)
            ? std::string("Level loaded from ") + m_levelPath
            : std::string("ERROR loading ") + m_levelPath;
        m_selected = -1;
    }

    // Object list ---------------------------------------------------------
    auto& objects = m_level->Objects();
    ImGui::Text("Objects (%d):", (int)objects.size());
    ImGui::BeginChild("objlist", ImVec2(0, 100), true);
    for (int i = 0; i < (int)objects.size(); ++i)
    {
        char label[96];
        std::snprintf(label, sizeof(label), "%s%s##%d",
                      objects[i].name.c_str(), objects[i].dynamic ? " (dyn)" : "", i);
        if (ImGui::Selectable(label, m_selected == i))
            m_selected = i;
    }
    ImGui::EndChild();
}

void LevelEditor::DrawObjectInspector()
{
    auto& objects = m_level->Objects();
    if (m_selected < 0 || m_selected >= (int)objects.size())
    {
        ImGui::TextDisabled("No object selected");
        return;
    }

    LevelObject& obj = objects[m_selected];
    ImGui::Text("Inspector: %s", obj.name.c_str());

    bool changed = false;
    changed |= ImGui::DragFloat3("Position", obj.position, 0.05f);
    changed |= ImGui::DragFloat3("Rotation (deg)", obj.eulerDeg, 1.0f);

    switch (obj.shape)
    {
    case PhysXSystem::Shape::Box:
        changed |= ImGui::DragFloat3("Dimensions", obj.dims, 0.05f, 0.05f, 100.0f);
        break;
    case PhysXSystem::Shape::Sphere:
        changed |= ImGui::DragFloat("Radius", &obj.dims[0], 0.05f, 0.05f, 100.0f);
        break;
    case PhysXSystem::Shape::Capsule:
        changed |= ImGui::DragFloat("Radius##c", &obj.dims[0], 0.05f, 0.05f, 100.0f);
        changed |= ImGui::DragFloat("Half-height", &obj.dims[1], 0.05f, 0.05f, 100.0f);
        break;
    }

    changed |= ImGui::DragFloat3("Scale", obj.scale, 0.02f, 0.01f, 100.0f);
    ImGui::SameLine();
    if (ImGui::SmallButton("Reset##scale"))
    {
        obj.scale[0] = obj.scale[1] = obj.scale[2] = 1.0f;
        changed = true;
    }

    changed |= ImGui::Checkbox("Dynamic", &obj.dynamic);
    if (obj.dynamic)
        changed |= ImGui::DragFloat("Density", &obj.density, 0.5f, 0.1f, 1000.0f);

    if (changed)
        m_level->RebuildObject(obj);

    if (ImGui::Button("Delete object"))
    {
        m_dragBody = nullptr;
        m_level->RemoveObject((size_t)m_selected);
        m_selected = -1;
    }
}

} // namespace CustomEngine
