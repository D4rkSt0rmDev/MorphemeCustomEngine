#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

struct GLFWwindow;
namespace physx { class PxScene; class PxRigidActor; }

namespace CustomEngine
{

// Simple free-fly camera.
struct Camera
{
    float position[3] = { 6.0f, 4.0f, 8.0f };
    float yaw = -125.0f;  // degrees
    float pitch = -18.0f; // degrees
    float moveSpeed = 6.0f;

    void GetForward(float out[3]) const;
    void GetRight(float out[3]) const;
};

// Fixed-function OpenGL renderer + Dear ImGui host.
// Renders the PhysX scene generically (all rigid actors and shapes).
class RenderSystem
{
public:
    RenderSystem();
    ~RenderSystem();

    bool Init();
    void Shutdown();

    bool WindowShouldClose() const;
    void PollEvents();

    // Camera movement from keyboard/mouse (call once per frame).
    void UpdateCamera(float dt);

    // Camera mode: free-fly editor camera, or third-person follow (orbits the
    // follow target with the right mouse button, zoom with the wheel).
    enum class CameraMode { FreeFly, ThirdPerson };
    void SetCameraMode(CameraMode mode);
    CameraMode GetCameraMode() const { return m_camMode; }
    void SetFollowTarget(float x, float y, float z) { m_follow[0] = x; m_follow[1] = y; m_follow[2] = z; }

    // Frame lifecycle:
    void BeginFrame();                      // clear + camera matrices + ImGui new frame
    void DrawScene(physx::PxScene* scene);  // grid + all physics actors
    void EndFrame();                        // ImGui render + swap buffers

    GLFWwindow* GetWindow() const { return m_window; }
    Camera& GetCamera() { return m_camera; }

    // Column-major matrices of the current frame (for gizmos / picking).
    const float* GetViewMatrix() const { return m_viewMatrix; }
    const float* GetProjMatrix() const { return m_projMatrix; }

    // World-space picking ray under the mouse cursor.
    void GetMouseRay(float outOrigin[3], float outDir[3]) const;

    // Debug: also draw the character-controller / keyframing helper actors
    // (kinematic capsules etc.) instead of only the articulated rig.
    void SetShowControlActors(bool show) { m_showControlActors = show; }
    bool GetShowControlActors() const { return m_showControlActors; }

    // Debug: draw a joint hierarchy as points + parent-child lines (e.g. an imported
    // Skeleton's current pose - see FbxImporter.h). jointWorldPos is numJoints*3 floats
    // (x,y,z per joint); parentIndices[i] < 0 means joint i is a root.
    void DrawSkeleton(const float* jointWorldPos, const int32_t* parentIndices, size_t numJoints);

    // Draws an indexed triangle mesh in world space (e.g. a character's skinned mesh, already
    // posed on the CPU - see SkinnedMesh.h). positions/normals are numVertices*3 floats.
    void DrawMesh(const float* positions, const float* normals, size_t numVertices,
                  const uint32_t* indices, size_t numIndices, const float rgb[3]);

    // Actors DrawScene should skip, because something else draws them (a character whose
    // skinned mesh is rendered instead of its collision capsules). Replaces the previous list.
    void SetHiddenActors(const std::vector<physx::PxRigidActor*>& actors) { m_hiddenActors = actors; }
    void ClearHiddenActors() { m_hiddenActors.clear(); }

private:
    void ApplyCameraMatrices();
    void DrawGrid();
    bool IsHidden(const physx::PxRigidActor* actor) const;

    GLFWwindow* m_window = nullptr;
    Camera      m_camera;
    float       m_viewMatrix[16] = {};
    float       m_projMatrix[16] = {};
    double      m_lastMouseX = 0.0;
    double      m_lastMouseY = 0.0;
    bool        m_looking = false;
    bool        m_showControlActors = false;
    bool        m_isInitialized = false;

    std::vector<physx::PxRigidActor*> m_hiddenActors;

    CameraMode  m_camMode = CameraMode::FreeFly;
    float       m_follow[3] = { 0.0f, 1.0f, 0.0f }; // third-person target (feet)
    float       m_orbitDist = 5.0f;                 // camera distance from target
};

} // namespace CustomEngine
