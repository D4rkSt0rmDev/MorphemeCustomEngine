#include "RenderSystem.h"
#include <iostream>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <GL/gl.h>
#include <GLFW/glfw3.h>

#include <PxPhysicsAPI.h>

#include "imgui.h"
#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl2.h"

namespace
{
const float kPi = 3.14159265358979f;
inline float DegToRad(float d) { return d * kPi / 180.0f; }

// Column-major perspective matrix (like gluPerspective).
void BuildPerspective(float fovYDeg, float aspect, float zNear, float zFar, float out[16])
{
    const float f = 1.0f / std::tan(DegToRad(fovYDeg) * 0.5f);
    for (int i = 0; i < 16; ++i) out[i] = 0.0f;
    out[0] = f / aspect;
    out[5] = f;
    out[10] = (zFar + zNear) / (zNear - zFar);
    out[11] = -1.0f;
    out[14] = (2.0f * zFar * zNear) / (zNear - zFar);
}

void DrawWireBox(const float he[3])
{
    const float x = he[0], y = he[1], z = he[2];
    const float v[8][3] = {
        {-x,-y,-z}, { x,-y,-z}, { x, y,-z}, {-x, y,-z},
        {-x,-y, z}, { x,-y, z}, { x, y, z}, {-x, y, z}
    };
    static const int e[12][2] = {
        {0,1},{1,2},{2,3},{3,0}, {4,5},{5,6},{6,7},{7,4}, {0,4},{1,5},{2,6},{3,7}
    };
    glBegin(GL_LINES);
    for (int i = 0; i < 12; ++i)
    {
        glVertex3fv(v[e[i][0]]);
        glVertex3fv(v[e[i][1]]);
    }
    glEnd();
}

void DrawSolidBox(const float he[3])
{
    const float x = he[0], y = he[1], z = he[2];
    glBegin(GL_QUADS);
    // +Z / -Z
    glNormal3f(0, 0, 1);
    glVertex3f(-x,-y, z); glVertex3f( x,-y, z); glVertex3f( x, y, z); glVertex3f(-x, y, z);
    glNormal3f(0, 0,-1);
    glVertex3f(-x,-y,-z); glVertex3f(-x, y,-z); glVertex3f( x, y,-z); glVertex3f( x,-y,-z);
    // +X / -X
    glNormal3f(1, 0, 0);
    glVertex3f( x,-y,-z); glVertex3f( x, y,-z); glVertex3f( x, y, z); glVertex3f( x,-y, z);
    glNormal3f(-1, 0, 0);
    glVertex3f(-x,-y,-z); glVertex3f(-x,-y, z); glVertex3f(-x, y, z); glVertex3f(-x, y,-z);
    // +Y / -Y
    glNormal3f(0, 1, 0);
    glVertex3f(-x, y,-z); glVertex3f(-x, y, z); glVertex3f( x, y, z); glVertex3f( x, y,-z);
    glNormal3f(0,-1, 0);
    glVertex3f(-x,-y,-z); glVertex3f( x,-y,-z); glVertex3f( x,-y, z); glVertex3f(-x,-y, z);
    glEnd();
}

void DrawSolidSphere(float radius, int slices = 12, int stacks = 10)
{
    for (int i = 0; i < stacks; ++i)
    {
        const float lat0 = kPi * (-0.5f + (float)i / stacks);
        const float lat1 = kPi * (-0.5f + (float)(i + 1) / stacks);
        const float z0 = std::sin(lat0), zr0 = std::cos(lat0);
        const float z1 = std::sin(lat1), zr1 = std::cos(lat1);

        glBegin(GL_QUAD_STRIP);
        for (int j = 0; j <= slices; ++j)
        {
            const float lng = 2.0f * kPi * (float)j / slices;
            const float cx = std::cos(lng), cy = std::sin(lng);
            glNormal3f(cx * zr0, cy * zr0, z0);
            glVertex3f(radius * cx * zr0, radius * cy * zr0, radius * z0);
            glNormal3f(cx * zr1, cy * zr1, z1);
            glVertex3f(radius * cx * zr1, radius * cy * zr1, radius * z1);
        }
        glEnd();
    }
}

// PhysX capsules extend along local X.
void DrawSolidCapsule(float radius, float halfHeight)
{
    glPushMatrix();
    glTranslatef(halfHeight, 0, 0);
    DrawSolidSphere(radius);
    glPopMatrix();
    glPushMatrix();
    glTranslatef(-halfHeight, 0, 0);
    DrawSolidSphere(radius);
    glPopMatrix();

    // Cylinder body.
    const int slices = 12;
    glBegin(GL_QUAD_STRIP);
    for (int j = 0; j <= slices; ++j)
    {
        const float a = 2.0f * kPi * (float)j / slices;
        const float cy = std::cos(a), cz = std::sin(a);
        glNormal3f(0, cy, cz);
        glVertex3f(-halfHeight, radius * cy, radius * cz);
        glVertex3f( halfHeight, radius * cy, radius * cz);
    }
    glEnd();
}

// Draws a capsule spanning world points a -> b (skeleton limb). Our capsule
// runs along local X, so build a basis whose X axis is a->b.
void DrawLimb(const float a[3], const float b[3], float radius)
{
    float d[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
    const float len = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (len < 1e-4f) return;
    const float x[3] = { d[0] / len, d[1] / len, d[2] / len };

    float up[3] = { 0, 1, 0 };
    if (std::fabs(x[1]) > 0.99f) { up[0] = 1; up[1] = 0; up[2] = 0; }
    float y[3] = { up[1] * x[2] - up[2] * x[1],
                   up[2] * x[0] - up[0] * x[2],
                   up[0] * x[1] - up[1] * x[0] };
    const float yl = std::sqrt(y[0] * y[0] + y[1] * y[1] + y[2] * y[2]);
    y[0] /= yl; y[1] /= yl; y[2] /= yl;
    const float z[3] = { x[1] * y[2] - x[2] * y[1],
                         x[2] * y[0] - x[0] * y[2],
                         x[0] * y[1] - x[1] * y[0] };

    const float m[16] = {
        x[0], x[1], x[2], 0,
        y[0], y[1], y[2], 0,
        z[0], z[1], z[2], 0,
        (a[0] + b[0]) * 0.5f, (a[1] + b[1]) * 0.5f, (a[2] + b[2]) * 0.5f, 1
    };
    glPushMatrix();
    glMultMatrixf(m);
    DrawSolidCapsule(radius, len * 0.5f);
    glPopMatrix();
}

void MultiplyPxPose(const physx::PxTransform& t)
{
    const physx::PxMat44 m(t);
    glMultMatrixf(reinterpret_cast<const float*>(&m));
}

void DrawShape(const physx::PxShape* shape, const physx::PxTransform& actorPose)
{
    const physx::PxTransform pose = actorPose * shape->getLocalPose();

    glPushMatrix();
    MultiplyPxPose(pose);

    switch (shape->getGeometryType())
    {
    case physx::PxGeometryType::eBOX:
    {
        physx::PxBoxGeometry g;
        shape->getBoxGeometry(g);
        const float he[3] = { g.halfExtents.x, g.halfExtents.y, g.halfExtents.z };
        DrawSolidBox(he);
        glColor4f(0, 0, 0, 0.35f);
        DrawWireBox(he);
        break;
    }
    case physx::PxGeometryType::eSPHERE:
    {
        physx::PxSphereGeometry g;
        shape->getSphereGeometry(g);
        DrawSolidSphere(g.radius);
        break;
    }
    case physx::PxGeometryType::eCAPSULE:
    {
        physx::PxCapsuleGeometry g;
        shape->getCapsuleGeometry(g);
        DrawSolidCapsule(g.radius, g.halfHeight);
        break;
    }
    default:
        break; // planes are represented by the grid; meshes not used
    }

    glPopMatrix();
}

void SetActorColor(bool kinematic, bool dynamic, bool articulationLink)
{
    if (articulationLink)      glColor4f(0.35f, 0.85f, 0.45f, 1.0f); // character rig: green
    else if (kinematic)        glColor4f(0.35f, 0.55f, 0.95f, 1.0f); // controllers: blue
    else if (dynamic)          glColor4f(0.95f, 0.60f, 0.25f, 1.0f); // dynamic props: orange
    else                       glColor4f(0.62f, 0.62f, 0.66f, 1.0f); // statics: grey
}

} // anonymous namespace

namespace CustomEngine
{

void Camera::GetForward(float out[3]) const
{
    const float cy = std::cos(DegToRad(yaw)), sy = std::sin(DegToRad(yaw));
    const float cp = std::cos(DegToRad(pitch)), sp = std::sin(DegToRad(pitch));
    out[0] = cy * cp;
    out[1] = sp;
    out[2] = sy * cp;
}

void Camera::GetRight(float out[3]) const
{
    float f[3];
    GetForward(f);
    // right = normalize(cross(forward, up(0,1,0)))
    out[0] = -f[2];
    out[1] = 0.0f;
    out[2] = f[0];
    const float len = std::sqrt(out[0] * out[0] + out[2] * out[2]);
    if (len > 0.0001f) { out[0] /= len; out[2] /= len; }
}

RenderSystem::RenderSystem()
{
}

RenderSystem::~RenderSystem()
{
    Shutdown();
}

bool RenderSystem::Init()
{
    std::cout << "[RenderSystem] Initializing...\n";

    if (!glfwInit())
    {
        std::cerr << "[RenderSystem] Failed to initialize GLFW\n";
        return false;
    }

    m_window = glfwCreateWindow(1280, 800, "Epinephrine Engine", nullptr, nullptr);
    if (!m_window)
    {
        std::cerr << "[RenderSystem] Failed to create window\n";
        glfwTerminate();
        return false;
    }
    glfwMakeContextCurrent(m_window);
    glfwSwapInterval(1); // vsync

    // Dear ImGui
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(m_window, true);
    ImGui_ImplOpenGL2_Init();

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    glEnable(GL_NORMALIZE);

    m_isInitialized = true;
    std::cout << "[RenderSystem] Initialization complete.\n";
    return true;
}

bool RenderSystem::WindowShouldClose() const
{
    return m_window && glfwWindowShouldClose(m_window);
}

void RenderSystem::PollEvents()
{
    glfwPollEvents();
}

void RenderSystem::UpdateCamera(float dt)
{
    if (!m_window) return;
    ImGuiIO& io = ImGui::GetIO();

    // Mouse look while holding the right button (unless ImGui wants the mouse).
    double mx, my;
    glfwGetCursorPos(m_window, &mx, &my);
    const bool rmb = glfwGetMouseButton(m_window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    if (rmb && !io.WantCaptureMouse)
    {
        if (m_looking)
        {
            m_camera.yaw   += (float)(mx - m_lastMouseX) * 0.2f;
            m_camera.pitch -= (float)(my - m_lastMouseY) * 0.2f;
            if (m_camera.pitch > 89.0f)  m_camera.pitch = 89.0f;
            if (m_camera.pitch < -89.0f) m_camera.pitch = -89.0f;
        }
        m_looking = true;
    }
    else
    {
        m_looking = false;
    }
    m_lastMouseX = mx;
    m_lastMouseY = my;

    // Debug/verification overrides (CE_CAM_POS="x,y,z" / CE_CAM_YAW / CE_CAM_PITCH) - frame
    // captures for visual checks (see CE_SCREENSHOT in EndFrame). Applied every frame so they
    // win over mouse/keyboard movement in either camera mode.
    static const char* envPos = std::getenv("CE_CAM_POS");
    static const float envYawF = std::getenv("CE_CAM_YAW") ? (float)std::atof(std::getenv("CE_CAM_YAW")) : -999.0f;
    static const float envPitchF = std::getenv("CE_CAM_PITCH") ? (float)std::atof(std::getenv("CE_CAM_PITCH")) : -999.0f;

    // CE_CAM_FOLLOW=1: orbit the follow target (the character - GameLoop feeds it every frame
    // via SetFollowTarget) at CE_CAM_DIST/YAW/PITCH, in either camera mode. Without this a
    // fixed CE_CAM_POS loses the character as soon as it steps away, which is exactly when the
    // interesting frames happen (push recovery). CE_CAM_POS is ignored while following.
    static const bool envFollow = std::getenv("CE_CAM_FOLLOW") != nullptr;
    if (envFollow)
    {
        m_camera.yaw = (envYawF > -900.0f) ? envYawF : -135.0f;
        m_camera.pitch = (envPitchF > -900.0f) ? envPitchF : -10.0f;
        const float dist = std::getenv("CE_CAM_DIST") ? (float)std::atof(std::getenv("CE_CAM_DIST")) : 3.5f;
        float f[3];
        m_camera.GetForward(f);
        const float target[3] = { m_follow[0], m_follow[1] + 0.3f, m_follow[2] };
        for (int i = 0; i < 3; ++i)
            m_camera.position[i] = target[i] - f[i] * dist;
        return;
    }

    if (envPos)
    {
        float px = 0.0f, py = 0.0f, pz = 0.0f;
        if (std::sscanf(envPos, "%f,%f,%f", &px, &py, &pz) == 3)
        {
            m_camera.position[0] = px;
            m_camera.position[1] = py;
            m_camera.position[2] = pz;
        }
    }
    if (envYawF > -900.0f) m_camera.yaw = envYawF;
    if (envPitchF > -900.0f) m_camera.pitch = envPitchF;

    // Third-person: orbit the follow target; the character consumes WASD.
    if (m_camMode == CameraMode::ThirdPerson)
    {
        // Debug/verification override (CE_CAM_DIST).
        static const float envDist = std::getenv("CE_CAM_DIST") ? (float)std::atof(std::getenv("CE_CAM_DIST")) : -1.0f;
        if (envDist > 0.0f) m_orbitDist = envDist;

        if (!io.WantCaptureMouse)
        {
            m_orbitDist -= io.MouseWheel * 0.6f;
            if (m_orbitDist < 1.5f)  m_orbitDist = 1.5f;
            if (m_orbitDist > 20.0f) m_orbitDist = 20.0f;
        }
        float f[3];
        m_camera.GetForward(f);
        const float head = 1.1f; // look at the torso, not the feet
        const float target[3] = { m_follow[0], m_follow[1] + head, m_follow[2] };
        for (int i = 0; i < 3; ++i)
            m_camera.position[i] = target[i] - f[i] * m_orbitDist;
        return;
    }

    if (io.WantCaptureKeyboard) return;

    float fwd[3], right[3];
    m_camera.GetForward(fwd);
    m_camera.GetRight(right);

    float speed = m_camera.moveSpeed * dt;
    if (glfwGetKey(m_window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS) speed *= 4.0f;

    if (glfwGetKey(m_window, GLFW_KEY_W) == GLFW_PRESS)
        for (int i = 0; i < 3; ++i) m_camera.position[i] += fwd[i] * speed;
    if (glfwGetKey(m_window, GLFW_KEY_S) == GLFW_PRESS)
        for (int i = 0; i < 3; ++i) m_camera.position[i] -= fwd[i] * speed;
    if (glfwGetKey(m_window, GLFW_KEY_D) == GLFW_PRESS)
        for (int i = 0; i < 3; ++i) m_camera.position[i] += right[i] * speed;
    if (glfwGetKey(m_window, GLFW_KEY_A) == GLFW_PRESS)
        for (int i = 0; i < 3; ++i) m_camera.position[i] -= right[i] * speed;
    if (glfwGetKey(m_window, GLFW_KEY_E) == GLFW_PRESS) m_camera.position[1] += speed;
    if (glfwGetKey(m_window, GLFW_KEY_Q) == GLFW_PRESS) m_camera.position[1] -= speed;
}

void RenderSystem::SetCameraMode(CameraMode mode)
{
    if (mode == m_camMode) return;
    m_camMode = mode;
    if (mode == CameraMode::ThirdPerson)
    {
        m_camera.yaw = 90.0f;    // start behind the character (it faces +Z)
        m_camera.pitch = -12.0f; // look slightly down at the character
        m_orbitDist = 5.0f;
    }
}

void RenderSystem::GetMouseRay(float outOrigin[3], float outDir[3]) const
{
    double mx = 0.0, my = 0.0;
    glfwGetCursorPos(m_window, &mx, &my);
    int w = 1, h = 1;
    glfwGetWindowSize(m_window, &w, &h);
    if (w == 0) w = 1;
    if (h == 0) h = 1;

    const float ndcX = 2.0f * (float)mx / (float)w - 1.0f;
    const float ndcY = 1.0f - 2.0f * (float)my / (float)h;

    float fwd[3], right[3];
    m_camera.GetForward(fwd);
    m_camera.GetRight(right);
    const float up[3] = {
        right[1] * fwd[2] - right[2] * fwd[1],
        right[2] * fwd[0] - right[0] * fwd[2],
        right[0] * fwd[1] - right[1] * fwd[0]
    };

    // Must match the projection built in ApplyCameraMatrices (fov 60).
    const float tanHalf = std::tan(DegToRad(30.0f));
    const float aspect = (float)w / (float)h;

    float len = 0.0f;
    for (int i = 0; i < 3; ++i)
    {
        outDir[i] = fwd[i] + right[i] * ndcX * tanHalf * aspect + up[i] * ndcY * tanHalf;
        len += outDir[i] * outDir[i];
        outOrigin[i] = m_camera.position[i];
    }
    len = std::sqrt(len);
    if (len > 0.0001f)
        for (int i = 0; i < 3; ++i) outDir[i] /= len;
}

void RenderSystem::ApplyCameraMatrices()
{
    int w = 1, h = 1;
    glfwGetFramebufferSize(m_window, &w, &h);
    if (h == 0) h = 1;
    glViewport(0, 0, w, h);

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    BuildPerspective(60.0f, (float)w / (float)h, 0.05f, 500.0f, m_projMatrix);
    glMultMatrixf(m_projMatrix);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    // LookAt built from yaw/pitch.
    float f[3];
    m_camera.GetForward(f);
    const float eye[3] = { m_camera.position[0], m_camera.position[1], m_camera.position[2] };
    const float c[3] = { eye[0] + f[0], eye[1] + f[1], eye[2] + f[2] };
    const float upW[3] = { 0, 1, 0 };

    // Build view matrix manually (right-handed).
    float zx = eye[0] - c[0], zy = eye[1] - c[1], zz = eye[2] - c[2];
    float zl = std::sqrt(zx * zx + zy * zy + zz * zz);
    zx /= zl; zy /= zl; zz /= zl;
    float xx = upW[1] * zz - upW[2] * zy;
    float xy = upW[2] * zx - upW[0] * zz;
    float xz = upW[0] * zy - upW[1] * zx;
    float xl = std::sqrt(xx * xx + xy * xy + xz * xz);
    xx /= xl; xy /= xl; xz /= xl;
    const float yx = zy * xz - zz * xy;
    const float yy = zz * xx - zx * xz;
    const float yz = zx * xy - zy * xx;

    const float view[16] = {
        xx, yx, zx, 0,
        xy, yy, zy, 0,
        xz, yz, zz, 0,
        -(xx * eye[0] + xy * eye[1] + xz * eye[2]),
        -(yx * eye[0] + yy * eye[1] + yz * eye[2]),
        -(zx * eye[0] + zy * eye[1] + zz * eye[2]),
        1
    };
    for (int i = 0; i < 16; ++i) m_viewMatrix[i] = view[i];
    glMultMatrixf(view);

    // Key light follows the camera loosely.
    const GLfloat lightPos[4] = { 40.0f, 80.0f, 30.0f, 1.0f };
    glLightfv(GL_LIGHT0, GL_POSITION, lightPos);
}

void RenderSystem::BeginFrame()
{
    ImGui_ImplOpenGL2_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    glClearColor(0.10f, 0.12f, 0.15f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    ApplyCameraMatrices();
}

void RenderSystem::DrawGrid()
{
    glDisable(GL_LIGHTING);
    glBegin(GL_LINES);
    const int half = 20;
    for (int i = -half; i <= half; ++i)
    {
        if (i == 0) glColor4f(0.45f, 0.45f, 0.5f, 1.0f);
        else        glColor4f(0.24f, 0.26f, 0.3f, 1.0f);
        glVertex3f((float)i, 0.001f, (float)-half);
        glVertex3f((float)i, 0.001f, (float)half);
        glVertex3f((float)-half, 0.001f, (float)i);
        glVertex3f((float)half, 0.001f, (float)i);
    }
    // Axes
    glColor4f(0.8f, 0.2f, 0.2f, 1.0f);
    glVertex3f(0, 0.002f, 0); glVertex3f(1.5f, 0.002f, 0);
    glColor4f(0.2f, 0.8f, 0.2f, 1.0f);
    glVertex3f(0, 0.002f, 0); glVertex3f(0, 1.5f, 0);
    glColor4f(0.25f, 0.35f, 0.9f, 1.0f);
    glVertex3f(0, 0.002f, 0); glVertex3f(0, 0.002f, 1.5f);
    glEnd();
    glEnable(GL_LIGHTING);
}

void RenderSystem::DrawScene(physx::PxScene* scene)
{
    DrawGrid();
    if (!scene) return;

    // Rigid statics + dynamics.
    const physx::PxActorTypeFlags types =
        physx::PxActorTypeFlag::eRIGID_STATIC | physx::PxActorTypeFlag::eRIGID_DYNAMIC;
    const physx::PxU32 count = scene->getNbActors(types);
    std::vector<physx::PxActor*> actors(count);
    if (count)
        scene->getActors(types, actors.data(), count);

    std::vector<physx::PxShape*> shapes;
    for (physx::PxU32 i = 0; i < count; ++i)
    {
        physx::PxRigidActor* actor = actors[i]->is<physx::PxRigidActor>();
        if (!actor) continue;

        // Actors whose skin is being drawn instead (see SetHiddenActors): their collision
        // proxies would just sit inside/through the mesh.
        if (IsHidden(actor))
            continue;

        bool dynamic = false, kinematic = false;
        if (physx::PxRigidDynamic* dyn = actor->is<physx::PxRigidDynamic>())
        {
            dynamic = true;
            kinematic = (dyn->getRigidBodyFlags() & physx::PxRigidBodyFlag::eKINEMATIC);
        }

        // Kinematic or gravity-less helper actors are hidden by default
        // (debug checkbox shows them).
        if (!m_showControlActors && dynamic)
        {
            const bool gravityOff =
                (actor->getActorFlags() & physx::PxActorFlag::eDISABLE_GRAVITY);
            if (kinematic || gravityOff)
                continue;
        }
        SetActorColor(kinematic, dynamic, false);

        const physx::PxU32 nbShapes = actor->getNbShapes();
        shapes.resize(nbShapes);
        actor->getShapes(shapes.data(), nbShapes);
        const physx::PxTransform pose = actor->getGlobalPose();
        for (physx::PxU32 s = 0; s < nbShapes; ++s)
        {
            SetActorColor(kinematic, dynamic, false);
            DrawShape(shapes[s], pose);
        }
    }
}

bool RenderSystem::IsHidden(const physx::PxRigidActor* actor) const
{
    for (const physx::PxRigidActor* hidden : m_hiddenActors)
    {
        if (hidden == actor)
            return true;
    }
    return false;
}

void RenderSystem::DrawMesh(
    const float* positions, const float* normals, size_t numVertices,
    const uint32_t* indices, size_t numIndices, const float rgb[3])
{
    if (!positions || !indices || numVertices == 0 || numIndices < 3)
        return;

    glEnable(GL_LIGHTING);
    const float diffuse[4] = { rgb[0], rgb[1], rgb[2], 1.0f };
    glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE, diffuse);
    glColor4f(rgb[0], rgb[1], rgb[2], 1.0f);

    glEnableClientState(GL_VERTEX_ARRAY);
    glVertexPointer(3, GL_FLOAT, 0, positions);
    if (normals)
    {
        glEnableClientState(GL_NORMAL_ARRAY);
        glNormalPointer(GL_FLOAT, 0, normals);
    }
    glDrawElements(GL_TRIANGLES, (GLsizei)numIndices, GL_UNSIGNED_INT, indices);
    if (normals)
        glDisableClientState(GL_NORMAL_ARRAY);
    glDisableClientState(GL_VERTEX_ARRAY);
}

void RenderSystem::DrawSkeleton(const float* jointWorldPos, const int32_t* parentIndices, size_t numJoints)
{
    glDisable(GL_LIGHTING);

    glColor4f(1.0f, 0.85f, 0.15f, 1.0f);
    glPointSize(5.0f);
    glBegin(GL_POINTS);
    for (size_t i = 0; i < numJoints; ++i)
        glVertex3f(jointWorldPos[i * 3 + 0], jointWorldPos[i * 3 + 1], jointWorldPos[i * 3 + 2]);
    glEnd();

    glColor4f(0.95f, 0.7f, 0.1f, 1.0f);
    glBegin(GL_LINES);
    for (size_t i = 0; i < numJoints; ++i)
    {
        const int32_t p = parentIndices[i];
        if (p < 0) continue;
        glVertex3f(jointWorldPos[i * 3 + 0], jointWorldPos[i * 3 + 1], jointWorldPos[i * 3 + 2]);
        glVertex3f(jointWorldPos[(size_t)p * 3 + 0], jointWorldPos[(size_t)p * 3 + 1], jointWorldPos[(size_t)p * 3 + 2]);
    }
    glEnd();

    glEnable(GL_LIGHTING);
}

void RenderSystem::EndFrame()
{
    ImGui::Render();
    ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());

    // Frame capture hook (verification/debug): CE_SCREENSHOT=<path.bmp> dumps the framebuffer
    // just before the swap, at the frames given by CE_SCREENSHOT_FRAME (default 60). That can be
    // a single frame ("120"), a comma-separated list ("600,620,660") or a range
    // "first:step:count" ("600:10:12") - with more than one frame the frame number is appended to
    // the file stem (shot.bmp -> shot_600.bmp), so a single run yields a whole sequence (needed
    // to see motion: jitter/gait/foot slide are invisible in one still).
    // Combine with CE_BALANCE_TEST=1 for a self-terminating run.
    static int s_frameCounter = 0;
    if (const char* shotPath = std::getenv("CE_SCREENSHOT"))
    {
        static const std::vector<int> shotFrames = []
        {
            std::vector<int> frames;
            const char* e = std::getenv("CE_SCREENSHOT_FRAME");
            if (!e) { frames.push_back(60); return frames; }
            int first = 0, step = 0, count = 0;
            if (std::sscanf(e, "%d:%d:%d", &first, &step, &count) == 3)
            {
                for (int i = 0; i < count; ++i) frames.push_back(first + i * step);
                return frames;
            }
            for (const char* p = e; p && *p; )
            {
                frames.push_back(std::atoi(p));
                const char* comma = std::strchr(p, ',');
                p = comma ? comma + 1 : nullptr;
            }
            if (frames.empty()) frames.push_back(60);
            return frames;
        }();

        bool wanted = false;
        for (int f : shotFrames) { if (f == s_frameCounter) { wanted = true; break; } }
        if (wanted)
        {
            // One file per frame when a sequence was asked for: "<stem>_<frame><ext>".
            std::string outPath = shotPath;
            if (shotFrames.size() > 1)
            {
                const size_t dot = outPath.find_last_of('.');
                const std::string suffix = "_" + std::to_string(s_frameCounter);
                outPath = (dot == std::string::npos) ? outPath + suffix
                                                     : outPath.substr(0, dot) + suffix + outPath.substr(dot);
            }
            GLint vp[4] = { 0, 0, 0, 0 };
            glGetIntegerv(GL_VIEWPORT, vp);
            const int w = vp[2], h = vp[3];
            if (w > 0 && h > 0)
            {
                std::vector<unsigned char> px((size_t)w * (size_t)h * 3);
                glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
                // 24-bit BMP (BGR, bottom-up rows - glReadPixels is already bottom-up).
                const uint32_t rowSize = ((uint32_t)w * 3u + 3u) & ~3u;
                const uint32_t imgSize = rowSize * (uint32_t)h;
                const uint32_t fileSize = 54 + imgSize;
                unsigned char header[54] = { 'B', 'M' };
                auto put32 = [&header](int off, uint32_t v)
                {
                    header[off] = (unsigned char)(v & 0xFF);
                    header[off + 1] = (unsigned char)((v >> 8) & 0xFF);
                    header[off + 2] = (unsigned char)((v >> 16) & 0xFF);
                    header[off + 3] = (unsigned char)((v >> 24) & 0xFF);
                };
                put32(2, fileSize);
                put32(10, 54);
                put32(14, 40);
                put32(18, (uint32_t)w);
                put32(22, (uint32_t)h);
                header[26] = 1; header[28] = 24;
                put32(34, imgSize);
                if (FILE* f = std::fopen(outPath.c_str(), "wb"))
                {
                    std::fwrite(header, 1, 54, f);
                    std::vector<unsigned char> row(rowSize, 0);
                    for (int y = 0; y < h; ++y)
                    {
                        const unsigned char* src = &px[(size_t)y * (size_t)w * 3];
                        for (int x = 0; x < w; ++x)
                        {
                            row[(size_t)x * 3 + 0] = src[(size_t)x * 3 + 2]; // B
                            row[(size_t)x * 3 + 1] = src[(size_t)x * 3 + 1]; // G
                            row[(size_t)x * 3 + 2] = src[(size_t)x * 3 + 0]; // R
                        }
                        std::fwrite(row.data(), 1, rowSize, f);
                    }
                    std::fclose(f);
                    std::printf("[RenderSystem] screenshot frame %d -> %s (%dx%d)\n",
                        s_frameCounter, outPath.c_str(), w, h);
                }
            }
        }
    }
    ++s_frameCounter;

    glfwSwapBuffers(m_window);
}

void RenderSystem::Shutdown()
{
    if (m_isInitialized)
    {
        ImGui_ImplOpenGL2_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();

        glfwDestroyWindow(m_window);
        m_window = nullptr;
        glfwTerminate();
        m_isInitialized = false;
        std::cout << "[RenderSystem] Shut down.\n";
    }
}

} // namespace CustomEngine
