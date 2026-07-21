cmake_minimum_required(VERSION 3.18)

project(CustomEngine CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Architecture: the PhysX libs are x86.
# Configure with the preset: cmake --preset win32
if(NOT CMAKE_GENERATOR_PLATFORM STREQUAL "Win32")
    message(WARNING "PhysX libs are 32-bit. Configure with: cmake --preset win32")
endif()

include(FetchContent)

# --- GLFW ---
FetchContent_Declare(
    glfw
    GIT_REPOSITORY https://github.com/glfw/glfw.git
    GIT_TAG        3.3.8
)
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(glfw)

# --- Dear ImGui (no CMakeLists upstream; we build it as a static lib) ---
FetchContent_Declare(
    imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG        v1.90.9
)
FetchContent_MakeAvailable(imgui)

# --- ImGuizmo (3D manipulation gizmo for ImGui) ---
FetchContent_Declare(
    imguizmo
    GIT_REPOSITORY https://github.com/CedricGuillemet/ImGuizmo.git
    GIT_TAG        master # 1.83 (last tag) predates imgui 1.90 API removals
    EXCLUDE_FROM_ALL # its own targets don't know our imgui; we compile ImGuizmo.cpp into imgui_lib
)
FetchContent_MakeAvailable(imguizmo)

add_library(imgui_lib STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl2.cpp
    ${imguizmo_SOURCE_DIR}/src/ImGuizmo.cpp
)
target_include_directories(imgui_lib PUBLIC
    ${imgui_SOURCE_DIR}
    ${imgui_SOURCE_DIR}/backends
    ${imguizmo_SOURCE_DIR}/src
)
# ImGuizmo uses ImVec2/ImVec4 operators from imgui_internal.h
target_compile_definitions(imgui_lib PRIVATE IMGUI_DEFINE_MATH_OPERATORS)
target_link_libraries(imgui_lib PUBLIC glfw)

# --- ufbx (single-file FBX/OBJ reader, MIT/Unlicense, no deps) ---
# Used instead of the Autodesk FBX SDK: no installer, no license gate - the
# project's own Morpheme (.mcn -> .nmb) export pipeline is blocked behind a
# licence gate (see networks/TODO_export_nmb.md), so the FBX path is meant to
# be a working, unblocked alternative for getting a real skeleton + baked
# animation curves into the engine.
FetchContent_Declare(
    ufbx
    GIT_REPOSITORY https://github.com/ufbx/ufbx.git
    GIT_TAG        v0.23.0
)
FetchContent_MakeAvailable(ufbx)
add_library(ufbx STATIC ${ufbx_SOURCE_DIR}/ufbx.c)
target_include_directories(ufbx PUBLIC ${ufbx_SOURCE_DIR})

# --- OpenGL ---
find_package(OpenGL REQUIRED)

# --- epinephrine (procedural character framework, no external deps) ---
file(GLOB_RECURSE EPH_SOURCES "epinephrine/src/*.cpp")
add_library(epinephrine STATIC ${EPH_SOURCES})
target_include_directories(epinephrine PUBLIC epinephrine/include)

# epinephrine smoke tests (standalone executables)
add_executable(eph_math_smoke epinephrine/tests/math_smoke.cpp)
target_link_libraries(eph_math_smoke PRIVATE epinephrine)
add_executable(eph_framework_smoke epinephrine/tests/framework_smoke.cpp)
target_link_libraries(eph_framework_smoke PRIVATE epinephrine)

# --- PhysX 3.4 (built from source: Source/compiler/vc14win32, Release|Win32, /MD) ---
set(PHYSX_ROOT "C:/Users/admcc/PhysX-3.4")
set(PHYSX_INC "${PHYSX_ROOT}/PhysX_3.4/Include")
set(PXSHARED_INC "${PHYSX_ROOT}/PxShared/include")
set(PHYSX_LIB_DIR "${PHYSX_ROOT}/PhysX_3.4/Lib/vc14win32")
set(PXSHARED_LIB_DIR "${PHYSX_ROOT}/PxShared/lib/vc14win32")
set(PHYSX_BIN_DIR "${PHYSX_ROOT}/PhysX_3.4/Bin/vc14win32")
set(PXSHARED_BIN_DIR "${PHYSX_ROOT}/PxShared/bin/vc14win32")

include_directories(
    include
    ${PHYSX_INC}
    ${PHYSX_INC}/characterkinematic
    ${PHYSX_INC}/common
    ${PHYSX_INC}/extensions
    ${PHYSX_INC}/geometry
    ${PHYSX_INC}/cooking
    ${PXSHARED_INC}
    ${PXSHARED_INC}/foundation
)

link_directories(
    ${PHYSX_LIB_DIR}
    ${PXSHARED_LIB_DIR}
)

# Archivos Fuente
file(GLOB SOURCES "src/*.cpp")

# Añadir el Ejecutable
add_executable(CustomEngine ${SOURCES})

# Debug info + linker map even in Release so the CrashLogger can resolve
# addresses inside the statically linked PhysX code.
target_compile_options(CustomEngine PRIVATE /Zi)
target_link_options(CustomEngine PRIVATE /DEBUG /MAP:$<TARGET_FILE_DIR:CustomEngine>/CustomEngine.map)

target_compile_definitions(CustomEngine PRIVATE
    WIN32
    _WINDOWS
    NOMINMAX
    _CRT_SECURE_NO_WARNINGS
)

# Vincular librerías
target_link_libraries(CustomEngine PRIVATE
    imgui_lib
    glfw
    OpenGL::GL
    epinephrine
    ufbx

    # PhysX 3.4 (x86, /MD)
    PhysX3_x86
    PhysX3Common_x86
    PhysX3Extensions
    PhysX3Cooking_x86
    PhysX3CharacterKinematic_x86
    PxFoundation_x86
    PxPvdSDK_x86
    PxTask_x86

    # Windows
    ws2_32
)

# Copy the PhysX runtime DLLs next to the executable
set(PHYSX_DLLS
    "${PHYSX_BIN_DIR}/PhysX3_x86.dll"
    "${PHYSX_BIN_DIR}/PhysX3Common_x86.dll"
    "${PHYSX_BIN_DIR}/PhysX3Cooking_x86.dll"
    "${PHYSX_BIN_DIR}/PhysX3CharacterKinematic_x86.dll"
    "${PXSHARED_BIN_DIR}/PxFoundation_x86.dll"
    "${PXSHARED_BIN_DIR}/PxPvdSDK_x86.dll"
)
add_custom_command(TARGET CustomEngine POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${PHYSX_DLLS} $<TARGET_FILE_DIR:CustomEngine>
)

# Copy the sample assets (network bundle + animations) next to the executable
add_custom_command(TARGET CustomEngine POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${CMAKE_SOURCE_DIR}/assets" "$<TARGET_FILE_DIR:CustomEngine>/assets"
)
