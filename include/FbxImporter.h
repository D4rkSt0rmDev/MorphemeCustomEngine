#pragma once

// FbxImporter: loads a joint hierarchy (Skeleton) and any baked animation clips
// (AnimationClip) from an FBX file, via ufbx (see CMakeLists.txt).
//
// Why ufbx instead of the Autodesk FBX SDK: this project's own Morpheme
// (.mcn -> .nmb) animation export pipeline is blocked behind a licence gate in
// the headless morphemeConnect install (see networks/TODO_export_nmb.md) - the
// existing .qsa animation assets under assets/ cannot currently be loaded by
// anything in this engine. ufbx is a single-file, dependency-free, MIT/Unlicense
// FBX (and OBJ) reader with no installer or licence gate, fetched the same way
// as GLFW/ImGui (CMake FetchContent) - a working, unblocked path to real
// skeleton + animation data while that pipeline is stuck.
//
// Scope of this pass: skeleton (joint hierarchy + bind pose) and baked animation
// curves only. Not yet done: mesh/skin import (the renderer is presently a
// PhysX-shape debug-drawer, see RenderSystem.h - no skinned mesh rendering
// exists to import a mesh for) and retargeting the imported skeleton onto the
// eph:: physics rig (RigPhysXDef's 19 hand-authored parts) or driving Euphoria
// from imported animation - both are natural next steps, not part of this one.

#include <string>
#include <vector>

namespace CustomEngine
{

struct Skeleton;
struct AnimationClip;

// Imports the skeleton and every animation stack (as a separate AnimationClip, all
// baked at bakeSampleRate) from an FBX file. Returns false and fills outError on
// failure (bad path, unsupported/corrupt file, etc); outSkeleton/outClips are only
// valid on success.
bool ImportFbx(
  const char* path,
  Skeleton& outSkeleton,
  std::vector<AnimationClip>& outClips,
  std::string& outError,
  float bakeSampleRate = 30.0f);

} // namespace CustomEngine
