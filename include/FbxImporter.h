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
// Scope: skeleton (joint hierarchy + bind pose), baked animation curves, and - optionally - the
// skinned mesh (see SkinnedMesh.h), which the renderer can drive from the physics rig instead of
// drawing the collision shapes. Not done: materials/UVs (the renderer has no texturing) and
// driving Euphoria from imported animation.

#include <string>
#include <vector>

namespace CustomEngine
{

struct Skeleton;
struct AnimationClip;
struct SkinnedMesh;

// Imports the skeleton and every animation stack (as a separate AnimationClip, all
// baked at bakeSampleRate) from an FBX file. Returns false and fills outError on
// failure (bad path, unsupported/corrupt file, etc); outSkeleton/outClips are only
// valid on success.
//
// outSkinnedMesh (optional): when given, every skinned mesh in the file is merged into it, with
// bone weights resolved against outSkeleton's joint indices. A file with no skin deformer leaves
// it empty - not an error, the caller decides whether it needed one.
bool ImportFbx(
  const char* path,
  Skeleton& outSkeleton,
  std::vector<AnimationClip>& outClips,
  std::string& outError,
  float bakeSampleRate = 30.0f,
  SkinnedMesh* outSkinnedMesh = nullptr);

} // namespace CustomEngine
