#pragma once

// SkinnedMesh: the renderable skin of a character imported from an FBX (see FbxImporter.h),
// bound to a Skeleton by per-vertex bone weights.
//
// Why this exists: the renderer used to draw only the PhysX collision shapes (RenderSystem.h is
// a shape debug-drawer), which is fine for the hand-authored default rig - boxes and capsules
// that happen to read as a body - but not for a character whose shapes come from a real Unreal
// PhysicsAsset: those are fat overlapping capsules, faithful to the asset and unrecognisable as
// a person. With the skin imported, the physics rig can drive the actual character mesh.
//
// Deliberate scope: linear blend skinning on the CPU, up to kMaxInfluences bones per vertex,
// positions and normals only (no UVs/materials - the renderer has no texturing). Bones the
// physics rig does not simulate (fingers, twist bones, ...) follow their nearest simulated
// ancestor rigidly, which is what SkinPose below builds.

#include <cstdint>
#include <vector>

namespace CustomEngine
{

struct Skeleton;

struct SkinnedMesh
{
  static const int kMaxInfluences = 4;

  struct Vertex
  {
    float pos[3] = { 0.0f, 0.0f, 0.0f };    // bind-pose position, mesh geometry space, metres
    float normal[3] = { 0.0f, 1.0f, 0.0f }; // bind-pose normal, same space
    int32_t joints[kMaxInfluences] = { -1, -1, -1, -1 }; // indices into Skeleton::joints
    float weights[kMaxInfluences] = { 0.0f, 0.0f, 0.0f, 0.0f }; // normalised, sum == 1
  };

  std::vector<Vertex> vertices;
  std::vector<uint32_t> indices; // triangle list

  // Per skeleton joint: the bind matrix taking a vertex from mesh geometry space into that
  // joint's own space (ufbx's skin_cluster.geometry_to_bone, unit-converted). Column-major 4x4,
  // 16 floats per joint, sized numJoints*16; jointIsSkinned[j] is false for joints no cluster
  // binds to (their entry is identity and never used).
  std::vector<float> geometryToJoint;
  std::vector<uint8_t> jointIsSkinned;

  bool empty() const { return vertices.empty() || indices.empty(); }
};

// Skinning matrices for one frame: skinMatrices[j] = jointWorldNow[j] * geometryToJoint[j].
//
// jointWorldNow is built by the caller from the physics rig (see GameLoop): a joint the rig
// simulates takes its part's live transform, and any other joint chains off its parent with its
// bind-pose local transform, so unsimulated bones ride along rigidly.
// jointWorldNow is numJoints column-major 4x4 matrices (16 floats each).
void BuildSkinMatrices(
  const SkinnedMesh& mesh,
  const float* jointWorldNow,
  std::vector<float>& outSkinMatrices);

// Linear blend skinning. outPositions/outNormals are resized to mesh.vertices.size()*3.
void SkinMesh(
  const SkinnedMesh& mesh,
  const std::vector<float>& skinMatrices,
  std::vector<float>& outPositions,
  std::vector<float>& outNormals);

} // namespace CustomEngine
