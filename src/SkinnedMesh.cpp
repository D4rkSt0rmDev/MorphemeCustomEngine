#include "SkinnedMesh.h"

#include <cmath>

namespace CustomEngine
{

namespace
{

// out = a * b, both column-major 4x4 with an implicit (0,0,0,1) bottom row.
void MulMat4(const float* a, const float* b, float* out)
{
  for (int c = 0; c < 4; ++c)
  {
    for (int r = 0; r < 3; ++r)
    {
      out[c * 4 + r] =
        a[0 * 4 + r] * b[c * 4 + 0] +
        a[1 * 4 + r] * b[c * 4 + 1] +
        a[2 * 4 + r] * b[c * 4 + 2] +
        (c == 3 ? a[3 * 4 + r] : 0.0f);
    }
    out[c * 4 + 3] = (c == 3) ? 1.0f : 0.0f;
  }
}

} // namespace

//----------------------------------------------------------------------------------------------------------------------
void BuildSkinMatrices(
  const SkinnedMesh& mesh,
  const float* jointWorldNow,
  std::vector<float>& outSkinMatrices)
{
  const size_t numJoints = mesh.jointIsSkinned.size();
  outSkinMatrices.assign(numJoints * 16, 0.0f);
  for (size_t j = 0; j < numJoints; ++j)
  {
    float* dst = &outSkinMatrices[j * 16];
    if (!mesh.jointIsSkinned[j])
    {
      dst[0] = dst[5] = dst[10] = dst[15] = 1.0f; // unused, but keep it a valid matrix
      continue;
    }
    MulMat4(&jointWorldNow[j * 16], &mesh.geometryToJoint[j * 16], dst);
  }
}

//----------------------------------------------------------------------------------------------------------------------
void SkinMesh(
  const SkinnedMesh& mesh,
  const std::vector<float>& skinMatrices,
  std::vector<float>& outPositions,
  std::vector<float>& outNormals)
{
  const size_t numVerts = mesh.vertices.size();
  outPositions.resize(numVerts * 3);
  outNormals.resize(numVerts * 3);

  const size_t numJoints = skinMatrices.size() / 16;
  for (size_t v = 0; v < numVerts; ++v)
  {
    const SkinnedMesh::Vertex& vert = mesh.vertices[v];
    float p[3] = { 0.0f, 0.0f, 0.0f };
    float n[3] = { 0.0f, 0.0f, 0.0f };
    for (int i = 0; i < SkinnedMesh::kMaxInfluences; ++i)
    {
      const int32_t j = vert.joints[i];
      const float w = vert.weights[i];
      if (j < 0 || w <= 0.0f || (size_t)j >= numJoints)
        continue;
      const float* m = &skinMatrices[(size_t)j * 16];
      for (int r = 0; r < 3; ++r)
      {
        // Rotation part for the normal, full affine for the position (rigid bones, so the
        // rotation is orthonormal and no inverse-transpose is needed).
        const float rot =
          m[0 * 4 + r] * vert.normal[0] + m[1 * 4 + r] * vert.normal[1] + m[2 * 4 + r] * vert.normal[2];
        const float pos =
          m[0 * 4 + r] * vert.pos[0] + m[1 * 4 + r] * vert.pos[1] + m[2 * 4 + r] * vert.pos[2] + m[3 * 4 + r];
        n[r] += w * rot;
        p[r] += w * pos;
      }
    }
    const float len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    const float inv = len > 1e-8f ? 1.0f / len : 0.0f;
    for (int r = 0; r < 3; ++r)
    {
      outPositions[v * 3 + r] = p[r];
      outNormals[v * 3 + r] = n[r] * inv;
    }
  }
}

} // namespace CustomEngine
