#pragma once

// Skeleton: a joint hierarchy imported from a scene file (currently FBX, see
// FbxImporter.h). This is plain engine-side data - no PhysX/eph:: dependency -
// meant as the foundation for later steps (retargeting onto the eph:: rig,
// skinning, playback) that are not part of this pass.

#include <cstdint>
#include <string>
#include <vector>

namespace CustomEngine
{

struct Joint
{
  std::string name;
  int32_t parentIndex = -1; // -1 = root

  // Bind-pose local transform (relative to parentIndex, or to the scene root if -1),
  // normalized to meters / right-handed Y-up on import (see FbxImporter.cpp).
  float bindLocalPos[3] = { 0.0f, 0.0f, 0.0f };
  float bindLocalRot[4] = { 0.0f, 0.0f, 0.0f, 1.0f }; // quaternion, x y z w
  float bindLocalScale[3] = { 1.0f, 1.0f, 1.0f };
};

struct Skeleton
{
  std::vector<Joint> joints; // parents always appear before their children

  int32_t findJoint(const std::string& name) const
  {
    for (size_t i = 0; i < joints.size(); ++i)
    {
      if (joints[i].name == name)
        return (int32_t)i;
    }
    return -1;
  }
};

} // namespace CustomEngine
