#pragma once

// AnimationClip: a baked (evenly-resampled) animation imported alongside a Skeleton
// (see FbxImporter.h). Baked rather than keeping the source keyframe curves so
// playback is a trivial array index + lerp/slerp, independent of however the
// source file expressed its curves (constant/linear/cubic, uneven spacing, etc).

#include <cstdint>
#include <string>
#include <vector>

namespace CustomEngine
{

struct JointPose
{
  float pos[3] = { 0.0f, 0.0f, 0.0f };
  float rot[4] = { 0.0f, 0.0f, 0.0f, 1.0f }; // quaternion, x y z w
  float scale[3] = { 1.0f, 1.0f, 1.0f };
};

struct AnimationClip
{
  std::string name;
  float duration = 0.0f;    // seconds
  float sampleRate = 30.0f; // frames per second the clip was baked at
  uint32_t numFrames = 0;
  uint32_t numJoints = 0; // must match the Skeleton this clip was imported alongside

  // frames[frameIndex * numJoints + jointIndex], local transform relative to the
  // joint's parent (same space as Joint::bindLocal* in Skeleton.h).
  std::vector<JointPose> frames;

  const JointPose& frame(uint32_t frameIndex, uint32_t jointIndex) const
  {
    return frames[(size_t)frameIndex * numJoints + jointIndex];
  }
};

} // namespace CustomEngine
