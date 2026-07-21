#include "FbxImporter.h"

#include "Skeleton.h"
#include "AnimationClip.h"

#include "ufbx.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace CustomEngine
{

namespace
{

std::string ToStdString(ufbx_string s)
{
  return std::string(s.data, s.length);
}

// Finds the nearest ancestor of `node` that is itself a skeleton joint (ufbx_node::bone
// set), skipping over non-bone nodes (group/null nodes, e.g. HumanIK's "Reference" node
// above Hips). Returns nullptr if there is no such ancestor (node is a root joint).
const ufbx_node* FindBoneParent(const ufbx_node* node)
{
  const ufbx_node* p = node->parent;
  while (p && !p->bone)
    p = p->parent;
  return p;
}

void SetJointLocalTransform(Joint& joint, const ufbx_transform& t)
{
  joint.bindLocalPos[0] = (float)t.translation.x;
  joint.bindLocalPos[1] = (float)t.translation.y;
  joint.bindLocalPos[2] = (float)t.translation.z;
  joint.bindLocalRot[0] = (float)t.rotation.x;
  joint.bindLocalRot[1] = (float)t.rotation.y;
  joint.bindLocalRot[2] = (float)t.rotation.z;
  joint.bindLocalRot[3] = (float)t.rotation.w;
  joint.bindLocalScale[0] = (float)t.scale.x;
  joint.bindLocalScale[1] = (float)t.scale.y;
  joint.bindLocalScale[2] = (float)t.scale.z;
}

// Local transform of `node` relative to `boneParent` (which may be several non-bone
// nodes further up the scene graph than node->parent) - computed from world matrices
// so the skipped nodes' own transforms are still accounted for correctly.
ufbx_transform LocalTransformRelativeTo(const ufbx_node* node, const ufbx_node* boneParent)
{
  if (!boneParent)
    return ufbx_matrix_to_transform(&node->node_to_world);
  const ufbx_matrix parentInv = ufbx_matrix_invert(&boneParent->node_to_world);
  const ufbx_matrix local = ufbx_matrix_mul(&parentInv, &node->node_to_world);
  return ufbx_matrix_to_transform(&local);
}

} // namespace

//----------------------------------------------------------------------------------------------------------------------
bool ImportFbx(
  const char* path,
  Skeleton& outSkeleton,
  std::vector<AnimationClip>& outClips,
  std::string& outError,
  float bakeSampleRate)
{
  outSkeleton.joints.clear();
  outClips.clear();
  outError.clear();

  ufbx_load_opts loadOpts = {};
  loadOpts.target_axes = ufbx_axes_right_handed_y_up; // match the engine (PhysX/eph:: are Y-up)
  // NOTE: NOT using ufbx_load_opts.target_unit_meters here. It only injects a compensating scale
  // into the scene root node's own transform (ufbxi_scale_units in ufbx.c multiplies
  // root_node->local_transform.scale / node_to_parent, nothing else) - verified empirically that
  // this doesn't reach ufbx_node::node_to_world the way this importer reads it: with
  // target_unit_meters=1 set, a real Unreal Mannequin FBX (unit_meters=0.01, i.e. centimeters)
  // still measured out ~163 units tall in world space instead of ~1.63 - so unit conversion is
  // done manually below instead, against scene->settings.unit_meters, which is unaffected by
  // target_unit_meters and reliably reports the file's own declared meters-per-unit.

  ufbx_error error;
  ufbx_scene* scene = ufbx_load_file(path, &loadOpts, &error);
  if (!scene)
  {
    outError = ToStdString(error.description);
    return false;
  }

  // settings.unit_meters vs settings.original_unit_meters: verified empirically these can
  // disagree within a single file (a real Maya-exported HumanIK sample: unit_meters=1.0 but
  // original_unit_meters=0.01, i.e. ufbx's own "resolved" value claims no scaling is needed while
  // the geometry is unambiguously centimetre-scale) - a genuine metadata inconsistency, not a bug
  // here. original_unit_meters matched the actual measured geometry magnitude on every real file
  // tried so far (this Maya sample and a real Unreal Mannequin export, both centimetre-scale), so
  // it - not unit_meters - is what gets used.
  const float unitScale = scene->settings.original_unit_meters > 0.0
    ? (float)scene->settings.original_unit_meters : 1.0f;

  if (std::getenv("CE_FBX_DEBUG"))
  {
    std::fprintf(stderr, "[FbxImporterDbg] settings.unit_meters=%.6f original_unit_meters=%.6f -> unitScale=%.6f\n",
      scene->settings.unit_meters, scene->settings.original_unit_meters, unitScale);
  }

  // --- Skeleton: every node with a bone attribute, reparented to skip non-bone
  // ancestors (see FindBoneParent). Scene nodes are already listed parents-before-
  // children, so a single pass is enough to keep that invariant in outSkeleton too.
  std::vector<const ufbx_node*> boneNodes;
  boneNodes.reserve(scene->nodes.count);
  for (size_t i = 0; i < scene->nodes.count; ++i)
  {
    const ufbx_node* node = scene->nodes[i];
    if (node->bone)
      boneNodes.push_back(node);
  }

  outSkeleton.joints.resize(boneNodes.size());
  for (size_t i = 0; i < boneNodes.size(); ++i)
  {
    const ufbx_node* node = boneNodes[i];
    const ufbx_node* boneParent = FindBoneParent(node);

    Joint& joint = outSkeleton.joints[i];
    joint.name = ToStdString(node->name);
    joint.parentIndex = -1;
    if (boneParent)
    {
      for (size_t p = 0; p < boneNodes.size(); ++p)
      {
        if (boneNodes[p] == boneParent)
        {
          joint.parentIndex = (int32_t)p;
          break;
        }
      }
    }
    SetJointLocalTransform(joint, LocalTransformRelativeTo(node, boneParent));
    joint.bindLocalPos[0] *= unitScale;
    joint.bindLocalPos[1] *= unitScale;
    joint.bindLocalPos[2] *= unitScale;
  }

  // --- Animation clips: one per anim stack (Maya/Max "take"), baked to evenly spaced
  // local-transform samples at bakeSampleRate.
  for (size_t s = 0; s < scene->anim_stacks.count; ++s)
  {
    const ufbx_anim_stack* stack = scene->anim_stacks[s];

    ufbx_bake_opts bakeOpts = {};
    ufbx_error bakeError;
    ufbx_baked_anim* baked = ufbx_bake_anim(scene, stack->anim, &bakeOpts, &bakeError);
    if (!baked)
      continue; // skip clips that fail to bake rather than failing the whole import

    // Diagnostic dump for "why is my clip empty/zero-length" questions: with CE_FBX_DEBUG=1,
    // print the anim stack's own declared time range plus the scene's raw curve/value counts and
    // what ufbx actually baked, so a stack with a real duration but zero curves (an exported
    // SkeletalMesh with no Animation Sequence attached - seen with a real Unreal FBX export, the
    // stack existed with 1 layer but 0 curves/baked nodes) is distinguishable from an importer bug.
    if (std::getenv("CE_FBX_DEBUG"))
    {
      std::fprintf(stderr,
        "[FbxImporterDbg] stack='%s' stack.time=[%.4f,%.4f] layers=%zu | "
        "scene.anim_stacks=%zu anim_layers=%zu anim_curves=%zu anim_values=%zu | "
        "baked.nodes=%zu baked.key_time=[%.4f,%.4f] baked.playback=[%.4f,%.4f] dur=%.4f\n",
        stack->name.data, stack->time_begin, stack->time_end, stack->layers.count,
        scene->anim_stacks.count, scene->anim_layers.count, scene->anim_curves.count, scene->anim_values.count,
        baked->nodes.count, baked->key_time_min, baked->key_time_max,
        baked->playback_time_begin, baked->playback_time_end, baked->playback_duration);
      for (size_t n = 0; n < baked->nodes.count && n < 8; ++n)
      {
        const ufbx_baked_node& bn = baked->nodes[n];
        const ufbx_node* srcNode = scene->nodes[bn.typed_id];
        std::fprintf(stderr, "  bakedNode[%zu] '%s' t=%zu r=%zu s=%zu\n",
          n, srcNode->name.data, bn.translation_keys.count, bn.rotation_keys.count, bn.scale_keys.count);
      }
    }

    // Defensive fallback, not required by anything reproduced so far: some exporters could
    // plausibly leave the anim stack's own TimeSpan properties (time_begin/time_end) at a default
    // even when the curves carry real keyframes - trust the baked keyframe range (key_time_min/max,
    // derived from the actual curve data ufbx_bake_anim resampled) over the stack's own declared
    // range when it's available, falling back to the stack's range only if there were no keys to
    // bake at all (a genuinely static/pose-only or, as above, curve-less take).
    double timeBegin = stack->time_begin;
    double timeEnd = stack->time_end;
    if (baked->key_time_max > baked->key_time_min)
    {
      timeBegin = baked->key_time_min;
      timeEnd = baked->key_time_max;
    }

    const double duration = timeEnd - timeBegin;
    const uint32_t numFrames = duration > 0.0
      ? (uint32_t)std::ceil(duration * (double)bakeSampleRate) + 1
      : 1;

    AnimationClip clip;
    clip.name = ToStdString(stack->name);
    clip.duration = (float)duration;
    clip.sampleRate = bakeSampleRate;
    clip.numFrames = numFrames;
    clip.numJoints = (uint32_t)boneNodes.size();
    clip.frames.resize((size_t)numFrames * boneNodes.size());

    for (uint32_t f = 0; f < numFrames; ++f)
    {
      const double t = timeBegin + (double)f / (double)bakeSampleRate;
      for (size_t j = 0; j < boneNodes.size(); ++j)
      {
        JointPose& pose = clip.frames[(size_t)f * boneNodes.size() + j];
        const ufbx_baked_node* bakedNode = ufbx_find_baked_node((ufbx_baked_anim*)baked, (ufbx_node*)boneNodes[j]);

        // Nodes ufbx didn't bake keyframes for (unanimated in this stack) keep the
        // Skeleton's own bind-pose local transform - not this joint's parent chain in
        // the baked data, since ufbx_evaluate_baked_* need that joint's own key list.
        const Joint& bindJoint = outSkeleton.joints[j];
        if (!bakedNode)
        {
          pose.pos[0] = bindJoint.bindLocalPos[0];
          pose.pos[1] = bindJoint.bindLocalPos[1];
          pose.pos[2] = bindJoint.bindLocalPos[2];
          pose.rot[0] = bindJoint.bindLocalRot[0];
          pose.rot[1] = bindJoint.bindLocalRot[1];
          pose.rot[2] = bindJoint.bindLocalRot[2];
          pose.rot[3] = bindJoint.bindLocalRot[3];
          pose.scale[0] = bindJoint.bindLocalScale[0];
          pose.scale[1] = bindJoint.bindLocalScale[1];
          pose.scale[2] = bindJoint.bindLocalScale[2];
          continue;
        }

        // pos is in raw ufbx (file-native) units when evaluated from baked keys, but already
        // scaled to meters when falling back to bindJoint (Skeleton was scaled by unitScale
        // above) - the unitScale multiply below must only apply to the former, hence the
        // per-branch scale (1.0 for the fallback) rather than a blanket multiply afterwards.
        const ufbx_vec3 pos = bakedNode->translation_keys.count
          ? ufbx_evaluate_baked_vec3(bakedNode->translation_keys, t)
          : ufbx_vec3{ bindJoint.bindLocalPos[0], bindJoint.bindLocalPos[1], bindJoint.bindLocalPos[2] };
        const float posScale = bakedNode->translation_keys.count ? unitScale : 1.0f;
        const ufbx_quat rot = bakedNode->rotation_keys.count
          ? ufbx_evaluate_baked_quat(bakedNode->rotation_keys, t)
          : ufbx_quat{ bindJoint.bindLocalRot[0], bindJoint.bindLocalRot[1], bindJoint.bindLocalRot[2], bindJoint.bindLocalRot[3] };
        const ufbx_vec3 scale = bakedNode->scale_keys.count
          ? ufbx_evaluate_baked_vec3(bakedNode->scale_keys, t)
          : ufbx_vec3{ bindJoint.bindLocalScale[0], bindJoint.bindLocalScale[1], bindJoint.bindLocalScale[2] };

        pose.pos[0] = (float)pos.x * posScale; pose.pos[1] = (float)pos.y * posScale; pose.pos[2] = (float)pos.z * posScale;
        pose.rot[0] = (float)rot.x; pose.rot[1] = (float)rot.y; pose.rot[2] = (float)rot.z; pose.rot[3] = (float)rot.w;
        pose.scale[0] = (float)scale.x; pose.scale[1] = (float)scale.y; pose.scale[2] = (float)scale.z;
      }
    }

    outClips.push_back(std::move(clip));
    ufbx_free_baked_anim(baked);
  }

  ufbx_free_scene(scene);
  return true;
}

} // namespace CustomEngine
