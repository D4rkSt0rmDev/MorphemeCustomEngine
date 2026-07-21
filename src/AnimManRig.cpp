#include "AnimManRig.h"

#include "Skeleton.h"
#include "T3DPhysicsAsset.h"

#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/MathUtils.h"

#include <utility>
#include <vector>

namespace CustomEngine
{

namespace
{

const float kCmToM = 0.01f;
const float kMinLimit = eph::degreesToRadians(3.0f); // avoids zero-range solver jitter, matches RigPhysX.cpp's own convention
const float kDensityKgPerM3 = 1000.0f; // human-tissue-ish, matches UE's default physical material

float EstimateMassKg(const T3DBodyShape& shape)
{
  float volumeM3 = 0.0f;
  if (shape.type == T3DBodyShape::kCapsule)
  {
    const float r = shape.radiusCm * kCmToM;
    const float halfLen = shape.halfLengthCm * kCmToM;
    volumeM3 = eph::PI * r * r * (2.0f * halfLen) + (4.0f / 3.0f) * eph::PI * r * r * r;
  }
  else if (shape.type == T3DBodyShape::kBox || shape.type == T3DBodyShape::kBoundingBoxApprox)
  {
    const float hx = shape.halfExtentsCm[0] * kCmToM;
    const float hy = shape.halfExtentsCm[1] * kCmToM;
    const float hz = shape.halfExtentsCm[2] * kCmToM;
    volumeM3 = (2.0f * hx) * (2.0f * hy) * (2.0f * hz);
  }
  return volumeM3 > 0.0f ? volumeM3 * kDensityKgPerM3 : 1.0f; // 1kg fallback if volume is degenerate
}

// Ordered (parents-before-children) list of physical bone names, starting from "pelvis", built
// purely from the .t3d constraints' own childBone/parentBone edges (i.e. exactly what the
// PhysicsAsset itself considers parent/child - no dependency on the Skeleton's topology).
std::vector<std::string> TopologicalBoneOrder(const T3DPhysicsAsset& physicsAsset)
{
  std::vector<std::string> order;
  order.push_back("pelvis");

  bool progress = true;
  while (progress)
  {
    progress = false;
    for (const T3DBody& body : physicsAsset.bodies)
    {
      bool already = false;
      for (const std::string& n : order)
        if (n == body.boneName) { already = true; break; }
      if (already)
        continue;

      const T3DConstraint* c = physicsAsset.findConstraint(body.boneName);
      if (!c)
        continue; // no joint back to a parent (shouldn't happen for a real physical body other than pelvis)

      bool parentPlaced = false;
      for (const std::string& n : order)
        if (n == c->parentBone) { parentPlaced = true; break; }

      if (parentPlaced)
      {
        order.push_back(body.boneName);
        progress = true;
      }
    }
  }

  return order;
}

} // namespace

//----------------------------------------------------------------------------------------------------------------------
AnimManRigDef::AnimManRigDef(const Skeleton& skeleton, const T3DPhysicsAsset& physicsAsset,
  const float rootWorldOffset[3])
{
  // The base RigPhysXDef() constructor that just ran unconditionally builds Fred's 19-part rig
  // into m_parts/m_joints - discard that before building AnimMan's from scratch. m_parts,
  // m_joints, m_rootPartIndex and addPart()/computeBindPoseData() are protected members of
  // RigPhysXDef (epinephrine/rig/RigPhysX.h), reachable here because this is a subclass -
  // deliberately not touching RigPhysXDef itself so Fred's rig stays exactly as-is.
  m_parts.clear();
  m_joints.clear();
  m_rootPartIndex = 0;

  const std::vector<std::string> order = TopologicalBoneOrder(physicsAsset);
  m_boneNames = order; // fully populated once, before any addPart() call takes a c_str() into it -
                        // see the "stays alive" note in AnimManRig.h; never modified again below.

  // physicalChildOf[boneName] = the bone's single physical child, if it has exactly one -
  // used to orient that bone's capsule bone-to-child (see header comment).
  std::vector<std::pair<std::string, std::string>> singleChild; // (parent, child) where parent has exactly 1 child
  {
    std::vector<std::pair<std::string, int>> childCount; // (parentName, count)
    for (const T3DConstraint& c : physicsAsset.constraints)
    {
      bool found = false;
      for (auto& pc : childCount)
      {
        if (pc.first == c.parentBone) { ++pc.second; found = true; break; }
      }
      if (!found)
        childCount.push_back({ c.parentBone, 1 });
    }
    for (const T3DConstraint& c : physicsAsset.constraints)
    {
      for (const auto& pc : childCount)
      {
        if (pc.first == c.parentBone && pc.second == 1)
          singleChild.push_back({ c.parentBone, c.childBone });
      }
    }
  }
  auto findSingleChild = [&](const std::string& parent) -> const std::string*
  {
    for (const auto& pc : singleChild)
      if (pc.first == parent)
        return &pc.second;
    return nullptr;
  };

  // orderToPartIndex[i] = the m_parts index bone order[i] ended up at, or -1 if it was skipped
  // (missing shape/bind-pose data) - addPart() appends sequentially, so this can differ from i
  // once anything is skipped, and a child must reference its parent's *m_parts* index, not its
  // `order` index.
  std::vector<int32_t> orderToPartIndex(order.size(), -1);

  for (size_t i = 0; i < order.size(); ++i)
  {
    const std::string& boneName = order[i];
    const T3DBody* body = physicsAsset.findBody(boneName);
    const int32_t skelIdx = skeleton.findJoint(boneName);
    if (!body || skelIdx < 0)
      continue; // no shape data or no bind-pose data for this bone - skip it

    int32_t realParentIndex = -1;
    if (i > 0)
    {
      const T3DConstraint* c = physicsAsset.findConstraint(boneName);
      if (c)
      {
        for (size_t p = 0; p < i; ++p)
        {
          if (order[p] == c->parentBone) { realParentIndex = orderToPartIndex[p]; break; }
        }
      }
      if (realParentIndex < 0)
        continue; // parent missing or itself skipped - can't attach this bone, skip it too
    }

    const Joint& skelJoint = skeleton.joints[(size_t)skelIdx];
    eph::Vector3 localPos(skelJoint.bindLocalPos[0], skelJoint.bindLocalPos[1], skelJoint.bindLocalPos[2]);
    if (i == 0 && rootWorldOffset)
    {
      // RigPhysX::build() uses the root part's localBindPose directly as its world spawn
      // transform (parentIndex < 0 case) - see RigPhysX.cpp - so this is where a spawn offset
      // has to be applied.
      localPos.x += rootWorldOffset[0];
      localPos.y += rootWorldOffset[1];
      localPos.z += rootWorldOffset[2];
    }

    // Shape: capsule/box/box-approx, sized from the .t3d, oriented bone-to-single-child.
    eph::RigPhysXDef::PartShape::Type shapeType = eph::RigPhysXDef::PartShape::kBox;
    eph::Vector3 shapeDims(eph::Vector3::InitZero);
    if (body->shape.type == T3DBodyShape::kCapsule)
    {
      shapeType = eph::RigPhysXDef::PartShape::kCapsule;
      shapeDims = eph::Vector3(body->shape.radiusCm * kCmToM, body->shape.halfLengthCm * kCmToM, 0.0f);
    }
    else
    {
      shapeType = eph::RigPhysXDef::PartShape::kBox;
      shapeDims = eph::Vector3(
        body->shape.halfExtentsCm[0] * kCmToM,
        body->shape.halfExtentsCm[1] * kCmToM,
        body->shape.halfExtentsCm[2] * kCmToM);
    }

    eph::Quat shapeLocalRot(eph::Quat::kIdentity);
    eph::Vector3 shapeLocalPos(eph::Vector3::InitZero);
    if (const std::string* child = findSingleChild(boneName))
    {
      const int32_t childSkelIdx = skeleton.findJoint(*child);
      if (childSkelIdx >= 0)
      {
        const Joint& childJoint = skeleton.joints[(size_t)childSkelIdx];
        eph::Vector3 childDir(childJoint.bindLocalPos[0], childJoint.bindLocalPos[1], childJoint.bindLocalPos[2]);
        const float dist = childDir.magnitude();
        if (dist > 1e-5f)
        {
          childDir = childDir * (1.0f / dist);
          shapeLocalRot.forRotation(eph::Vector3XAxis(), childDir);
          shapeLocalPos = childDir * (dist * 0.5f);
        }
      }
    }
    if (shapeLocalPos.magnitudeSquared() < 1e-10f)
    {
      // No single-child alignment available (leaf or fork) - offset along local X by the
      // shape's own half-height/half-extent so it doesn't sit exactly on the joint origin.
      const float offset = (shapeType == eph::RigPhysXDef::PartShape::kCapsule) ? shapeDims.y : shapeDims.x;
      shapeLocalPos = eph::Vector3XAxis() * offset;
    }

    const float mass = body->massKgOverride > 0.0f ? body->massKgOverride : EstimateMassKg(body->shape);

    float twistLow = -kMinLimit, twistHigh = kMinLimit, swing1 = kMinLimit, swing2 = kMinLimit;
    if (const T3DConstraint* c = physicsAsset.findConstraint(boneName))
    {
      if (!c->twistLocked)
      {
        const float t = eph::degreesToRadians(c->twistLimitDeg);
        twistLow = -t; twistHigh = t;
      }
      if (!c->swing1Locked)
        swing1 = eph::degreesToRadians(c->swing1LimitDeg);
      if (!c->swing2Locked)
        swing2 = eph::degreesToRadians(c->swing2LimitDeg);
    }

    addPart(
      m_boneNames[i].c_str(), // stable for this object's lifetime - see AnimManRig.h
      realParentIndex,
      localPos,
      shapeType,
      shapeDims,
      shapeLocalPos,
      shapeLocalRot,
      mass,
      twistLow, twistHigh, swing1, swing2);

    orderToPartIndex[i] = (int32_t)m_parts.size() - 1;
  }

  computeBindPoseData();
}

} // namespace CustomEngine
