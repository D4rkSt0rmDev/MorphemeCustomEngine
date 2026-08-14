#include "AnimManRig.h"

#include "Skeleton.h"
#include "T3DPhysicsAsset.h"

#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/MathUtils.h"
#include "epinephrine/math/RNG.h"

#include <utility>
#include <vector>

namespace CustomEngine
{

namespace
{

const float kCmToM = 0.01f;
const float kMinLimit = eph::degreesToRadians(3.0f); // avoids zero-range solver jitter, matches RigPhysX.cpp's own convention
// Hip extension (thigh backwards past vertical) for the active-balance limit adaptation - the
// default rig authors 0.50 rad for the same joint; anatomically it is ~20 degrees.
const float kHipExtensionLimit = eph::degreesToRadians(20.0f);
const float kDensityKgPerM3 = 1000.0f; // human-tissue-ish, matches UE's default physical material

float EstimateMassKg(const T3DBodyShape& shape)
{
  float volumeM3 = 0.0f;
  if (shape.hullVolumeCm3 > 0.0f)
  {
    // Convex hull: its real volume, not the AABB the collision shape is approximated by. The
    // AnimMan foot hull fills only ~45% of its own AABB, so the box would make each foot 2.4x
    // heavier than a real one (a heavy foot is a sluggish swing leg and a weak ankle strategy).
    volumeM3 = shape.hullVolumeCm3 * (kCmToM * kCmToM * kCmToM);
  }
  else if (shape.type == T3DBodyShape::kCapsule)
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

// A signed axis permutation (change of basis between UE's left-handed frames and the
// engine's right-handed ones). m[row][col]: out[row] = m[row][col] * in[col], with exactly
// one non-zero (+-1) per row and column.
struct BasisMap
{
  float m[3][3];
};

eph::Vector3 ApplyMap(const BasisMap& g, const eph::Vector3& v)
{
  return eph::Vector3(
    g.m[0][0] * v.x + g.m[0][1] * v.y + g.m[0][2] * v.z,
    g.m[1][0] * v.x + g.m[1][1] * v.y + g.m[1][2] * v.z,
    g.m[2][0] * v.x + g.m[2][1] * v.y + g.m[2][2] * v.z);
}

void Mul3x3(const float a[3][3], const float b[3][3], float out[3][3])
{
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
}

// UE FRotator (degrees; Roll about X, Pitch about Y, Yaw about Z, left-handed) as a 3x3
// rotation matrix: R = Rz(Yaw) * Ry(Pitch) * Rx(Roll), with UE's left-handed axis rotations.
void UERotatorToMatrix(float pitchDeg, float yawDeg, float rollDeg, float out[3][3])
{
  const float cp = cosf(eph::degreesToRadians(pitchDeg)), sp = sinf(eph::degreesToRadians(pitchDeg));
  const float cy = cosf(eph::degreesToRadians(yawDeg)),   sy = sinf(eph::degreesToRadians(yawDeg));
  const float cr = cosf(eph::degreesToRadians(rollDeg)),  sr = sinf(eph::degreesToRadians(rollDeg));
  const float rx[3][3] = { {1, 0, 0}, {0, cr, sr}, {0, -sr, cr} };
  const float ry[3][3] = { {cp, 0, -sp}, {0, 1, 0}, {sp, 0, cp} };
  const float rz[3][3] = { {cy, sy, 0}, {-sy, cy, 0}, {0, 0, 1} };
  float tmp[3][3];
  Mul3x3(rz, ry, tmp);
  Mul3x3(tmp, rx, out);
}

// R' = G * R * G^T (change of basis; G^T == G^-1 for a signed permutation).
void ConjugateRotation(const BasisMap& g, const float r[3][3], float out[3][3])
{
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
    {
      out[i][j] = 0.0f;
      for (int k = 0; k < 3; ++k)
        for (int l = 0; l < 3; ++l)
          out[i][j] += g.m[i][k] * r[k][l] * g.m[j][l];
    }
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

// Is `worldPoint` inside this part's primary shape? `worldToShape` is the inverse of the shape's
// bind-pose world transform (precomputed by the caller - this runs ~1.6M times at startup).
bool pointInPartShape(const eph::Matrix34& worldToShape, const eph::RigPhysXDef::PartShape& shape,
  const eph::Vector3& worldPoint)
{
  eph::Vector3 p;
  worldToShape.transformVector(worldPoint, p);

  switch (shape.type)
  {
    case eph::RigPhysXDef::PartShape::kSphere:
      return p.magnitudeSquared() <= shape.dimensions.x * shape.dimensions.x;
    case eph::RigPhysXDef::PartShape::kCapsule:
    {
      // Capsule along local X: dimensions = (radius, half height, -).
      const float r = shape.dimensions.x;
      const float halfH = shape.dimensions.y;
      const float x = p.x < -halfH ? p.x + halfH : (p.x > halfH ? p.x - halfH : 0.0f);
      return x * x + p.y * p.y + p.z * p.z <= r * r;
    }
    case eph::RigPhysXDef::PartShape::kBox:
    default:
      return fabsf(p.x) <= shape.dimensions.x && fabsf(p.y) <= shape.dimensions.y &&
             fabsf(p.z) <= shape.dimensions.z;
  }
}

// A uniformly distributed point inside the shape, in world space. `shapeWorld` is the shape's
// bind-pose world transform.
eph::Vector3 samplePointInPartShape(const eph::Matrix34& shapeWorld,
  const eph::RigPhysXDef::PartShape& shape, eph::RNG& rng)
{
  eph::Vector3 local(eph::Vector3::InitZero);
  if (shape.type == eph::RigPhysXDef::PartShape::kBox)
  {
    local.set(
      (rng.genFloat() * 2.0f - 1.0f) * shape.dimensions.x,
      (rng.genFloat() * 2.0f - 1.0f) * shape.dimensions.y,
      (rng.genFloat() * 2.0f - 1.0f) * shape.dimensions.z);
  }
  else
  {
    // Capsule/sphere: rejection-sample its bounding box. At worst ~2x the work of an analytic
    // sampler for a sphere, and much harder to get subtly wrong.
    const float r = shape.dimensions.x;
    const float halfH =
      (shape.type == eph::RigPhysXDef::PartShape::kCapsule) ? shape.dimensions.y : 0.0f;
    for (int attempt = 0; attempt < 64; ++attempt)
    {
      local.set(
        (rng.genFloat() * 2.0f - 1.0f) * (halfH + r),
        (rng.genFloat() * 2.0f - 1.0f) * r,
        (rng.genFloat() * 2.0f - 1.0f) * r);
      const float x = local.x < -halfH ? local.x + halfH : (local.x > halfH ? local.x - halfH : 0.0f);
      if (x * x + local.y * local.y + local.z * local.z <= r * r)
        break;
    }
  }

  eph::Vector3 world;
  shapeWorld.transformVector(local, world);
  return world;
}

const uint32_t kSharedVolumeSamples = 4000; // per part; this only has to settle a mass ratio

} // namespace

//----------------------------------------------------------------------------------------------------------------------
void AnimManRigDef::correctSharedVolumes(const std::vector<bool>& massIsAuthored)
{
  if (m_parts.size() < 2)
    return;

  // Each shape's bind-pose world transform and its inverse, in a common frame. Part frames are
  // world-aligned at the bind pose (RigPhysXDef convention), so the part's bind TM takes the
  // shape's localPose the rest of the way.
  std::vector<eph::Matrix34> shapeWorld(m_parts.size());
  std::vector<eph::Matrix34> worldToShape(m_parts.size());
  for (size_t i = 0; i < m_parts.size(); ++i)
  {
    shapeWorld[i] = m_parts[i].shape.localPose;
    shapeWorld[i].multiply(getBindPoseTM((uint32_t)i));
    worldToShape[i] = shapeWorld[i];
    worldToShape[i].invertFast();
  }

  eph::RNG rng(0x5EED1234u); // fixed seed: the masses must be identical run to run
  const bool debug = ::getenv("CE_ANIMMAN_DEBUG") != nullptr;

  // Credits are computed against the *original* masses, then applied together, so a part's
  // correction doesn't depend on whether its neighbour has been corrected yet.
  std::vector<float> credit(m_parts.size(), 1.0f);
  for (size_t i = 0; i < m_parts.size(); ++i)
  {
    if (i < massIsAuthored.size() && massIsAuthored[i])
      continue; // the asset stated this mass; don't second-guess it

    double creditSum = 0.0;
    uint32_t selfMisses = 0;
    for (uint32_t s = 0; s < kSharedVolumeSamples; ++s)
    {
      const eph::Vector3 point = samplePointInPartShape(shapeWorld[i], m_parts[i].shape, rng);
      int owners = 0;
      for (size_t j = 0; j < m_parts.size(); ++j)
      {
        if (pointInPartShape(worldToShape[j], m_parts[j].shape, point))
          ++owners;
      }
      if (!pointInPartShape(worldToShape[i], m_parts[i].shape, point))
        ++selfMisses; // sampler and containment test disagree - would silently skew the credit
      creditSum += (owners > 0) ? 1.0 / (double)owners : 1.0;
    }
    credit[i] = (float)(creditSum / (double)kSharedVolumeSamples);
    if (selfMisses > 0)
    {
      std::printf("[AnimManRig] WARNING: %s shared-volume sampler missed its own shape %u/%u "
        "times\n", m_parts[i].name, selfMisses, kSharedVolumeSamples);
    }
  }

  for (size_t i = 0; i < m_parts.size(); ++i)
  {
    m_parts[i].mass *= credit[i];
    if (debug)
    {
      std::printf("[AnimManDbg] %-12s shared-volume credit %.3f -> %.2fkg (pre-normalise)\n",
        m_parts[i].name, (double)credit[i], (double)m_parts[i].mass);
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
AnimManRigDef::AnimManRigDef(const Skeleton& skeleton, const T3DPhysicsAsset& physicsAsset,
  const float rootWorldOffset[3], bool adaptLimitsForActiveBalance)
{
  // The base RigPhysXDef() constructor that just ran unconditionally builds Fred's 19-part rig
  // into m_parts/m_joints - discard that before building AnimMan's from scratch. m_parts,
  // m_joints, m_rootPartIndex and addPart()/computeBindPoseData() are protected members of
  // RigPhysXDef (epinephrine/rig/RigPhysX.h), reachable here because this is a subclass -
  // deliberately not touching RigPhysXDef itself so Fred's rig stays exactly as-is.
  m_parts.clear();
  m_joints.clear();
  m_rootPartIndex = 0;

  // Drive spring radius tuned with the CE_BALANCE_TEST push sweep on this rig (2026-08-11):
  // 0.5 is the sweet spot - 0.4 (Fred's default) loses the t=10s push at CE_PUSH=2.0 after a
  // 3s fight (steps too slow to catch the COM), 0.6 falls immediately. Damping stays at the
  // default 0.2.
  driveSpringRadius = 0.5f;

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

  // Skeleton bone world transforms (engine frame: RH, Y-up, metres) for the bind pose.
  const size_t numSkelJoints = skeleton.joints.size();
  std::vector<eph::Vector3> boneWorldPos(numSkelJoints, eph::Vector3(eph::Vector3::InitZero));
  std::vector<eph::Quat> boneWorldRot(numSkelJoints, eph::Quat(eph::Quat::kIdentity));
  for (size_t i = 0; i < numSkelJoints; ++i)
  {
    const Joint& j = skeleton.joints[i];
    const eph::Quat localRot(j.bindLocalRot[0], j.bindLocalRot[1], j.bindLocalRot[2], j.bindLocalRot[3]);
    const eph::Vector3 localPos(j.bindLocalPos[0], j.bindLocalPos[1], j.bindLocalPos[2]);
    if (j.parentIndex < 0)
    {
      boneWorldPos[i] = localPos;
      boneWorldRot[i] = localRot;
    }
    else
    {
      boneWorldRot[i] = boneWorldRot[j.parentIndex] * localRot;
      eph::Vector3 rotated;
      boneWorldRot[j.parentIndex].rotateVector(localPos, rotated);
      boneWorldPos[i] = boneWorldPos[j.parentIndex] + rotated;
    }
  }

  // The .t3d's shape/anchor data is in each bone's own UE frame (left-handed, centimetres).
  // A LH->RH change of basis is a signed axis permutation with determinant -1, but which one
  // depends on the exporter's conventions - so don't guess: evaluate all 24 and keep the one
  // that makes every joint anchor coincide in world space (Pos1 is in the child bone's frame,
  // Pos2 in the parent's; both describe the same physical point).
  BasisMap ueToEngine = {};
  ueToEngine.m[0][0] = ueToEngine.m[1][1] = ueToEngine.m[2][2] = 1.0f;
  float bestAvgAnchorError = 1e9f;
  {
    static const int perms[6][3] =
      { {0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0} };
    for (int pi = 0; pi < 6; ++pi)
    {
      const int* p = perms[pi];
      const int inversions =
        (p[0] > p[1]) + (p[0] > p[2]) + (p[1] > p[2]);
      const float permSign = (inversions % 2 == 0) ? 1.0f : -1.0f;
      for (int si = 0; si < 8; ++si)
      {
        const float s[3] = { (si & 1) ? -1.0f : 1.0f, (si & 2) ? -1.0f : 1.0f, (si & 4) ? -1.0f : 1.0f };
        if (permSign * s[0] * s[1] * s[2] > 0.0f)
          continue; // determinant +1 is a proper rotation, not a LH->RH change of basis
        BasisMap g = {};
        for (int row = 0; row < 3; ++row)
          g.m[row][p[row]] = s[row];

        float totalError = 0.0f;
        int32_t numInformative = 0;
        for (const T3DConstraint& c : physicsAsset.constraints)
        {
          const eph::Vector3 pos1(c.pos1Cm[0], c.pos1Cm[1], c.pos1Cm[2]);
          const eph::Vector3 pos2(c.pos2Cm[0], c.pos2Cm[1], c.pos2Cm[2]);
          if (pos1.magnitudeSquared() < 1.0f && pos2.magnitudeSquared() < 1.0f)
            continue; // both at the bone origin (cm^2 < 1) - no information about the basis
          const int32_t childIdx = skeleton.findJoint(c.childBone);
          const int32_t parentIdx = skeleton.findJoint(c.parentBone);
          if (childIdx < 0 || parentIdx < 0)
            continue;
          eph::Vector3 a1, a2;
          const eph::Vector3 m1 = ApplyMap(g, pos1) * kCmToM;
          const eph::Vector3 m2 = ApplyMap(g, pos2) * kCmToM;
          boneWorldRot[childIdx].rotateVector(m1, a1);
          boneWorldRot[parentIdx].rotateVector(m2, a2);
          a1 += boneWorldPos[childIdx];
          a2 += boneWorldPos[parentIdx];
          totalError += (a1 - a2).magnitude();
          ++numInformative;
        }
        if (numInformative == 0)
          continue;
        const float avgError = totalError / numInformative;
        if (avgError < bestAvgAnchorError)
        {
          bestAvgAnchorError = avgError;
          ueToEngine = g;
        }
      }
    }
  }
  std::printf(
    "[AnimManRig] UE->engine basis map from constraint anchors: avg anchor error %.4fm over "
    "|%0.1f %0.1f %0.1f; %0.1f %0.1f %0.1f; %0.1f %0.1f %0.1f|\n",
    (double)bestAvgAnchorError,
    (double)ueToEngine.m[0][0], (double)ueToEngine.m[0][1], (double)ueToEngine.m[0][2],
    (double)ueToEngine.m[1][0], (double)ueToEngine.m[1][1], (double)ueToEngine.m[1][2],
    (double)ueToEngine.m[2][0], (double)ueToEngine.m[2][1], (double)ueToEngine.m[2][2]);
  // A winning map should make the anchors coincide to within a centimetre or so; anything
  // worse means the .t3d and the FBX skeleton disagree in some way this simple model doesn't
  // capture - then the old bone-to-child heuristic is the safer fallback.
  const bool useT3DShapeTransforms = bestAvgAnchorError < 0.05f;
  if (!useT3DShapeTransforms)
  {
    std::printf("[AnimManRig] WARNING: anchor error too high, falling back to bone-to-child "
      "shape orientation heuristic\n");
  }

  // orderToPartIndex[i] = the m_parts index bone order[i] ended up at, or -1 if it was skipped
  // (missing shape/bind-pose data) - addPart() appends sequentially, so this can differ from i
  // once anything is skipped, and a child must reference its parent's *m_parts* index, not its
  // `order` index.
  std::vector<int32_t> orderToPartIndex(order.size(), -1);
  // Parallel to m_parts: true where the mass came from the asset rather than from shape volume
  // (see the shared-volume correction after the loop).
  std::vector<bool> massIsAuthored;

  for (size_t i = 0; i < order.size(); ++i)
  {
    const std::string& boneName = order[i];
    const T3DBody* body = physicsAsset.findBody(boneName);
    const int32_t skelIdx = skeleton.findJoint(boneName);
    if (!body || skelIdx < 0)
      continue; // no shape data or no bind-pose data for this bone - skip it

    int32_t realParentIndex = -1;
    const T3DConstraint* parentConstraint = nullptr;
    if (i > 0)
    {
      parentConstraint = physicsAsset.findConstraint(boneName);
      if (parentConstraint)
      {
        for (size_t p = 0; p < i; ++p)
        {
          if (order[p] == parentConstraint->parentBone) { realParentIndex = orderToPartIndex[p]; break; }
        }
      }
      if (realParentIndex < 0)
        continue; // parent missing or itself skipped - can't attach this bone, skip it too
    }

    // Part local bind position. RigPhysXDef's convention is identity-rotated part frames at the
    // bind pose, so the local position must be the delta of *world* bind positions - the raw
    // FBX bindLocalPos is expressed in the parent bone's own (rotated, X-along-the-bone on the
    // UE Mannequin) frame, and chaining it directly scrambles the whole pose (spine/legs ending
    // up horizontal - caught by the eph balance test, invisible in the passive drop test).
    const int32_t parentSkelIdx =
      parentConstraint ? skeleton.findJoint(parentConstraint->parentBone) : -1;
    if (i > 0 && parentSkelIdx < 0)
      continue; // no bind-pose data for the physical parent bone - can't place this part
    eph::Vector3 localPos = (i == 0)
      ? boneWorldPos[(size_t)skelIdx]
      : boneWorldPos[(size_t)skelIdx] - boneWorldPos[(size_t)parentSkelIdx];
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

    // Shape local placement: the real transform from the PhysicsAsset (converted UE->engine
    // with the anchor-validated basis map), or the bone-to-child heuristic as a fallback.
    eph::Quat shapeLocalRot(eph::Quat::kIdentity);
    eph::Vector3 shapeLocalPos(eph::Vector3::InitZero);
    if (useT3DShapeTransforms && body->shape.hasTransform)
    {
      const eph::Vector3 centerCm(
        body->shape.centerCm[0], body->shape.centerCm[1], body->shape.centerCm[2]);
      shapeLocalPos = ApplyMap(ueToEngine, centerCm) * kCmToM;
      if (body->shape.type != T3DBodyShape::kBoundingBoxApprox)
      {
        float rotUE[3][3], rotEngine[3][3];
        UERotatorToMatrix(body->shape.rotPitchDeg, body->shape.rotYawDeg, body->shape.rotRollDeg, rotUE);
        ConjugateRotation(ueToEngine, rotUE, rotEngine);
        eph::Matrix34 shapeTM(eph::Matrix34::kIdentity);
        shapeTM.r[0] = eph::Vector3(rotEngine[0][0], rotEngine[1][0], rotEngine[2][0]);
        shapeTM.r[1] = eph::Vector3(rotEngine[0][1], rotEngine[1][1], rotEngine[2][1]);
        shapeTM.r[2] = eph::Vector3(rotEngine[0][2], rotEngine[1][2], rotEngine[2][2]);
        shapeLocalRot = shapeTM.toQuat();
        if (body->shape.type == T3DBodyShape::kCapsule)
        {
          // Canonical-axis fix: UE Sphyl capsules are Z-axis-canonical while RigPhysXDef
          // capsules (PhysX) are X-axis-canonical, so compose the element rotation with a
          // Z->X rotation (verified against the .t3d: bone-aligned capsules come with
          // ~+-90deg element rotations, and visually against the rendered rig).
          static const eph::Quat kCapsuleAxisFix(
            eph::Vector3YAxis(), eph::degreesToRadians(-90.0f));
          shapeLocalRot = shapeLocalRot * kCapsuleAxisFix;
        }
      }
      // (the convex AABB approximation is axis-aligned in the bone frame, so identity rotation)
    }
    else
    {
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
    }

    // UE only honours MassInKgOverride when bOverrideMass is set; otherwise the mass comes from
    // shape volume x density. This asset has both mismatches: the upper arms carry a 1.5kg
    // override *without* the flag (UE ignores it - taking it made each upper arm 2.4x too light,
    // i.e. the whole arm 2.3kg against a real ~3.8kg, which is why arm-driven balance and reach
    // were weak), and the pelvis/spine bodies set the flag with the value omitted (the exporter
    // drops properties left at their default, so there is no authored number to use) - those
    // fall through to the volume estimate, which is what UE computed for them anyway.
    const bool useAuthoredMass = body->overrideMass && body->massKgOverride > 0.0f;
    float mass = useAuthoredMass ? body->massKgOverride : EstimateMassKg(body->shape);
    massIsAuthored.push_back(useAuthoredMass);

    // The shape placement above is expressed in the bone's own (rotated) frame - both the
    // anchor-validated .t3d transform and the bone-to-child heuristic. The part frame sits at
    // the same world position but with identity rotation (RigPhysXDef convention), so rotate
    // the placement by the bone's world rotation to bring it into the part frame.
    eph::Vector3 shapePartPos;
    boneWorldRot[(size_t)skelIdx].rotateVector(shapeLocalPos, shapePartPos);
    const eph::Quat shapePartRot = boneWorldRot[(size_t)skelIdx] * shapeLocalRot;

    // Additional shape elements of the same body (e.g. spine_03's upper-chest capsule), same
    // conversion as the primary shape: .t3d Center/Rotation in the bone's UE frame ->
    // anchor-validated basis map -> capsule canonical-axis fix -> part frame. Skipped when the
    // heuristic fallback is active (it has nothing sensible to place extra elements with).
    std::vector<eph::RigPhysXDef::PartShape> extraPartShapes;
    if (useT3DShapeTransforms)
    {
      for (const T3DBodyShape& extra : body->extraShapes)
      {
        if (extra.type != T3DBodyShape::kCapsule || !extra.hasTransform)
          continue; // only capsule extras are captured by the parser
        eph::RigPhysXDef::PartShape extraShape;
        extraShape.type = eph::RigPhysXDef::PartShape::kCapsule;
        extraShape.dimensions = eph::Vector3(extra.radiusCm * kCmToM, extra.halfLengthCm * kCmToM, 0.0f);
        const eph::Vector3 centerCm(extra.centerCm[0], extra.centerCm[1], extra.centerCm[2]);
        const eph::Vector3 extraLocalPos = ApplyMap(ueToEngine, centerCm) * kCmToM;
        float rotUE[3][3], rotEngine[3][3];
        UERotatorToMatrix(extra.rotPitchDeg, extra.rotYawDeg, extra.rotRollDeg, rotUE);
        ConjugateRotation(ueToEngine, rotUE, rotEngine);
        eph::Matrix34 extraTM(eph::Matrix34::kIdentity);
        extraTM.r[0] = eph::Vector3(rotEngine[0][0], rotEngine[1][0], rotEngine[2][0]);
        extraTM.r[1] = eph::Vector3(rotEngine[0][1], rotEngine[1][1], rotEngine[2][1]);
        extraTM.r[2] = eph::Vector3(rotEngine[0][2], rotEngine[1][2], rotEngine[2][2]);
        static const eph::Quat kCapsuleAxisFix(
          eph::Vector3YAxis(), eph::degreesToRadians(-90.0f));
        const eph::Quat extraLocalRot = extraTM.toQuat() * kCapsuleAxisFix;
        eph::Vector3 extraPartPos;
        boneWorldRot[(size_t)skelIdx].rotateVector(extraLocalPos, extraPartPos);
        extraShape.localPose = eph::Matrix34(boneWorldRot[(size_t)skelIdx] * extraLocalRot, extraPartPos);
        // Garnish capsule: see PartShape::collideWithRigParts. Mass/inertia deliberately NOT
        // extended with it (kept from the primary shape only) so the tuned dynamics don't move.
        extraShape.collideWithRigParts = false;
        extraPartShapes.push_back(extraShape);
      }
    }
    else if (!body->extraShapes.empty())
    {
      std::printf("[AnimManRig] WARNING: %s has %zu extra shape element(s), dropped with the "
        "heuristic fallback\n", boneName.c_str(), body->extraShapes.size());
    }

    float twistLow = -kMinLimit, twistHigh = kMinLimit, swing1 = kMinLimit, swing2 = kMinLimit;
    if (const T3DConstraint* c = physicsAsset.findConstraint(boneName))
    {
      if (useT3DShapeTransforms)
      {
        // UE expresses the angular limits in the constraint frame: twist about its X (PriAxis),
        // swing2 about its Y (SecAxis), swing1 about its Z (Pri x Sec). The rig's D6 joints use
        // identity part frames instead (Fred convention), so on the engine side the limit axes
        // are fixed: twist about world X, swing1 about world Y, swing2 about world Z - and the
        // UE limits must be reassigned to whichever engine axis their constraint axis actually
        // aligns with in world space. Without this remap, e.g. the knee's 60-degree flexion
        // (a swing1 about the bone frame's Z, which is the lateral world axis) lands on the
        // engine's swing1 (world Y - a sideways wobble) while the anatomical flexion axis
        // (world X = engine twist) stays locked at the .t3d's twist value, and the IK cannot
        // flex the knee at all (the character tips over with rigid legs).
        const eph::Vector3 priUE(c->priAxis1[0], c->priAxis1[1], c->priAxis1[2]);
        const eph::Vector3 secUE(c->secAxis1[0], c->secAxis1[1], c->secAxis1[2]);
        eph::Vector3 pri = ApplyMap(ueToEngine, priUE);
        eph::Vector3 sec = ApplyMap(ueToEngine, secUE);
        if (pri.magnitudeSquared() > 1e-8f && sec.magnitudeSquared() > 1e-8f)
        {
          pri.normalise();
          sec = sec - pri * sec.dot(pri);
          sec.normalise();
          eph::Vector3 third;
          third.cross(pri, sec);
          // (limits are symmetric, so the handedness flip of the det=-1 basis map on the cross
          // product is irrelevant - only the axis directions matter)
          eph::Vector3 constraintAxisW[3]; // 0=pri (UE twist), 1=sec (UE swing2), 2=pri x sec (UE swing1)
          boneWorldRot[(size_t)skelIdx].rotateVector(pri, constraintAxisW[0]);
          boneWorldRot[(size_t)skelIdx].rotateVector(sec, constraintAxisW[1]);
          boneWorldRot[(size_t)skelIdx].rotateVector(third, constraintAxisW[2]);
          const float ueLimitRad[3] = {
            eph::degreesToRadians(c->twistLimitDeg),
            eph::degreesToRadians(c->swing2LimitDeg),
            eph::degreesToRadians(c->swing1LimitDeg) };
          const bool ueLocked[3] = { c->twistLocked, c->swing2Locked, c->swing1Locked };
          static const eph::Vector3 engineAxis[3] =
            { eph::Vector3XAxis(), eph::Vector3YAxis(), eph::Vector3ZAxis() };
          // Greedy axis matching (both frames are orthonormal, so this finds the permutation).
          int assign[3] = { -1, -1, -1 }; // engine axis (0=X/twist, 1=Y/swing1, 2=Z/swing2) -> constraint axis
          bool used[3] = { false, false, false };
          for (int e = 0; e < 3; ++e)
          {
            float bestDot = -1.0f;
            for (int a = 0; a < 3; ++a)
            {
              if (used[a])
                continue;
              const float d = fabsf(engineAxis[e].dot(constraintAxisW[a]));
              if (d > bestDot)
              {
                bestDot = d;
                assign[e] = a;
              }
            }
            used[assign[e]] = true;
          }
          if (!ueLocked[assign[0]])
          {
            twistLow = -ueLimitRad[assign[0]];
            twistHigh = ueLimitRad[assign[0]];
          }
          if (!ueLocked[assign[1]])
            swing1 = ueLimitRad[assign[1]];
          if (!ueLocked[assign[2]])
            swing2 = ueLimitRad[assign[2]];
          if (::getenv("CE_ANIMMAN_DEBUG"))
          {
            std::printf("[AnimManDbg] %-12s limits: twist=[%.0f,%.0f] swing1=%.0f swing2=%.0f (deg, engine axes; ue t/s1/s2=%.0f/%.0f/%.0f locked=%d%d%d)\n",
              boneName.c_str(),
              (double)eph::radiansToDegrees(twistLow), (double)eph::radiansToDegrees(twistHigh),
              (double)eph::radiansToDegrees(swing1), (double)eph::radiansToDegrees(swing2),
              (double)c->twistLimitDeg, (double)c->swing1LimitDeg, (double)c->swing2LimitDeg,
              (int)c->twistLocked, (int)c->swing1Locked, (int)c->swing2Locked);
          }
        }
      }
      else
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

      // Ankle unlock for actively-balanced rigs (see AnimManRig.h): the .t3d locks the foot
      // constraints completely, which makes the eph balance network drag the feet flat along
      // the ground instead of stepping. Give fully-locked foot joints Fred's ankle limits.
      if (adaptLimitsForActiveBalance && boneName.compare(0, 4, "foot") == 0 &&
          c->twistLocked && c->swing1Locked && c->swing2Locked)
      {
        twistLow = -0.6f; twistHigh = 0.6f;
        swing1 = 0.3f; swing2 = 0.3f;
      }

      // Anatomical direction for the leg hinges (see AnimManRig.h). A UE cone/twist limit is
      // symmetric by construction, so the .t3d's 60-degree knee reads as "+-60 degrees" and lets
      // the knee hyperextend backwards just as far as it flexes. That is harmless for an
      // animation-driven ragdoll (the animation never asks for it) but not for an actively
      // balanced one: under load the knee buckles the wrong way and the leg folds instead of
      // holding, which is what a push recovery pushes it to do. Keep the authored magnitude in
      // the anatomical direction and close the other side, exactly like the default rig's own
      // hand-authored asymmetric hip/knee ("flexes far forwards, little back" / "hinge: heel
      // towards the pelvis only"). The engine's identity joint frames make the sign the same for
      // both legs: twist about world X, positive = heel backwards, negative = thigh forwards.
      if (adaptLimitsForActiveBalance)
      {
        if (boneName.compare(0, 4, "calf") == 0) // knee: flexes one way only
        {
          const float flex = eph::maximum(twistHigh, -twistLow);
          twistLow = -kMinLimit;
          twistHigh = flex;
        }
        else if (boneName.compare(0, 5, "thigh") == 0) // hip: far forwards, little back
        {
          const float flex = eph::maximum(twistHigh, -twistLow);
          twistLow = -flex;
          twistHigh = eph::minimum(flex, kHipExtensionLimit);
        }
      }
    }

    addPart(
      m_boneNames[i].c_str(), // stable for this object's lifetime - see AnimManRig.h
      realParentIndex,
      localPos,
      shapeType,
      shapeDims,
      shapePartPos,
      shapePartRot,
      mass,
      twistLow, twistHigh, swing1, swing2);

    // Per-body solver properties straight from the PhysicsAsset (when specified there).
    {
      eph::RigPhysXDef::PartDef& partDef = m_parts.back();
      partDef.extraShapes = extraPartShapes;
      if (body->linearDamping >= 0.0f)
        partDef.linearDamping = body->linearDamping;
      if (body->angularDamping >= 0.0f)
        partDef.angularDamping = body->angularDamping;
      partDef.useCCD = body->useCCD;
    }

    orderToPartIndex[i] = (int32_t)m_parts.size() - 1;
  }

  // The bind-pose table has to exist before the shared-volume pass below, which places every
  // part's shape in a common frame through getBindPoseTM(). (Without this it read the *base*
  // RigPhysXDef constructor's leftover table - the default rig's - and produced nonsense that
  // was not even left/right symmetric.)
  computeBindPoseData();

  // Shared-volume correction, before the total-mass normalisation below. A PhysicsAsset's shapes
  // overlap heavily on purpose (the torso is a stack of fat capsules covering the same flesh
  // several times over), so a per-shape volume double-counts it. That inflates the torso's share
  // of the body and, once everything is scaled down to a plausible total, leaves the parts that
  // *don't* overlap much too light - the head came out at 2.9kg against a real ~4.5kg.
  //
  // Fix: split each overlapping region evenly between the parts that claim it. Estimated by
  // sampling points inside each part's own shape and asking how many parts contain each point;
  // a point inside k parts contributes 1/k. Bodies whose mass the asset states explicitly
  // (bOverrideMass) are left alone - that is authored data, not an estimate.
  correctSharedVolumes(massIsAuthored);

  // Total-mass normalisation. Masses come from shape volume at tissue density (or the asset's
  // overrides). Scale every part uniformly to a plausible total (CE_ANIMMAN_MASS to override;
  // <= 0 keeps the raw .t3d/volume masses).
  {
    const char* massEnv = ::getenv("CE_ANIMMAN_MASS");
    const float targetTotalKg = massEnv ? (float)atof(massEnv) : 75.0f;
    if (targetTotalKg > 0.0f)
    {
      float rawTotal = 0.0f;
      for (const eph::RigPhysXDef::PartDef& p : m_parts)
        rawTotal += p.mass;
      if (rawTotal > 0.0f)
      {
        const float scale = targetTotalKg / rawTotal;
        for (eph::RigPhysXDef::PartDef& p : m_parts)
          p.mass *= scale;
        std::printf("[AnimManRig] total mass normalised: %.1fkg -> %.1fkg (x%.3f)\n",
          (double)rawTotal, (double)targetTotalKg, (double)scale);
      }
    }
  }

  computeBindPoseData();

  // Debug hook (CE_ANIMMAN_DEBUG=1): the rig's bind TMs should reproduce the skeleton's
  // rotation-chained bone world positions exactly (plus any rootWorldOffset on the pelvis).
  // For capsule parts it also prints the capsule's world axis vs the bone->child direction
  // (they should match: the PhysicsAsset capsules wrap the limbs).
  if (::getenv("CE_ANIMMAN_DEBUG"))
  {
    for (size_t i = 0; i < order.size(); ++i)
    {
      const int32_t skelIdx = skeleton.findJoint(order[i]);
      if (skelIdx < 0 || orderToPartIndex[i] < 0)
        continue;
      const eph::Vector3& bw = boneWorldPos[(size_t)skelIdx];
      const eph::Vector3 bt = getBindPoseTM((uint32_t)orderToPartIndex[i]).translation();
      std::printf("[AnimManDbg] %-12s boneWorld=(%.3f %.3f %.3f) rigBind=(%.3f %.3f %.3f)\n",
        order[i].c_str(), (double)bw.x, (double)bw.y, (double)bw.z,
        (double)bt.x, (double)bt.y, (double)bt.z);

      const eph::RigPhysXDef::PartDef& pd = getPartDef((uint32_t)orderToPartIndex[i]);
      if (pd.shape.type == eph::RigPhysXDef::PartShape::kCapsule)
      {
        const eph::Quat shapeWorldRot(pd.shape.localPose.toQuat());
        eph::Vector3 axis;
        shapeWorldRot.rotateVector(eph::Vector3XAxis(), axis);
        std::printf("[AnimManDbg] %-12s capsuleAxis=(%.3f %.3f %.3f)",
          order[i].c_str(), (double)axis.x, (double)axis.y, (double)axis.z);
        // Also against the bone's own X axis in world (X-along-bone convention) - covers
        // leaf bones (head/hands/feet) where there is no child to compare against.
        {
          eph::Vector3 boneX;
          boneWorldRot[(size_t)skelIdx].rotateVector(eph::Vector3XAxis(), boneX);
          std::printf(" boneX=(%.3f %.3f %.3f) dotX=%.3f",
            (double)boneX.x, (double)boneX.y, (double)boneX.z, (double)axis.dot(boneX));
        }
        if (const std::string* child = findSingleChild(order[i]))
        {
          const int32_t childIdx = skeleton.findJoint(*child);
          if (childIdx >= 0)
          {
            eph::Vector3 dir = boneWorldPos[(size_t)childIdx] - bw;
            dir.normalise();
            std::printf(" boneDir=(%.3f %.3f %.3f) dot=%.3f",
              (double)dir.x, (double)dir.y, (double)dir.z, (double)axis.dot(dir));
          }
        }
        std::printf("\n");
      }
      else if (pd.shape.type == eph::RigPhysXDef::PartShape::kBox)
      {
        // Box parts (hands, and the feet's convex-hull AABB approximation): print the box's
        // world axes and half extents, plus the bone->child direction where there is one
        // (foot->ball gives the real toe direction, which is what the stepping behaviours
        // assume the foot points along).
        const eph::Matrix34& lp = pd.shape.localPose;
        std::printf("[AnimManDbg] %-12s boxHalf=(%.3f %.3f %.3f) axes X=(%.2f %.2f %.2f) "
          "Y=(%.2f %.2f %.2f) Z=(%.2f %.2f %.2f) centre=(%.3f %.3f %.3f)",
          order[i].c_str(),
          (double)pd.shape.dimensions.x, (double)pd.shape.dimensions.y, (double)pd.shape.dimensions.z,
          (double)lp.r[0].x, (double)lp.r[0].y, (double)lp.r[0].z,
          (double)lp.r[1].x, (double)lp.r[1].y, (double)lp.r[1].z,
          (double)lp.r[2].x, (double)lp.r[2].y, (double)lp.r[2].z,
          (double)lp.translation().x, (double)lp.translation().y, (double)lp.translation().z);
        if (const std::string* child = findSingleChild(order[i]))
        {
          const int32_t childIdx = skeleton.findJoint(*child);
          if (childIdx >= 0)
          {
            eph::Vector3 dir = boneWorldPos[(size_t)childIdx] - bw;
            dir.normalise();
            std::printf(" childDir=(%.2f %.2f %.2f)", (double)dir.x, (double)dir.y, (double)dir.z);
          }
        }
        std::printf("\n");
      }
    }
  }
}

} // namespace CustomEngine
