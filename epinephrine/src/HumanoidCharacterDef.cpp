// Humanoid character definition factories: build the eph::BodyDef (limb
// topology over a humanoid physics rig) and eph::CharacterDef.
//  - createHumanoidCharacterDef: the built-in 19-part rig (RigPhysXDef's hand-authored table),
//    with hand-authored limb part/joint index tables and locator offsets.
//  - createHumanoidCharacterDefFromRig: retargets the same 6-limb topology onto an external
//    (data-driven) rig, resolving parts/joints by name and deriving the locator offsets from
//    the rig's own bind pose + shape placements (see HumanoidCharacterDef.h).

#include "epinephrine/HumanoidCharacterDef.h"

#include <cstdio>
#include <cstring>
#include <vector>

namespace eph
{

namespace
{

// Physics rig part indices (RigPhysXDef order).
enum PartIndex
{
  kPartHips = 0,
  kPartSpine = 1,
  kPartSpine1 = 2,
  kPartSpine2 = 3,
  kPartHead = 4,
  kPartLeftShoulder = 5,
  kPartLeftArm = 6,
  kPartLeftForeArm = 7,
  kPartLeftHand = 8,
  kPartRightShoulder = 9,
  kPartRightArm = 10,
  kPartRightForeArm = 11,
  kPartRightHand = 12,
  kPartLeftUpLeg = 13,
  kPartLeftLeg = 14,
  kPartLeftFoot = 15,
  kPartRightUpLeg = 16,
  kPartRightLeg = 17,
  kPartRightFoot = 18,
};

//----------------------------------------------------------------------------------------------------------------------
// Locator rotation convention used for the spine, pelvis and head locators: x facing forward,
// y up (z = x cross y).
Matrix34 makeCoreLocatorRotation()
{
  Matrix34 result;
  result.r[0].set(0.0f, 0.0f, 1.0f);
  result.r[1].set(0.0f, 1.0f, 0.0f);
  result.r[2].set(-1.0f, 0.0f, 0.0f);
  result.r[3].setToZero();
  return result;
}

//----------------------------------------------------------------------------------------------------------------------
// Hand locator rotation: x out of the back of the hand, y along the fingers (z = x cross y).
// Assumes palms down in the bind pose; the fingers point along +X for the left hand and -X for
// the right one.
Matrix34 makeHandLocatorRotation(bool isLeft)
{
  Matrix34 result;
  result.r[0].set(0.0f, 1.0f, 0.0f);
  result.r[1].set(isLeft ? 1.0f : -1.0f, 0.0f, 0.0f);
  result.r[2].set(0.0f, 0.0f, isLeft ? -1.0f : 1.0f);
  result.r[3].setToZero();
  return result;
}

//----------------------------------------------------------------------------------------------------------------------
// Foot locator rotation: x out the top of the foot, y along the foot (z = x cross y).
Matrix34 makeFootLocatorRotation()
{
  Matrix34 result;
  result.r[0].set(0.0f, 1.0f, 0.0f);
  result.r[1].set(0.0f, 0.0f, 1.0f);
  result.r[2].set(1.0f, 0.0f, 0.0f);
  result.r[3].setToZero();
  return result;
}

//----------------------------------------------------------------------------------------------------------------------
// Locator rotation from explicit x/y axes (z = x cross y), the convention the hand-authored
// helpers above follow. Axes must be unit length and (roughly) perpendicular.
Matrix34 makeLocatorRotation(const Vector3& x, const Vector3& y)
{
  Matrix34 result;
  result.r[0] = x;
  result.r[1] = y;
  result.r[2].cross(x, y);
  result.r[3].setToZero();
  return result;
}

//----------------------------------------------------------------------------------------------------------------------
// Locator rotation with y fixed (e.g. "along the fingers"/"along the foot") and x taken as the
// component of `up` perpendicular to y - reproduces the hand/foot locator conventions of the
// default rig for any bind-pose direction (for y=+X/up=+Y this is exactly
// makeHandLocatorRotation(true); for y=forward it is exactly makeFootLocatorRotation()).
Matrix34 makeLocatorRotationFromY(const Vector3& yDir, const Vector3& up)
{
  Vector3 y = yDir;
  y.normalise();
  Vector3 x = up - y * up.dot(y);
  x.normaliseOrDef(Vector3XAxis());
  return makeLocatorRotation(x, y);
}

//----------------------------------------------------------------------------------------------------------------------
struct LimbSetup
{
  const char* name;
  LimbTypeEnum::Type type;
  int numParts;        // total parts (IK chain first, then extra mass-carrying parts)
  int numPartsInChain; // parts in the IK chain (root to end effector)
  int numJoints;
  const int* parts;   // physics rig part indices, root first
  const int* joints;  // physics rig joint indices, one per chain joint
  int rootIndex;
  int baseIndex;
  int midIndex;
  int endIndex;
  int numPartsBeforeBase;
  bool isRootLimb;
  Matrix34 rootOffset;
  Matrix34 endOffset;
  float reachAngle;
};

//----------------------------------------------------------------------------------------------------------------------
void setupLimbDef(
  HumanoidCharacterDef* def,
  int limbIndex,
  const LimbSetup& setup,
  const Matrix34* partTMs)
{
  LimbDef& limbDef = def->limbDefs[limbIndex];
  limbDef.m_bodyDef = &def->bodyDef;
  limbDef.m_type = setup.type;
  limbDef.m_rootIndex = setup.rootIndex;
  limbDef.m_endIndex = setup.endIndex;
  limbDef.m_baseIndex = setup.baseIndex;
  limbDef.m_midIndex = setup.midIndex;
  limbDef.m_numPartsBeforeBase = setup.numPartsBeforeBase;
  limbDef.m_isRootLimb = setup.isRootLimb;

  limbDef.m_rootOffset = setup.rootOffset;
  limbDef.m_endOffset = setup.endOffset;

  limbDef.m_totalNumParts = (uint32_t)setup.numParts;
  limbDef.m_numPartsInChain = (uint32_t)setup.numPartsInChain;
  limbDef.m_physicsRigPartIndices = def->partIndices[limbIndex];
  for (int i = 0; i < setup.numParts; ++i)
  {
    limbDef.m_physicsRigPartIndices[i] = setup.parts[i];
  }

  limbDef.m_numJointsInChain = (uint32_t)setup.numJoints;
  limbDef.m_physicsRigJointIndices = def->jointIndices[limbIndex];
  for (int i = 0; i < setup.numJoints; ++i)
  {
    limbDef.m_physicsRigJointIndices[i] = setup.joints[i];
  }

  // Default/zero pose info: the rig bind pose is both the zero pose and the default pose.
  // Compute the end-locator to root-locator transform from the bind pose part transforms.
  Matrix34 rootLocatorTM;
  rootLocatorTM.multiply(limbDef.m_rootOffset, partTMs[setup.rootIndex]);
  Matrix34 endLocatorTM;
  endLocatorTM.multiply(limbDef.m_endOffset, partTMs[setup.endIndex]);
  rootLocatorTM.invertFast();
  Matrix34 endRelRoot = endLocatorTM * rootLocatorTM;
  endRelRoot.orthonormalise();
  limbDef.m_defaultPoseEndRelativeToRoot = endRelRoot;
  limbDef.m_defaultPoseEndQuatRelativeToRoot = endRelRoot.toQuat();
  limbDef.m_zeroPoseEndRelativeToRoot = endRelRoot;

  // Distance from the base joint to the end locator in the default pose (chain parts only).
  float length = 0.0f;
  for (int i = setup.numPartsBeforeBase; i < setup.numPartsInChain - 1; ++i)
  {
    length +=
      (partTMs[setup.parts[i + 1]].translation() - partTMs[setup.parts[i]].translation()).magnitude();
  }
  length += limbDef.m_endOffset.translation().magnitude();
  limbDef.m_defaultPoseLimbLength = length;

  // Reach limit cone relative to the root part (identity orientation: cone points along the
  // character's forward direction in the bind pose). NOTE: the angle/distance are estimates
  // tuned for this rig rather than authored data; they are only used by reach/brace decisions.
  limbDef.m_reachLimit.m_transform.identity();
  limbDef.m_reachLimit.m_angle = setup.reachAngle;
  limbDef.m_reachLimit.m_distance = length;

  // IK attributes: unit weights, guide pose available but with zero weight (disabled) and the
  // bind pose as the swivel pose.
  limbDef.m_guidePoseWeight = 0.0f;
  limbDef.m_neutralPoseWeight = 0.0f;
  limbDef.m_activeGuidePoseJoints = def->activeGuidePoseJoints[limbIndex];
  limbDef.m_positionWeights = def->positionWeights[limbIndex];
  limbDef.m_orientationWeights = def->orientationWeights[limbIndex];
  limbDef.m_zeroSwivelPoseQuats = def->zeroSwivelPoseQuats[limbIndex];
  limbDef.m_negativeSwivelPoseQuats = def->negativeSwivelPoseQuats[limbIndex];
  limbDef.m_positiveSwivelPoseQuats = def->positiveSwivelPoseQuats[limbIndex];
  for (int i = 0; i < setup.numJoints; ++i)
  {
    limbDef.m_activeGuidePoseJoints[i] = true;
    limbDef.m_positionWeights[i] = 1.0f;
    limbDef.m_orientationWeights[i] = 1.0f;
    limbDef.m_zeroSwivelPoseQuats[i].identity();
    limbDef.m_negativeSwivelPoseQuats[i].identity();
    limbDef.m_positiveSwivelPoseQuats[i].identity();
  }

  // Hamstrings disabled.
  limbDef.m_hamstring.m_enabled = false;
  limbDef.m_hamstring.m_stiffness = 0.0f;
  limbDef.m_hamstring.m_thresholdAngle = 0.0f;
  limbDef.m_hamstring.m_bendScaleWeights = def->hamstringBendScaleWeights[limbIndex];
  for (int i = 0; i < setup.numJoints; ++i)
  {
    limbDef.m_hamstring.m_bendScaleWeights[i] = Vector3(1.0f, 1.0f, 1.0f);
  }

  strcpy_s(def->limbNames[limbIndex], sizeof(def->limbNames[limbIndex]), setup.name);
  limbDef.m_name = def->limbNames[limbIndex];
}

} // anonymous namespace

//----------------------------------------------------------------------------------------------------------------------
HumanoidCharacterDef* createHumanoidCharacterDef(BehaviourDefsBase* behaviourDefs)
{
  HumanoidCharacterDef* def = new HumanoidCharacterDef();

  // World-space (root-relative) bind pose part transforms for the default pose computations.
  const RigPhysXDef& rigDef = def->rigDef;
  Matrix34 partTMs[19];
  for (uint32_t i = 0; i < rigDef.getNumParts(); ++i)
  {
    partTMs[i] = rigDef.getBindPoseTM(i);
  }

  const Matrix34 coreLocatorRot = makeCoreLocatorRotation();
  Matrix34 armRootOffsetLeft = coreLocatorRot;
  armRootOffsetLeft.translation().set(0.10f, 0.0f, 0.0f); // from clavicle to the shoulder joint
  Matrix34 armRootOffsetRight = coreLocatorRot;
  armRootOffsetRight.translation().set(-0.10f, 0.0f, 0.0f);
  Matrix34 chestEndOffset = coreLocatorRot;
  chestEndOffset.translation().set(0.0f, 0.07f, 0.0f); // middle of the chest part
  Matrix34 headEndOffset = coreLocatorRot;
  headEndOffset.translation().set(0.0f, 0.10f, 0.0f); // middle of the head
  Matrix34 handEndOffsetLeft = makeHandLocatorRotation(true);
  handEndOffsetLeft.translation().set(0.10f, -0.02f, 0.0f); // middle of the hand, palm surface
  Matrix34 handEndOffsetRight = makeHandLocatorRotation(false);
  handEndOffsetRight.translation().set(-0.10f, -0.02f, 0.0f);
  Matrix34 footEndOffset = makeFootLocatorRotation();
  footEndOffset.translation().set(0.0f, -0.045f, 0.05f); // sole, middle of the support area

  static const int armLeftParts[] = { kPartLeftShoulder, kPartLeftArm, kPartLeftForeArm, kPartLeftHand };
  static const int armLeftJoints[] = { 4, 5, 6, 7 };
  static const int armRightParts[] = { kPartRightShoulder, kPartRightArm, kPartRightForeArm, kPartRightHand };
  static const int armRightJoints[] = { 8, 9, 10, 11 };
  static const int headParts[] = { kPartSpine2, kPartHead };
  static const int headJoints[] = { 3 };
  static const int legLeftParts[] = { kPartHips, kPartLeftUpLeg, kPartLeftLeg, kPartLeftFoot };
  static const int legLeftJoints[] = { 12, 13, 14 };
  static const int legRightParts[] = { kPartHips, kPartRightUpLeg, kPartRightLeg, kPartRightFoot };
  static const int legRightJoints[] = { 15, 16, 17 };
  static const int spineParts[] = { kPartHips, kPartSpine, kPartSpine1, kPartSpine2, kPartLeftShoulder, kPartRightShoulder };
  static const int spineJoints[] = { 0, 1, 2 };

  const LimbSetup setups[HumanoidCharacterDef::kNumLimbs] =
  {
    // name, type, numParts, numPartsInChain, numJoints, parts, joints, root, base, mid, end,
    // numPartsBeforeBase, isRootLimb, rootOffset, endOffset, reachAngle
    { "Arm_0", LimbTypeEnum::L_arm, 4, 4, 4, armLeftParts, armLeftJoints,
      kPartLeftShoulder, kPartLeftArm, kPartLeftForeArm, kPartLeftHand, 1, false,
      armRootOffsetLeft, handEndOffsetLeft, 1.2f },
    { "Arm_1", LimbTypeEnum::L_arm, 4, 4, 4, armRightParts, armRightJoints,
      kPartRightShoulder, kPartRightArm, kPartRightForeArm, kPartRightHand, 1, false,
      armRootOffsetRight, handEndOffsetRight, 1.2f },
    { "Head_0", LimbTypeEnum::L_head, 2, 2, 1, headParts, headJoints,
      kPartSpine2, kPartHead, -1, kPartHead, 1, false,
      coreLocatorRot, headEndOffset, 0.7f },
    { "Leg_0", LimbTypeEnum::L_leg, 4, 4, 3, legLeftParts, legLeftJoints,
      kPartHips, kPartLeftUpLeg, kPartLeftLeg, kPartLeftFoot, 1, false,
      coreLocatorRot, footEndOffset, 0.8f },
    { "Leg_1", LimbTypeEnum::L_leg, 4, 4, 3, legRightParts, legRightJoints,
      kPartHips, kPartRightUpLeg, kPartRightLeg, kPartRightFoot, 1, false,
      coreLocatorRot, footEndOffset, 0.8f },
    { "Spine_0", LimbTypeEnum::L_spine, 6, 4, 3, spineParts, spineJoints,
      kPartHips, kPartHips, -1, kPartSpine2, 0, true,
      coreLocatorRot, chestEndOffset, 0.5f },
  };

  for (int i = 0; i < HumanoidCharacterDef::kNumLimbs; ++i)
  {
    setupLimbDef(def, i, setups[i], partTMs);
    def->limbDefPtrs[i] = &def->limbDefs[i];
  }

  // Body def.
  def->bodyDef.m_rigRef = 0; // no animation rig yet
  def->bodyDef.m_physicsRigDef = &def->rigDef;
  def->bodyDef.m_numLimbs = HumanoidCharacterDef::kNumLimbs;
  def->bodyDef.m_rootLimbIndex = HumanoidCharacterDef::kSpine;
  def->bodyDef.m_defaultPoseAnimData = 0;
  def->bodyDef.m_limbDefs = def->limbDefPtrs;
  def->bodyDef.m_numArmLimbs = 2;
  def->bodyDef.m_numHeadLimbs = 1;
  def->bodyDef.m_numLegLimbs = 2;
  def->bodyDef.m_numSpineLimbs = 1;
  def->bodyDef.m_selfAvoidance.radius = 0.3f;

  def->characterDef.create(&def->bodyDef, behaviourDefs);

  return def;
}

//----------------------------------------------------------------------------------------------------------------------
void destroyHumanoidCharacterDef(HumanoidCharacterDef* def)
{
  delete def;
}

//----------------------------------------------------------------------------------------------------------------------
HumanoidCharacterDef* createHumanoidCharacterDefFromRig(
  const RigPhysXDef* rigDef,
  const HumanoidRigRetargetInfo& info,
  BehaviourDefsBase* behaviourDefs)
{
  if (!rigDef)
  {
    return 0;
  }

  // Resolve every role to a part index by name.
  const struct { const char* role; const char* name; } kRoles[] =
  {
    { "pelvis", info.pelvis },
    { "spine1", info.spine1 }, { "spine2", info.spine2 }, { "spine3", info.spine3 },
    { "neck", info.neck }, { "head", info.head },
    { "clavicleL", info.clavicleL }, { "upperArmL", info.upperArmL },
    { "lowerArmL", info.lowerArmL }, { "handL", info.handL },
    { "clavicleR", info.clavicleR }, { "upperArmR", info.upperArmR },
    { "lowerArmR", info.lowerArmR }, { "handR", info.handR },
    { "thighL", info.thighL }, { "calfL", info.calfL }, { "footL", info.footL },
    { "thighR", info.thighR }, { "calfR", info.calfR }, { "footR", info.footR },
  };
  enum Role
  {
    kPelvis = 0,
    kSpine1, kSpine2, kSpine3,
    kNeck, kHead,
    kClavL, kUpperArmL, kLowerArmL, kHandL,
    kClavR, kUpperArmR, kLowerArmR, kHandR,
    kThighL, kCalfL, kFootL,
    kThighR, kCalfR, kFootR,
    kNumRoles
  };
  int part[kNumRoles];
  for (int r = 0; r < kNumRoles; ++r)
  {
    part[r] = -1;
    for (uint32_t i = 0; i < rigDef->getNumParts(); ++i)
    {
      const char* partName = rigDef->getPartName(i);
      if (partName && strcmp(partName, kRoles[r].name) == 0)
      {
        part[r] = (int)i;
        break;
      }
    }
    if (part[r] < 0)
    {
      std::fprintf(stderr,
        "[eph] createHumanoidCharacterDefFromRig: role '%s' (part '%s') not found in the rig\n",
        kRoles[r].role, kRoles[r].name);
      return 0;
    }
  }

  HumanoidCharacterDef* def = new HumanoidCharacterDef();
  def->m_externalRigDef = rigDef;

  // World-space (root-relative) bind pose part transforms for the default pose computations.
  std::vector<Matrix34> partTMs(rigDef->getNumParts());
  for (uint32_t i = 0; i < rigDef->getNumParts(); ++i)
  {
    partTMs[i] = rigDef->getBindPoseTM(i);
  }

  // Character facing, derived from the clavicle positions: left = clavR->clavL (horizontal),
  // forward = left x up (for left=+X this gives +Z, the default rig's forward).
  const Vector3 up = Vector3YAxis();
  Vector3 leftDir = partTMs[part[kClavL]].translation() - partTMs[part[kClavR]].translation();
  leftDir.y = 0.0f;
  leftDir.normaliseOrDef(Vector3XAxis());
  Vector3 forward;
  forward.cross(leftDir, up);

  // Locator rotations from the bind-pose data (see makeLocatorRotationFromY: they reduce to the
  // default rig's hand-authored rotations for its own bind pose).
  const Matrix34 coreLocatorRot = makeLocatorRotation(forward, up);
  const Matrix34 handLocatorRotL = makeLocatorRotationFromY(info.fingersDirL, up);
  const Matrix34 handLocatorRotR = makeLocatorRotationFromY(info.fingersDirR, up);
  const Matrix34 footLocatorRot = makeLocatorRotationFromY(forward, up);

  // Locator offsets (translations in the part's bind frame, which is world-aligned by the
  // RigPhysXDef convention). Where the default rig hand-authors them (0.10m clavicle->shoulder,
  // 0.07m up the chest, ...), they are derived here from the bind pose and the part shapes'
  // own placement (the shape centre is the middle of the body part by construction).
  Matrix34 armRootOffsetLeft = coreLocatorRot;
  armRootOffsetLeft.translation() =
    partTMs[part[kUpperArmL]].translation() - partTMs[part[kClavL]].translation();
  Matrix34 armRootOffsetRight = coreLocatorRot;
  armRootOffsetRight.translation() =
    partTMs[part[kUpperArmR]].translation() - partTMs[part[kClavR]].translation();
  Matrix34 chestEndOffset = coreLocatorRot;
  chestEndOffset.translation() = rigDef->getPartDef(part[kSpine3]).shape.localPose.translation();
  Matrix34 headEndOffset = coreLocatorRot;
  headEndOffset.translation() = rigDef->getPartDef(part[kHead]).shape.localPose.translation();
  Matrix34 handEndOffsetLeft = handLocatorRotL;
  handEndOffsetLeft.translation() = rigDef->getPartDef(part[kHandL]).shape.localPose.translation();
  Matrix34 handEndOffsetRight = handLocatorRotR;
  handEndOffsetRight.translation() = rigDef->getPartDef(part[kHandR]).shape.localPose.translation();
  // Foot end locator on the sole (middle of the support area), like the default rig's
  // hand-authored (0, -0.045, 0.05): shape centre dropped to the box's bottom face. The drop
  // uses the box's *vertical* half extent in the part frame (the shape may be rotated, so it is
  // not simply dimensions.y - the foot AABB's long axis is its forward length).
  Matrix34 footEndOffsetLeft = footLocatorRot;
  Matrix34 footEndOffsetRight = footLocatorRot;
  {
    const RigPhysXDef::PartShape& shapeL = rigDef->getPartDef(part[kFootL]).shape;
    Vector3 sole = shapeL.localPose.translation();
    if (shapeL.type == RigPhysXDef::PartShape::kBox)
    {
      // localPose.r[i] = the box's local axis i in the part frame; r[i].y is its
      // vertical component, so this is the box's vertical half extent.
      const Matrix34& rot = shapeL.localPose;
      const float halfHeight =
        fabsf(rot.r[0].y) * shapeL.dimensions.x +
        fabsf(rot.r[1].y) * shapeL.dimensions.y +
        fabsf(rot.r[2].y) * shapeL.dimensions.z;
      sole.y -= halfHeight;
    }
    footEndOffsetLeft.translation() = sole;
    const RigPhysXDef::PartShape& shapeR = rigDef->getPartDef(part[kFootR]).shape;
    sole = shapeR.localPose.translation();
    if (shapeR.type == RigPhysXDef::PartShape::kBox)
    {
      const Matrix34& rot = shapeR.localPose;
      const float halfHeight =
        fabsf(rot.r[0].y) * shapeR.dimensions.x +
        fabsf(rot.r[1].y) * shapeR.dimensions.y +
        fabsf(rot.r[2].y) * shapeR.dimensions.z;
      sole.y -= halfHeight;
    }
    footEndOffsetRight.translation() = sole;
  }

  // Chain joints, resolved from the rig's own joint table (joint j connects two parts; the
  // default rig's literal indices are what this resolves to for that rig). Note the arm chain
  // includes the clavicle's own joint to the chest, like the default rig (its arm joints are
  // {clavicle-to-Spine2, shoulder, elbow, wrist}).
  auto jointBetween = [rigDef](int a, int b, const char* role) -> int
  {
    const int j = rigDef->getJointIndex(a, b);
    if (j < 0)
    {
      std::fprintf(stderr,
        "[eph] createHumanoidCharacterDefFromRig: no joint between parts %d and %d (%s)\n", a, b, role);
    }
    return j;
  };

  const int armLeftParts[] = { part[kClavL], part[kUpperArmL], part[kLowerArmL], part[kHandL] };
  const int armLeftJoints[] = {
    jointBetween(part[kSpine3], part[kClavL], "clavicleL"),
    jointBetween(part[kClavL], part[kUpperArmL], "shoulderL"),
    jointBetween(part[kUpperArmL], part[kLowerArmL], "elbowL"),
    jointBetween(part[kLowerArmL], part[kHandL], "wristL") };
  const int armRightParts[] = { part[kClavR], part[kUpperArmR], part[kLowerArmR], part[kHandR] };
  const int armRightJoints[] = {
    jointBetween(part[kSpine3], part[kClavR], "clavicleR"),
    jointBetween(part[kClavR], part[kUpperArmR], "shoulderR"),
    jointBetween(part[kUpperArmR], part[kLowerArmR], "elbowR"),
    jointBetween(part[kLowerArmR], part[kHandR], "wristR") };
  const int headParts[] = { part[kSpine3], part[kNeck], part[kHead] };
  const int headJoints[] = {
    jointBetween(part[kSpine3], part[kNeck], "neck"),
    jointBetween(part[kNeck], part[kHead], "head") };
  const int legLeftParts[] = { part[kPelvis], part[kThighL], part[kCalfL], part[kFootL] };
  const int legLeftJoints[] = {
    jointBetween(part[kPelvis], part[kThighL], "hipL"),
    jointBetween(part[kThighL], part[kCalfL], "kneeL"),
    jointBetween(part[kCalfL], part[kFootL], "ankleL") };
  const int legRightParts[] = { part[kPelvis], part[kThighR], part[kCalfR], part[kFootR] };
  const int legRightJoints[] = {
    jointBetween(part[kPelvis], part[kThighR], "hipR"),
    jointBetween(part[kThighR], part[kCalfR], "kneeR"),
    jointBetween(part[kCalfR], part[kFootR], "ankleR") };
  const int spineParts[] =
    { part[kPelvis], part[kSpine1], part[kSpine2], part[kSpine3], part[kClavL], part[kClavR] };
  const int spineJoints[] = {
    jointBetween(part[kPelvis], part[kSpine1], "spine1"),
    jointBetween(part[kSpine1], part[kSpine2], "spine2"),
    jointBetween(part[kSpine2], part[kSpine3], "spine3") };

  // Validate the joint table before building anything (a -1 would corrupt the limb defs).
  const int* allJoints[] =
    { armLeftJoints, armRightJoints, headJoints, legLeftJoints, legRightJoints, spineJoints };
  const int allJointsCount[] = { 4, 4, 2, 3, 3, 3 };
  for (int t = 0; t < 6; ++t)
  {
    for (int i = 0; i < allJointsCount[t]; ++i)
    {
      if (allJoints[t][i] < 0)
      {
        delete def;
        return 0;
      }
    }
  }

  const LimbSetup setups[HumanoidCharacterDef::kNumLimbs] =
  {
    // name, type, numParts, numPartsInChain, numJoints, parts, joints, root, base, mid, end,
    // numPartsBeforeBase, isRootLimb, rootOffset, endOffset, reachAngle
    { "Arm_0", LimbTypeEnum::L_arm, 4, 4, 4, armLeftParts, armLeftJoints,
      part[kClavL], part[kUpperArmL], part[kLowerArmL], part[kHandL], 1, false,
      armRootOffsetLeft, handEndOffsetLeft, 1.2f },
    { "Arm_1", LimbTypeEnum::L_arm, 4, 4, 4, armRightParts, armRightJoints,
      part[kClavR], part[kUpperArmR], part[kLowerArmR], part[kHandR], 1, false,
      armRootOffsetRight, handEndOffsetRight, 1.2f },
    { "Head_0", LimbTypeEnum::L_head, 3, 3, 2, headParts, headJoints,
      part[kSpine3], part[kNeck], -1, part[kHead], 1, false,
      coreLocatorRot, headEndOffset, 0.7f },
    { "Leg_0", LimbTypeEnum::L_leg, 4, 4, 3, legLeftParts, legLeftJoints,
      part[kPelvis], part[kThighL], part[kCalfL], part[kFootL], 1, false,
      coreLocatorRot, footEndOffsetLeft, 0.8f },
    { "Leg_1", LimbTypeEnum::L_leg, 4, 4, 3, legRightParts, legRightJoints,
      part[kPelvis], part[kThighR], part[kCalfR], part[kFootR], 1, false,
      coreLocatorRot, footEndOffsetRight, 0.8f },
    { "Spine_0", LimbTypeEnum::L_spine, 6, 4, 3, spineParts, spineJoints,
      part[kPelvis], part[kPelvis], -1, part[kSpine3], 0, true,
      coreLocatorRot, chestEndOffset, 0.5f },
  };

  for (int i = 0; i < HumanoidCharacterDef::kNumLimbs; ++i)
  {
    setupLimbDef(def, i, setups[i], partTMs.data());
    def->limbDefPtrs[i] = &def->limbDefs[i];
  }

  // Body def (same shape as the default factory, but pointing at the external rig). The
  // const_cast matches the default factory's own non-const usage: BodyDef stores a mutable
  // RigDef* but nothing downstream mutates the def through it.
  def->bodyDef.m_rigRef = 0; // no animation rig yet
  def->bodyDef.m_physicsRigDef = const_cast<RigPhysXDef*>(rigDef);
  def->bodyDef.m_numLimbs = HumanoidCharacterDef::kNumLimbs;
  def->bodyDef.m_rootLimbIndex = HumanoidCharacterDef::kSpine;
  def->bodyDef.m_defaultPoseAnimData = 0;
  def->bodyDef.m_limbDefs = def->limbDefPtrs;
  def->bodyDef.m_numArmLimbs = 2;
  def->bodyDef.m_numHeadLimbs = 1;
  def->bodyDef.m_numLegLimbs = 2;
  def->bodyDef.m_numSpineLimbs = 1;
  def->bodyDef.m_selfAvoidance.radius = 0.3f;

  def->characterDef.create(&def->bodyDef, behaviourDefs);

  return def;
}

} // namespace eph
