// Humanoid character definition factory: builds the eph::BodyDef (limb
// topology over the 19-part humanoid physics rig) and eph::CharacterDef.

#include "epinephrine/HumanoidCharacterDef.h"

#include <cstring>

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

} // namespace eph
