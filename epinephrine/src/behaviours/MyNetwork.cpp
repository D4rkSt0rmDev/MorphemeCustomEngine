// MyNetwork: the root container module for the behaviour network (ported from
// MyNetworkImpl.cpp and the MyNetworkAPIBase functions).

#include "epinephrine/behaviours/MyNetwork.h"

#include "epinephrine/core/Body.h"
#include "epinephrine/core/BodyDef.h"
#include "epinephrine/core/Character.h"
#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/EndConstraint.h"
#include "epinephrine/core/GravityCompensation.h"
#include "epinephrine/core/Junction.h"
#include "epinephrine/core/Limb.h"
#include "epinephrine/core/LimbDef.h"
#include "epinephrine/core/RigPartUserData.h"
#include "epinephrine/core/SharedEnums.h"
#include "epinephrine/math/MathUtils.h"

#define SCALING_SOURCE data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// 2-edge priority combiner (matches the junction semantics used by the reference network
// connections for these inputs).
static float combinePriorityQuat(Quat& result, const Quat& a, float impA, const Quat& b, float impB)
{
  if (impB >= 0.999f)
  {
    result = b;
    return impB;
  }
  if (impB <= 0.0f)
  {
    result = a;
    return impA;
  }
  result = a * impA;
  if (result.dot(b) < 0.0f)
  {
    result.negate();
  }
  result *= 1.0f - impB;
  result += b * impB;
  float importance = impA + impB * (1.0f - impA);
  result *= 1.0f / importance;
  result.normalise();
  return importance;
}

//----------------------------------------------------------------------------------------------------------------------
static float combinePriorityVector3(Vector3& result, const Vector3& a, float impA, const Vector3& b, float impB)
{
  if (impB >= 0.999f)
  {
    result = b;
    return impB;
  }
  if (impB <= 0.0f)
  {
    result = a;
    return impA;
  }
  result = a * impA;
  result *= 1.0f - impB;
  result += b * impB;
  float importance = impA + impB * (1.0f - impA);
  result *= 1.0f / importance;
  return importance;
}


//----------------------------------------------------------------------------------------------------------------------
MyNetwork::MyNetwork(ModuleCon* moduleCon) :
  RootModule(),
  balanceBehaviourInterface(moduleCon),
  lookBehaviourInterface(moduleCon),
  writheBehaviourInterface(moduleCon),
  hazardManagement(moduleCon),
  balanceManagement(moduleCon),
  bodyFrame(moduleCon),
  upperBody(moduleCon),
  lowerBody(moduleCon),
  arms{moduleCon, moduleCon},
  heads{moduleCon},
  legs{moduleCon, moduleCon},
  spines{moduleCon},
  balanceBehaviourFeedback(moduleCon)
{
  for (int32_t i = 0; i < kNumChildModules; ++i)
  {
    m_childModules[i] = 0;
  }
  for (uint32_t i = 0; i < kNumModules; ++i)
  {
    m_allModulesStorage[i] = 0;
  }
}

//----------------------------------------------------------------------------------------------------------------------
MyNetwork::~MyNetwork()
{
  delete[] m_moduleEnableStates;
  m_moduleEnableStates = 0;
  m_allModules = 0;
  m_numModules = 0;
}

//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::create(Module* parent, int childIndex)
{
  Module::create(parent, childIndex);

  bodyFrame.create(this, -1);
  upperBody.create(this, -1, true, &bodyFrame);
  lowerBody.create(this, -1, false, &bodyFrame);
  balanceBehaviourInterface.create(this, -1);
  lookBehaviourInterface.create(this, -1);
  writheBehaviourInterface.create(this, -1);
  hazardManagement.create(this, -1);
  balanceManagement.create(this, -1);
  balanceBehaviourFeedback.create(this, -1);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumArms; ++i)
  {
    arms[i].create(this, (int)i);
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumHeads; ++i)
  {
    heads[i].create(this, (int)i);
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
  {
    legs[i].create(this, (int)i);
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumSpines; ++i)
  {
    spines[i].create(this, (int)i);
  }

  m_childModules[0] = &balanceBehaviourInterface;
  m_childModules[1] = &lookBehaviourInterface;
  m_childModules[2] = &writheBehaviourInterface;
  m_childModules[3] = &hazardManagement;
  m_childModules[4] = &balanceManagement;
  m_childModules[5] = &bodyFrame;
  m_childModules[6] = &upperBody;
  m_childModules[7] = &lowerBody;
  m_childModules[8] = &arms[0];
  m_childModules[9] = &arms[1];
  m_childModules[10] = &heads[0];
  m_childModules[11] = &legs[0];
  m_childModules[12] = &legs[1];
  m_childModules[13] = &spines[0];
  m_childModules[14] = &balanceBehaviourFeedback;

  // Flattened list of all modules held in this network.
  uint32_t index = 0;
  m_allModulesStorage[index++] = this;
  m_allModulesStorage[index++] = &balanceBehaviourInterface;
  m_allModulesStorage[index++] = &lookBehaviourInterface;
  m_allModulesStorage[index++] = &writheBehaviourInterface;
  m_allModulesStorage[index++] = &hazardManagement;
  m_allModulesStorage[index++] = &hazardManagement.m_chestImpactPredictor;
  m_allModulesStorage[index++] = &hazardManagement.m_hazardResponse;
  m_allModulesStorage[index++] = &hazardManagement.m_braceChooser;
  m_allModulesStorage[index++] = &hazardManagement.m_freeFallManagement;
  m_allModulesStorage[index++] = &balanceManagement;
  m_allModulesStorage[index++] = &bodyFrame;
  m_allModulesStorage[index++] = &upperBody;
  m_allModulesStorage[index++] = &lowerBody;
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumArms; ++i)
  {
    m_allModulesStorage[index++] = &arms[i];
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumHeads; ++i)
  {
    m_allModulesStorage[index++] = &heads[i];
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
  {
    m_allModulesStorage[index++] = &legs[i];
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumSpines; ++i)
  {
    m_allModulesStorage[index++] = &spines[i];
  }
  m_allModulesStorage[index++] = &balanceBehaviourFeedback;
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumArms; ++i)
  {
    m_allModulesStorage[index++] = &arms[i].m_pose;
    m_allModulesStorage[index++] = &arms[i].m_brace;
    m_allModulesStorage[index++] = &arms[i].m_standingSupport;
    m_allModulesStorage[index++] = &arms[i].m_step;
    m_allModulesStorage[index++] = &arms[i].m_writhe;
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumHeads; ++i)
  {
    m_allModulesStorage[index++] = &heads[i].m_pose;
    m_allModulesStorage[index++] = &heads[i].m_support;
    m_allModulesStorage[index++] = &heads[i].m_eyes;
    m_allModulesStorage[index++] = &heads[i].m_point;
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
  {
    m_allModulesStorage[index++] = &legs[i].m_pose;
    m_allModulesStorage[index++] = &legs[i].m_brace;
    m_allModulesStorage[index++] = &legs[i].m_standingSupport;
    m_allModulesStorage[index++] = &legs[i].m_step;
    m_allModulesStorage[index++] = &legs[i].m_writhe;
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumSpines; ++i)
  {
    m_allModulesStorage[index++] = &spines[i].m_pose;
    m_allModulesStorage[index++] = &spines[i].m_support;
    m_allModulesStorage[index++] = &spines[i].m_control;
    m_allModulesStorage[index++] = &spines[i].m_writhe;
  }
  m_allModulesStorage[index++] = &bodyFrame.m_supportPolygon;
  m_allModulesStorage[index++] = &bodyFrame.m_sittingSupportPolygon;
  m_allModulesStorage[index++] = &bodyFrame.m_bodyBalance;
  m_allModulesStorage[index++] = &bodyFrame.m_balanceAssistant;
  m_allModulesStorage[index++] = &upperBody.m_rotate;
  m_allModulesStorage[index++] = &upperBody.m_position;
  m_allModulesStorage[index++] = &lowerBody.m_rotate;
  m_allModulesStorage[index++] = &lowerBody.m_position;
  m_allModulesStorage[index++] = &balanceManagement.m_staticBalance;
  m_allModulesStorage[index++] = &balanceManagement.m_steppingBalance;
  EPH_ASSERT(index == kNumModules);

  m_allModules = m_allModulesStorage;
  m_numModules = kNumModules;
  m_moduleEnableStates = new ModuleEnableState[kNumModules];
  for (uint32_t i = 0; i < kNumModules; ++i)
  {
    m_moduleEnableStates[i].m_enabled = 0;
    m_moduleEnableStates[i].m_enabledByOwner = true;
    m_allModules[i]->assignManifestIndex((int)i);
  }
}

//----------------------------------------------------------------------------------------------------------------------
const char* MyNetwork::getChildName(int32_t index) const
{
  static const char* names[kNumChildModules] =
  {
    "balanceBehaviourInterface", "lookBehaviourInterface", "writheBehaviourInterface",
    "hazardManagement", "balanceManagement", "bodyFrame", "upperBody", "lowerBody", "arms", "arms",
    "heads", "legs", "legs", "spines", "balanceBehaviourFeedback"
  };
  EPH_ASSERT(index >= 0 && index < kNumChildModules);
  return names[index];
}

//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::clearAllData()
{
  data = MyNetworkData();
}

//----------------------------------------------------------------------------------------------------------------------
/// Returns the limb control object from the appropriate limb module
//----------------------------------------------------------------------------------------------------------------------
const LimbControl* MyNetwork::getLimbControl(uint32_t iLimb) const
{
  if (iLimb - data.firstArmRigIndex < data.numArms)
    return &arms[iLimb - data.firstArmRigIndex].out.control;

  if (iLimb - data.firstHeadRigIndex < data.numHeads)
    return &heads[iLimb - data.firstHeadRigIndex].out.control;

  if (iLimb - data.firstLegRigIndex < data.numLegs)
    return &legs[iLimb - data.firstLegRigIndex].out.control;

  EPH_ASSERT(iLimb - data.firstSpineRigIndex < data.numSpines);
  return &spines[iLimb - data.firstSpineRigIndex].out.control;
}

//----------------------------------------------------------------------------------------------------------------------
/// Extract limb indices from bodyDef
//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::initLimbIndices()
{
  BodyDef* bodyDef = m_character->getBody().m_definition;
  data.numArms = bodyDef->m_numArmLimbs;
  data.numHeads = bodyDef->m_numHeadLimbs;
  data.numLegs = bodyDef->m_numLegLimbs;
  data.numSpines = bodyDef->m_numSpineLimbs;

  data.firstArmRigIndex = bodyDef->getLimbIndexFromName("Arm_0");
  data.firstHeadRigIndex = bodyDef->getLimbIndexFromName("Head_0");
  data.firstLegRigIndex = bodyDef->getLimbIndexFromName("Leg_0");
  data.firstSpineRigIndex = bodyDef->getLimbIndexFromName("Spine_0");

  EPH_ASSERT(data.numArms == 0 || data.firstArmRigIndex  != 0xFFFFFFFF);
  EPH_ASSERT(data.numHeads == 0 || data.firstHeadRigIndex  != 0xFFFFFFFF);
  EPH_ASSERT(data.numLegs == 0 || data.firstLegRigIndex  != 0xFFFFFFFF);
  EPH_ASSERT(data.numSpines > 0 && data.firstSpineRigIndex  != 0xFFFFFFFF);

  // Also feed the limb indices into gravity compensation (it relies on the order to a small extent), and store the
  // default/zero pose.
  int order = 0;
  GravityCompensation* gravComp = m_character->getBody().m_gravComp;
  for (uint32_t i = 0; i < data.numHeads; ++i)
  {
    data.headRigIndices[i] = data.firstHeadRigIndex + i;
    Limb& limb = m_character->getBody().getLimb(data.headRigIndices[i]);
    gravComp->setOrderedLimbIndices(order++, data.headRigIndices[i]);
    uint32_t netId = MyNetworkData::firstHeadNetworkIndex + i;
    data.defaultPoseEndsRelativeToRoot[netId] = limb.getDefaultPoseEndRelativeToRoot();
    data.zeroPoseEndsRelativeToRoot[netId] = limb.getZeroPoseEndRelativeToRoot();
    data.defaultPoseLimbLengths[netId] = limb.getDefaultPoseLimbLength();
    data.baseToEndLength[netId] = limb.calculateBaseToEndLength();
  }
  for (uint32_t i = 0; i < data.numArms; ++i)
  {
    data.armRigIndices[i] = data.firstArmRigIndex + i;
    Limb& limb = m_character->getBody().getLimb(data.armRigIndices[i]);
    gravComp->setOrderedLimbIndices(order++, data.armRigIndices[i]);
    uint32_t netId = MyNetworkData::firstArmNetworkIndex + i;
    data.defaultPoseEndsRelativeToRoot[netId] = limb.getDefaultPoseEndRelativeToRoot();
    data.zeroPoseEndsRelativeToRoot[netId] = limb.getZeroPoseEndRelativeToRoot();
    data.defaultPoseLimbLengths[netId] = limb.getDefaultPoseLimbLength();
    data.baseToEndLength[netId] = limb.calculateBaseToEndLength();
  }
  for (uint32_t i = 0; i < data.numSpines; ++i)
  {
    data.spineRigIndices[i] = data.firstSpineRigIndex + i;
    Limb& limb = m_character->getBody().getLimb(data.spineRigIndices[i]);
    gravComp->setOrderedLimbIndices(order++, data.spineRigIndices[i]);
    uint32_t netId = MyNetworkData::firstSpineNetworkIndex + i;
    data.defaultPoseEndsRelativeToRoot[netId] = limb.getDefaultPoseEndRelativeToRoot();
    data.zeroPoseEndsRelativeToRoot[netId] = limb.getZeroPoseEndRelativeToRoot();
    data.defaultPoseLimbLengths[netId] = limb.getDefaultPoseLimbLength();
    data.baseToEndLength[netId] = limb.calculateBaseToEndLength();
  }
  for (uint32_t i = 0; i < data.numLegs; ++i)
  {
    data.legRigIndices[i] = data.firstLegRigIndex + i;
    Limb& limb = m_character->getBody().getLimb(data.legRigIndices[i]);
    gravComp->setOrderedLimbIndices(order++, data.legRigIndices[i]);
    uint32_t netId = MyNetworkData::firstLegNetworkIndex + i;
    data.defaultPoseEndsRelativeToRoot[netId] = limb.getDefaultPoseEndRelativeToRoot();
    data.zeroPoseEndsRelativeToRoot[netId] = limb.getZeroPoseEndRelativeToRoot();
    data.defaultPoseLimbLengths[netId] = limb.getDefaultPoseLimbLength();
    data.baseToEndLength[netId] = limb.calculateBaseToEndLength();
  }
}

//----------------------------------------------------------------------------------------------------------------------
// called each time the character is initialised from animation into behaviour
//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::entry()
{
  data.totalMass = m_character->getBody().getMass();

  // authored self avoidance data
  data.selfAvoidanceRadius = m_character->getBody().getSelfAvoidanceRadius();

  // runtime self avoidance data
  const Matrix34& pelvis =  m_character->getBody().getLimb(data.firstSpineRigIndex).getRootTransform();
  const Matrix34& chest =  m_character->getBody().getLimb(data.firstSpineRigIndex).getEndTransform();

  // Gravity & up/down
  data.gravity = m_character->getBody().getTotalGravity();
  data.gravityMagnitude = data.gravity.magnitude();
  if (data.gravityMagnitude > 0.0f)
  {
    data.down = data.gravity.getNormalised();
  }
  else
  {
    data.down = (pelvis.translation() - chest.translation()).getNormalised();
  }
  data.up = data.down * -1.0f;

  // Setup per-limb data: extracts rig indices, sets up ordering for gravity compensation, and stores default pose data.
  if (m_character)
  {
    initLimbIndices();
  }

  data.dimensionalScaling = m_character->getBody().getDimensionalScaling();

  // Disable limbs that exist in the network but not in the rig
  for (uint32_t i = data.numArms; i < NetworkConstants::networkMaxNumArms; ++i)
  {
    setEnabledByOwner(arms[i].getManifestIndex(), false);
  }
  for (uint32_t i = data.numHeads; i < NetworkConstants::networkMaxNumHeads; ++i)
  {
    setEnabledByOwner(heads[i].getManifestIndex(), false);
  }
  for (uint32_t i = data.numLegs; i < NetworkConstants::networkMaxNumLegs; ++i)
  {
    setEnabledByOwner(legs[i].getManifestIndex(), false);
  }
  for (uint32_t i = data.numSpines; i < NetworkConstants::networkMaxNumSpines; ++i)
  {
    setEnabledByOwner(spines[i].getManifestIndex(), false);
  }

  // Initialise shared limb state data structures.
  for (uint32_t i = 0; i < data.numArms; ++i)
  {
    uint32_t j = data.firstArmRigIndex + i;
    Limb& limb = m_character->getBody().getLimb(j);
    data.armLimbSharedStates[i].initialise(limb);
  }
  for (uint32_t i = 0; i < data.numHeads; ++i)
  {
    uint32_t j = data.firstHeadRigIndex + i;
    Limb& limb = m_character->getBody().getLimb(j);
    data.headLimbSharedStates[i].initialise(limb);
  }
  for (uint32_t i = 0; i < data.numLegs; ++i)
  {
    uint32_t j = data.firstLegRigIndex + i;
    Limb& limb = m_character->getBody().getLimb(j);
    data.legLimbSharedStates[i].initialise(limb);
  }
  for (uint32_t i = 0; i < data.numSpines; ++i)
  {
    uint32_t j = data.firstSpineRigIndex + i;
    Limb& limb = m_character->getBody().getLimb(j);
    data.spineLimbSharedStates[i].initialise(limb);
  }

  // Store the average arm default pose
  data.averageArmDefaultPoseEndRelativeToRoot.zero();
  for (uint32_t i = 0; i < data.numArms; ++i)
  {
    data.averageArmDefaultPoseEndRelativeToRoot +=
      data.defaultPoseEndsRelativeToRoot[MyNetworkData::firstArmNetworkIndex + i];
  }
  data.averageArmDefaultPoseEndRelativeToRoot.orthonormalise();
  if (data.numArms > 0)
  {
    data.averageArmDefaultPoseEndRelativeToRoot.translation() *= 1.0f / data.numArms;
  }

  // Store the average leg default pose
  data.averageLegDefaultPoseEndRelativeToRoot.zero();
  for (uint32_t i = 0; i < data.numLegs; ++i)
  {
    data.averageLegDefaultPoseEndRelativeToRoot +=
      data.defaultPoseEndsRelativeToRoot[MyNetworkData::firstLegNetworkIndex + i];
    uint32_t index = data.firstLegRigIndex + i;
    m_character->getBody().m_gravComp->setLimbIsLeg(index);
  }
  data.averageLegDefaultPoseEndRelativeToRoot.orthonormalise();
  if (data.numLegs > 0)
  {
    data.averageLegDefaultPoseEndRelativeToRoot.translation() *= 1.0f / data.numLegs;
  }

  setStrengths();
  setProperties();
}

//----------------------------------------------------------------------------------------------------------------------
/// Sets up "normal" strength which individual behaviours can use for coherent strength scaling
//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::setStrengths()
{
  m_character->getBody().setHamstringStiffness(SCALE_STIFFNESS(16.0f));
  m_character->getBody().setSoftLimitStiffness(SCALE_STIFFNESS(10.0f));
  data.normalStiffness = SCALE_STIFFNESS(16.0f);
  // 1 = critical damping, use slightly larger value to prevent excessive snappiness, without sapping basic strength.
  data.normalDampingRatio = 1.0f; // optimal for intercepting an object is 0.816 (root 2/3)
  data.normalDriveCompensation = 9.0f; // 0 to infinity, unitless
  data.minDamping = SCALE_DAMPING(10.0f); // This is also the damping when relaxed
  data.relaxDriveCompensation = 0.0f;
  // this relaxStiffness is stiffness when relaxed.
  data.relaxStiffness = 0.0f;
  // maxStiffness and minStiffnessForActing should be authored explicitly - see MORPH-11232
  data.maxStiffness = 2.0f * data.normalStiffness;
  data.minStiffnessForActing = 0.25f * data.normalStiffness;
  data.minInterestingRelativeMass = 0.0001f; // unitless, e.g. hazard mass <0.001 of character mass is not interesting
}

//----------------------------------------------------------------------------------------------------------------------
/// Sets up "normal" properties
//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::setProperties()
{
  data.collidingSupportTime = SCALE_TIME(0.5f);
  data.cosMaxSlopeForGround = 0.5f;
  data.awarenessPredictionTime = SCALE_TIME(1.0f);
}

//----------------------------------------------------------------------------------------------------------------------
/// Adjust limb soft limits strength based on the strength of that limb and desired stiffnessScale.
//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::adjustLimbSoftLimits(
  uint32_t           limbIndex,
  const LimbControl* limbControl,
  float              stiffnessScale)
{
  EPH_ASSERT(limbControl);

  float softLimitAdjustment = limbControl->getStrength() / sqr(data.normalStiffness);
  softLimitAdjustment = clampValue(softLimitAdjustment, 0.0f, 1.0f);

  Limb& limb = m_character->getBody().getLimb(limbIndex);
  limb.setSoftLimitAdjustment(softLimitAdjustment, clampValue(stiffnessScale, 0.0f, 1.0f));
}

//----------------------------------------------------------------------------------------------------------------------
// Copies the (junction-combined) input values into the limb modules before their update.
// Sources that come from modules that are not ported yet are left at their defaults.
//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::combineUpdateInputs()
{
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumArms; ++i)
  {
    // in.centreOfShoulders = bodyFrame.feedIn.averageShoulders
    arms[i].in.centreOfShoulders = bodyFrame.feedIn.averageShoulders;
    // TODO(port): in.limbStiffnessReduction / limbControlCompensationReduction / limbDampingRatioReduction
    // come from the characteristics behaviour interface (not ported yet) - left at 0 (no reduction).
    // writhe.in.writheParams = writheBehaviourInterface.out.armsParams[i]
    arms[i].m_writhe.in.writheParams = writheBehaviourInterface.out.armsParams[i];
    arms[i].m_writhe.in.writheParamsImportance = writheBehaviourInterface.out.armsParamsImportance[i];
    // brace.in.braceHazard = hazardManagement.hazardResponse.out.braceHazard
    arms[i].m_brace.in.braceHazard = hazardManagement.m_hazardResponse.out.braceHazard;
    arms[i].m_brace.in.braceHazardImportance = hazardManagement.m_hazardResponse.out.braceHazardImportance;
    arms[i].m_brace.in.protectState = hazardManagement.m_chestImpactPredictor.feedIn.chestState;
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
  {
    // in.centreOfHips = bodyFrame.feedIn.averageHips
    legs[i].in.centreOfHips = bodyFrame.feedIn.averageHips;
    // in.centreOfSupport = bodyFrame.feedIn.averageOfSupportingFeet
    legs[i].in.centreOfSupport = bodyFrame.feedIn.averageOfSupportingFeet;
    // TODO(port): limb reductions from the characteristics behaviour interface.
    // writhe.in.writheParams = writheBehaviourInterface.out.legsParams[i]
    legs[i].m_writhe.in.writheParams = writheBehaviourInterface.out.legsParams[i];
    legs[i].m_writhe.in.writheParamsImportance = writheBehaviourInterface.out.legsParamsImportance[i];
    // brace.in.braceHazard = hazardManagement.hazardResponse.out.braceHazard
    legs[i].m_brace.in.braceHazard = hazardManagement.m_hazardResponse.out.braceHazard;
    legs[i].m_brace.in.braceHazardImportance = hazardManagement.m_hazardResponse.out.braceHazardImportance;
    legs[i].m_brace.in.protectState = hazardManagement.m_chestImpactPredictor.feedIn.chestState;
    // brace.in.shouldBrace = hazardManagement.braceChooser.out.shouldBrace[i]
    legs[i].m_brace.in.shouldBrace = hazardManagement.m_braceChooser.out.shouldBrace[i];
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumHeads; ++i)
  {
    // in.chestControlledAmount = upperBody.feedOut.controlledAmount
    heads[i].in.chestControlledAmount = upperBody.feedOut.controlledAmount;
    // in.upperBodyInContact = upperBody.feedIn.inContact
    heads[i].in.upperBodyInContact = upperBody.feedIn.inContact;
    // HeadSupport input = priority(sittingBodyBalance.headRelChestOrientation [not ported],
    //   balanceManagement.out.headRelChestOrientation[i])
    heads[i].m_support.in.desiredHeadRelChestOrientation = balanceManagement.out.headRelChestOrientation[i];
    heads[i].m_support.in.desiredHeadRelChestOrientationImportance =
      balanceManagement.out.headRelChestOrientationImportance[i];
    // in.lookTarget = winnerTakesAll(lookBehaviourInterface.out.target,
    //   hazardManagement.freeFallManagement.out.focalCentre)
    // NOTE: the reference also blends in a hazard-look target from ImpactPredictor and a
    // stepping-direction look target; only Look and FreeFall are wired here for now.
    if (hazardManagement.m_freeFallManagement.out.focalCentreImportance > lookBehaviourInterface.out.targetImportance)
    {
      heads[i].in.lookTarget = hazardManagement.m_freeFallManagement.out.focalCentre;
      heads[i].in.lookTargetImportance = hazardManagement.m_freeFallManagement.out.focalCentreImportance;
    }
    else
    {
      heads[i].in.lookTarget = lookBehaviourInterface.out.target;
      heads[i].in.lookTargetImportance = lookBehaviourInterface.out.targetImportance;
    }
    // TODO(port): limb reductions from the characteristics behaviour interface.
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumSpines; ++i)
  {
    // in.endRotationRequest = priority(upperBody.out.oneWayRotationRequest,
    //   hazardManagement.shieldManagement.spineRotationRequest[not ported],
    //   hazardManagement.freeFallManagement.out.spineRotationRequest)
    if (hazardManagement.m_freeFallManagement.out.spineRotationRequestImportance > upperBody.out.oneWayRotationRequestImportance)
    {
      spines[i].in.endRotationRequest = hazardManagement.m_freeFallManagement.out.spineRotationRequest;
      spines[i].in.endRotationRequestImportance = hazardManagement.m_freeFallManagement.out.spineRotationRequestImportance;
    }
    else
    {
      spines[i].in.endRotationRequest = upperBody.out.oneWayRotationRequest;
      spines[i].in.endRotationRequestImportance = upperBody.out.oneWayRotationRequestImportance;
    }
    // in.rootRotationRequest = lowerBody.out.oneWayRotationRequest
    spines[i].in.rootRotationRequest = lowerBody.out.oneWayRotationRequest;
    spines[i].in.rootRotationRequestImportance = lowerBody.out.oneWayRotationRequestImportance;
    // in.endTranslationRequest = upperBody.out.oneWayTranslationRequest
    spines[i].in.endTranslationRequest = upperBody.out.oneWayTranslationRequest;
    spines[i].in.endTranslationRequestImportance = upperBody.out.oneWayTranslationRequestImportance;
    // in.rootTranslationRequest = lowerBody.out.oneWayTranslationRequest
    spines[i].in.rootTranslationRequest = lowerBody.out.oneWayTranslationRequest;
    spines[i].in.rootTranslationRequestImportance = lowerBody.out.oneWayTranslationRequestImportance;
    // in.isStepping = bodyFrame.bodyBalance.feedOut.isStepping
    spines[i].in.isStepping = bodyFrame.m_bodyBalance.feedOut.isStepping;
    // in.pelvisControlledAmount = lowerBody.feedIn.controlledAmount
    spines[i].in.pelvisControlledAmount = lowerBody.feedIn.controlledAmount;
    // in.chestControlledAmount = upperBody.feedIn.controlledAmount
    spines[i].in.chestControlledAmount = upperBody.feedIn.controlledAmount;
    // in.defaultPoseWeight = winnerTakesAll(idleAwakeBehaviourInterface.useSpineDefaultPose [not ported],
    //   bodyFrame.feedOut.supportAmount)
    spines[i].in.defaultPoseWeight = bodyFrame.feedOut.supportAmount;
    // writhe.in.writheParams = writheBehaviourInterface.out.spinesParams[i]
    spines[i].m_writhe.in.writheParams = writheBehaviourInterface.out.spinesParams[i];
    spines[i].m_writhe.in.writheParamsImportance = writheBehaviourInterface.out.spinesParamsImportance[i];

    // SpineSupport inputs:
    // in.desiredEndRotationRelRoot = priority(spines[i].feedOut.desiredEndRotationRelRoot,
    //   balanceManagement.staticBalance.out.chestRelPelvisOrientation[i],
    //   balancePoser/sittingBodyBalance [not ported])
    spines[i].m_support.in.desiredEndRotationRelRootImportance = combinePriorityQuat(
      spines[i].m_support.in.desiredEndRotationRelRoot,
      spines[i].feedOut.desiredEndRotationRelRoot, spines[i].feedOut.desiredEndRotationRelRootImportance,
      balanceManagement.m_staticBalance.out.chestRelPelvisOrientation[i],
      balanceManagement.m_staticBalance.out.chestRelPelvisOrientationImportance[i]);
    // in.desiredEndTranslationRelRoot = priority(spines[i].feedOut.desiredEndTranslationRelRoot,
    //   balanceManagement.staticBalance.out.chestRelPelvisTranslation[i], ...)
    spines[i].m_support.in.desiredEndTranslationRelRootImportance = combinePriorityVector3(
      spines[i].m_support.in.desiredEndTranslationRelRoot,
      spines[i].feedOut.desiredEndTranslationRelRoot, spines[i].feedOut.desiredEndTranslationRelRootImportance,
      balanceManagement.m_staticBalance.out.chestRelPelvisTranslation[i],
      balanceManagement.m_staticBalance.out.chestRelPelvisTranslationImportance[i]);
    // feedIn.targetPelvisTM = priority(bodyFrame.bodyBalance.out.targetPelvisTM,
    //   sittingBodyBalance.desiredPelvisTM [not ported])
    spines[i].m_support.feedIn.targetPelvisTM = bodyFrame.m_bodyBalance.out.targetPelvisTM;
    spines[i].m_support.feedIn.targetPelvisTMImportance = bodyFrame.m_bodyBalance.out.targetPelvisTMImportance;

    // SpineControl input: in.dampingIncrease = priority(reachForWorldBI [not ported],
    //   grab [not ported], bodyFrame.bodyBalance.out.spineDampingIncrease)
    spines[i].m_control.in.dampingIncrease = bodyFrame.m_bodyBalance.out.spineDampingIncrease;
    spines[i].m_control.in.dampingIncreaseImportance = 1.0f;

    // TODO(port): limb reductions from the characteristics behaviour interface.
  }

  // Standing support and step inputs from the balance network modules.
  BodyBalance& bodyBalance = bodyFrame.m_bodyBalance;
  StaticBalance& staticBalance = balanceManagement.m_staticBalance;
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
  {
    // LegStandingSupport inputs
    LegStandingSupport& ss = legs[i].m_standingSupport;
    // in.rootDesiredTM = bodyFrame.bodyBalance.out.desiredPelvisTM
    ss.in.rootDesiredTM = bodyBalance.out.desiredPelvisTM;
    ss.in.rootDesiredTMImportance = bodyBalance.out.desiredPelvisTMImportance;
    // in.stabiliseRootAmount = bodyFrame.bodyBalance.out.stabilisePelvisAmount
    ss.in.stabiliseRootAmount = bodyBalance.out.stabilisePelvisAmount;
    // in.supportStrengthScale = bodyFrame.bodyBalance.out.legSupportStrengthScales[i]
    ss.in.supportStrengthScale = bodyBalance.out.legSupportStrengthScales[i];
    ss.in.supportStrengthScaleImportance = bodyBalance.out.legSupportStrengthScalesImportance[i];
    // in.balanceParameters = balanceBehaviourInterface.out.balanceParameters
    ss.in.balanceParameters = balanceBehaviourInterface.out.balanceParameters;
    ss.in.balanceParametersImportance = balanceBehaviourInterface.out.balanceParametersImportance;
    // in.enableExternalSupport = balanceBehaviourInterface.out.supportWithLegs
    ss.in.enableExternalSupport = balanceBehaviourInterface.out.supportWithLegs;
    ss.in.enableExternalSupportImportance = 1.0f;
    // in.balancePoseEndRelativeToRoot = balanceBehaviourInterface.out.legBalancePoseEndRelativeToRoot[i]
    ss.in.balancePoseEndRelativeToRoot = balanceBehaviourInterface.out.legBalancePoseEndRelativeToRoot[i];
    ss.in.balancePoseEndRelativeToRootImportance =
      balanceBehaviourInterface.out.legBalancePoseEndRelativeToRootImportance[i];

    // LegStep inputs
    LegStep& st = legs[i].m_step;
    // in.enableStep = balanceBehaviourInterface.out.stepWithLegs
    st.in.enableStep = balanceBehaviourInterface.out.stepWithLegs;
    // in.stepParameters = balanceBehaviourInterface.out.stepParameters
    st.in.stepParameters = balanceBehaviourInterface.out.stepParameters;
    st.in.stepParametersImportance = balanceBehaviourInterface.out.stepParametersImportance;
    // in.averageEndContactNormal = bodyFrame.bodyBalance.out.averageSupportingLimbContactNormal
    st.in.averageEndContactNormal = bodyBalance.out.averageSupportingLimbContactNormal;
    st.in.averageEndContactNormalImportance = bodyBalance.out.averageSupportingLimbContactNormalImportance;
    // in.allowStep = winnerTakesAll(bodyFrame.bodyBalance.out.allowLegStep[i],
    //   bodyFrame.sittingBodyBalance.out.allowLegStep [not ported])
    st.in.allowStep = bodyBalance.out.allowLegStep[i];
    // in.recoveryStepTarget = bodyFrame.bodyBalance.out.recoveryLegStepTarget[i]
    st.in.recoveryStepTarget = bodyBalance.out.recoveryLegStepTarget[i];
    st.in.recoveryStepTargetImportance = bodyBalance.out.recoveryLegStepTargetImportance[i];
    // in.evaluateStep = bodyFrame.bodyBalance.out.evaluateStep
    st.in.evaluateStep = bodyBalance.out.evaluateStep;
    // in.supportTM = bodyFrame.bodyBalance.out.supportTM
    st.in.supportTM = bodyBalance.out.supportTM;
    st.in.supportTMImportance = bodyBalance.out.supportTMImportance;
    // in.groundVelocity = bodyFrame.bodyBalance.out.groundVelocity
    st.in.groundVelocity = bodyBalance.out.groundVelocity;
    // in.standingPoseEndRelativeToSupport[i] = balanceManagement.staticBalance.out.legPoseEndRelSupport[i]
    st.in.standingPoseEndRelativeToSupport[i] = staticBalance.out.legPoseEndRelSupport[i];
    st.in.standingPoseEndRelativeToSupportImportance[i] = staticBalance.out.legPoseEndRelSupportImportance[i];
    // in.averageStandingPoseEndRelativeToSupport = staticBalance.out.averageLegPoseEndRelSupport
    st.in.averageStandingPoseEndRelativeToSupport = staticBalance.out.averageLegPoseEndRelSupport;
    st.in.averageStandingPoseEndRelativeToSupportImportance =
      staticBalance.out.averageLegPoseEndRelSupportImportance;
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumArms; ++i)
  {
    // ArmStandingSupport inputs
    ArmStandingSupport& ss = arms[i].m_standingSupport;
    // in.rootDesiredTM = winnerTakesAll(bodyFrame.bodyBalance.out.desiredChestTM,
    //   bodyFrame.sittingBodyBalance.out.desiredChestTM [not ported])
    ss.in.rootDesiredTM = bodyBalance.out.desiredChestTM;
    ss.in.rootDesiredTMImportance = bodyBalance.out.desiredChestTMImportance;
    // in.stabiliseRootAmount = bodyFrame.bodyBalance.out.stabiliseChestAmount
    ss.in.stabiliseRootAmount = bodyBalance.out.stabiliseChestAmount;
    // in.supportStrengthScale = priority(bodyFrame.bodyBalance.out.armSupportStrengthScales[i],
    //   arms[i].grab.out.holdStrengthScale [not ported],
    //   bodyFrame.sittingBodyBalance.out.armSupportStrengthScales[i] [not ported])
    ss.in.supportStrengthScale = bodyBalance.out.armSupportStrengthScales[i];
    ss.in.supportStrengthScaleImportance = bodyBalance.out.armSupportStrengthScalesImportance[i];
    // in.balanceParameters = balanceBehaviourInterface.out.balanceParameters
    ss.in.balanceParameters = balanceBehaviourInterface.out.balanceParameters;
    ss.in.balanceParametersImportance = balanceBehaviourInterface.out.balanceParametersImportance;
    // in.enableExternalSupport = winnerTakesAll(balanceBehaviourInterface.out.supportWithArms,
    //   bodyFrame.sittingBodyBalance.out.supportWithArms [not ported])
    ss.in.enableExternalSupport = balanceBehaviourInterface.out.supportWithArms;
    ss.in.enableExternalSupportImportance = 1.0f;
    // in.balancePoseEndRelativeToRoot = winnerTakesAll(
    //   balanceBehaviourInterface.out.armBalancePoseEndRelativeToRoot[i],
    //   sitBehaviourInterface.out.armPoseEndRelativeToRoot[i] [not ported])
    ss.in.balancePoseEndRelativeToRoot = balanceBehaviourInterface.out.armBalancePoseEndRelativeToRoot[i];
    ss.in.balancePoseEndRelativeToRootImportance =
      balanceBehaviourInterface.out.armBalancePoseEndRelativeToRootImportance[i];
    // TODO(port): in.endDesiredTM comes from the sitting body balance (not ported yet).

    // ArmStep inputs
    ArmStep& st = arms[i].m_step;
    // in.enableStep = balanceBehaviourInterface.out.stepWithArms
    st.in.enableStep = balanceBehaviourInterface.out.stepWithArms;
    // in.stepParameters = balanceBehaviourInterface.out.stepParameters
    st.in.stepParameters = balanceBehaviourInterface.out.stepParameters;
    st.in.stepParametersImportance = balanceBehaviourInterface.out.stepParametersImportance;
    // in.averageEndContactNormal = bodyFrame.bodyBalance.out.averageSupportingLimbContactNormal
    st.in.averageEndContactNormal = bodyBalance.out.averageSupportingLimbContactNormal;
    st.in.averageEndContactNormalImportance = bodyBalance.out.averageSupportingLimbContactNormalImportance;
    // in.allowStep = bodyFrame.bodyBalance.out.allowArmStep[i]
    st.in.allowStep = bodyBalance.out.allowArmStep[i];
    // in.recoveryStepTarget = bodyFrame.bodyBalance.out.recoveryArmStepTarget[i]
    st.in.recoveryStepTarget = bodyBalance.out.recoveryArmStepTarget[i];
    st.in.recoveryStepTargetImportance = bodyBalance.out.recoveryArmStepTargetImportance[i];
    // in.evaluateStep = bodyFrame.bodyBalance.out.evaluateStep
    st.in.evaluateStep = bodyBalance.out.evaluateStep;
    // in.supportTM = bodyFrame.bodyBalance.out.supportTM
    st.in.supportTM = bodyBalance.out.supportTM;
    st.in.supportTMImportance = bodyBalance.out.supportTMImportance;
    // in.groundVelocity = bodyFrame.bodyBalance.out.groundVelocity
    st.in.groundVelocity = bodyBalance.out.groundVelocity;
    // in.standingPoseEndRelativeToSupport[i] = balanceManagement.staticBalance.out.armPoseEndRelSupport[i]
    st.in.standingPoseEndRelativeToSupport[i] = staticBalance.out.armPoseEndRelSupport[i];
    st.in.standingPoseEndRelativeToSupportImportance[i] = staticBalance.out.armPoseEndRelSupportImportance[i];
    // in.averageStandingPoseEndRelativeToSupport = staticBalance.out.averageArmPoseEndRelSupport
    st.in.averageStandingPoseEndRelativeToSupport = staticBalance.out.averageArmPoseEndRelSupport;
    st.in.averageStandingPoseEndRelativeToSupportImportance =
      staticBalance.out.averageArmPoseEndRelSupportImportance;

    // ArmPose low importance pose input = priority(animateBehaviourInterface.armPoseLowPriority
    //   [not ported], balanceBehaviourInterface.armBalancePose[i],
    //   balanceManagement.steppingBalance.armPose[i], idleAwakeBehaviourInterface.armPose [not ported])
    {
      const PoseData& balancePose = balanceBehaviourInterface.out.armBalancePose[i];
      const float impBalance = balanceBehaviourInterface.out.armBalancePoseImportance[i];
      const PoseData& steppingPose = balanceManagement.m_steppingBalance.out.armPose[i];
      const float impStepping = balanceManagement.m_steppingBalance.out.armPoseImportance[i];
      if (impBalance > 0.0f || impStepping > 0.0f)
      {
        PoseData combined = balancePose * impBalance;
        float importance = impBalance;
        if (impStepping > 0.0f)
        {
          combined *= 1.0f - impStepping;
          combined += steppingPose * impStepping;
          importance += impStepping * (1.0f - importance);
        }
        if (importance > 0.0f)
        {
          combined *= 1.0f / importance;
          combined.postCombine();
        }
        arms[i].m_pose.in.poseLowImp = combined;
        arms[i].m_pose.in.poseLowImpImportance = importance;
      }
      else
      {
        arms[i].m_pose.in.poseLowImpImportance = 0.0f;
      }
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
// Copies the behaviour interface outputs into the balance management and body frame child module
// inputs before their update (update phase).
//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::combineBalanceUpdateInputs()
{
  // BalanceManagement inputs.
  // in.supportWithLegs / supportWithArms = balanceBehaviourInterface.out.supportWithLegs/Arms
  balanceManagement.in.supportWithLegs = balanceBehaviourInterface.out.supportWithLegs;
  balanceManagement.in.supportWithArms = balanceBehaviourInterface.out.supportWithArms;

  // StaticBalance inputs (all from the behaviour interface; other sources not ported yet).
  StaticBalance& sb = balanceManagement.m_staticBalance;
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumHeads; ++i)
  {
    sb.in.headPoseEndRelativeToRoot[i] = balanceBehaviourInterface.out.headBalancePoseEndRelativeToRoot[i];
    sb.in.headPoseEndRelativeToRootImportance[i] =
      balanceBehaviourInterface.out.headBalancePoseEndRelativeToRootImportance[i];
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumSpines; ++i)
  {
    sb.in.spinePoseEndRelativeToRoot[i] = balanceBehaviourInterface.out.spineBalancePoseEndRelativeToRoot[i];
    sb.in.spinePoseEndRelativeToRootImportance[i] =
      balanceBehaviourInterface.out.spineBalancePoseEndRelativeToRootImportance[i];
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
  {
    sb.in.legPoseEndRelativeToRoot[i] = balanceBehaviourInterface.out.legBalancePoseEndRelativeToRoot[i];
    sb.in.legPoseEndRelativeToRootImportance[i] =
      balanceBehaviourInterface.out.legBalancePoseEndRelativeToRootImportance[i];
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumArms; ++i)
  {
    sb.in.armPoseEndRelativeToRoot[i] = balanceBehaviourInterface.out.armBalancePoseEndRelativeToRoot[i];
    sb.in.armPoseEndRelativeToRootImportance[i] =
      balanceBehaviourInterface.out.armBalancePoseEndRelativeToRootImportance[i];
  }
  sb.in.balanceUsingAnimationHorizontalPelvisOffsetAmount =
    balanceBehaviourInterface.out.balanceUsingAnimationHorizontalPelvisOffsetAmount;
  // in.targetPelvisDirection = balanceBehaviourInterface.out.targetPelvisDirection
  sb.in.targetPelvisDirection = balanceBehaviourInterface.out.targetPelvisDirection;
  sb.in.targetPelvisDirectionImportance = balanceBehaviourInterface.out.targetPelvisDirectionImportance;
  // TODO(port): targetPelvisOrientation comes from the aim behaviour interface (not ported).
  // TODO(port): balanceOffsetFwd/Right come from the idle-awake behaviour interface (not ported).
  // TODO(port): stabilisingCrouchDown/PitchAmount come from the protect behaviour interface (not ported).

  // SteppingBalance inputs (all from the behaviour interface).
  SteppingBalance& stb = balanceManagement.m_steppingBalance;
  stb.in.steppingBalanceParameters = balanceBehaviourInterface.out.steppingBalanceParameters;
  stb.in.steppingBalanceParametersImportance = balanceBehaviourInterface.out.steppingBalanceParametersImportance;
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumArms; ++i)
  {
    stb.in.armReadyPoseEndRelativeToRoot[i] = balanceBehaviourInterface.out.armReadyPoseEndRelativeToRoot[i];
    stb.in.armReadyPoseEndRelativeToRootImportance[i] =
      balanceBehaviourInterface.out.armReadyPoseEndRelativeToRootImportance[i];
    stb.in.armBalancePoseEndRelativeToRoot[i] = balanceBehaviourInterface.out.armBalancePoseEndRelativeToRoot[i];
    stb.in.armBalancePoseEndRelativeToRootImportance[i] =
      balanceBehaviourInterface.out.armBalancePoseEndRelativeToRootImportance[i];
  }

  // SupportPolygon include flags (standing). The sitting support polygon's include flags come from
  // the sit behaviour interface (not ported yet).
  bodyFrame.m_supportPolygon.in.includeLegSupportPoints = balanceBehaviourInterface.out.supportWithLegs;
  bodyFrame.m_supportPolygon.in.includeArmSupportPoints = balanceBehaviourInterface.out.supportWithArms;

  // BodyBalance inputs.
  BodyBalance& bb = bodyFrame.m_bodyBalance;
  bb.in.balanceParameters = balanceBehaviourInterface.out.balanceParameters;
  bb.in.balanceParametersImportance = balanceBehaviourInterface.out.balanceParametersImportance;
  bb.in.balancePoseClamping = balanceBehaviourInterface.out.balancePoseClamping;
  bb.in.balancePoseClampingImportance = balanceBehaviourInterface.out.balancePoseClampingImportance;
  bb.in.stepRecoveryParameters = balanceBehaviourInterface.out.stepRecoveryParameters;
  bb.in.stepRecoveryParametersImportance = balanceBehaviourInterface.out.stepRecoveryParametersImportance;
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumSpines; ++i)
  {
    bb.in.spinePoseEndRelativeToRoot[i] = balanceBehaviourInterface.out.spineBalancePoseEndRelativeToRoot[i];
    bb.in.spinePoseEndRelativeToRootImportance[i] =
      balanceBehaviourInterface.out.spineBalancePoseEndRelativeToRootImportance[i];
  }
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
  {
    bb.in.legEndRelativeToRoot[i] = balanceBehaviourInterface.out.legBalancePoseEndRelativeToRoot[i];
    bb.in.legEndRelativeToRootImportance[i] =
      balanceBehaviourInterface.out.legBalancePoseEndRelativeToRootImportance[i];
  }
  bb.in.balanceUsingAnimationHorizontalPelvisOffsetAmount =
    balanceBehaviourInterface.out.balanceUsingAnimationHorizontalPelvisOffsetAmount;
  bb.in.enableSupportOnLegs = balanceBehaviourInterface.out.supportWithLegs;
  bb.in.enableSupportOnArms = balanceBehaviourInterface.out.supportWithArms;
  bb.in.enableStepOnLegs = balanceBehaviourInterface.out.stepWithLegs;
  bb.in.enableStepOnArms = balanceBehaviourInterface.out.stepWithArms;
}

//----------------------------------------------------------------------------------------------------------------------
// This calls child module updates first then forwards network data to the limbs before the limb updates
// and then the physics. The role of this update is to read the control data
// from each limb and pass it into the limb objects.
//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::update(float timeStep)
{
  static int s_dbgUpdateCount = 0;
  if (::getenv("CE_DEBUG_EPH") && (s_dbgUpdateCount++ % 360 == 0))
  {
    std::printf("[NetDbg] MyNetwork::update limb0 enabled=%d\n",
      (int)m_character->getBody().getLimb(0).getIsOutputEnabledOnAnyJoint());
  }

  setProperties();

  executeNetworkUpdate(timeStep);

  // TODO(port): the physics-sleeping disable logic reads the ragdoll/animate behaviour interface
  // outputs (and iterates the character's behaviours by manifest ID); those interfaces are not
  // ported yet, and the rig interface has no disableSleeping() equivalent, so this is skipped.

  // This is code specific to the main network, it will write to the limb structures
  static const int maxLimbControls =
    NetworkConstants::networkMaxNumArms + NetworkConstants::networkMaxNumHeads +
    NetworkConstants::networkMaxNumLegs + NetworkConstants::networkMaxNumSpines;
  const LimbControl* limbControls[maxLimbControls];
  float limbControlImportances[maxLimbControls];

  // dummy for if the limbs are not enabled
  // notice that we override the damping ratio with a raw damping since relaxStiffness may be 0
  LimbControl emptyControl(
    data.relaxStiffness, data.normalDampingRatio, data.relaxDriveCompensation);
  emptyControl.setImplicitStiffness(0.0f);
  emptyControl.setDamping(data.minDamping);

  // Characteristics behaviour controls the soft limit stiffness scale.
  // TODO(port): characteristicsBehaviourInterface is not ported yet - no reduction applied.
  const float wholeBodySoftLimitStiffnessScale = 1.0f;

  for (uint32_t i = 0; i < m_character->getBody().m_definition->m_numArmLimbs; ++i)
  {
    uint32_t index = data.firstArmRigIndex + i;
    limbControls[index] = arms[i].out.controlImportance ? &arms[i].out.control : &emptyControl;
    limbControlImportances[index] = arms[i].out.controlImportance;

    // Soft limits are adjusted based on the strength of each limb.
    // TODO(port): arm soft limit stiffness reduction from the characteristics behaviour interface.
    const float limbSoftLimitStiffnessScale = 1.0f;
    adjustLimbSoftLimits(index, limbControls[index], limbSoftLimitStiffnessScale * wholeBodySoftLimitStiffnessScale);
  }

  for (uint32_t i = 0; i < m_character->getBody().m_definition->m_numHeadLimbs; ++i)
  {
    uint32_t index = data.firstHeadRigIndex + i;
    limbControls[index] = heads[i].out.controlImportance ? &heads[i].out.control : &emptyControl;
    limbControlImportances[index] = heads[i].out.controlImportance;

    // Soft limits are adjusted based on the strength of each limb.
    // TODO(port): head soft limit stiffness reduction from the characteristics behaviour interface.
    const float limbSoftLimitStiffnessScale = 1.0f;
    adjustLimbSoftLimits(index, limbControls[index], limbSoftLimitStiffnessScale * wholeBodySoftLimitStiffnessScale);
  }

  for (uint32_t i = 0; i < m_character->getBody().m_definition->m_numLegLimbs; ++i)
  {
    uint32_t index = data.firstLegRigIndex + i;
    limbControls[index] = legs[i].out.controlImportance ? &legs[i].out.control : &emptyControl;
    limbControlImportances[index] = legs[i].out.controlImportance;

    // Soft limits are adjusted based on the strength of each limb.
    // TODO(port): leg soft limit stiffness reduction from the characteristics behaviour interface.
    const float limbSoftLimitStiffnessScale = 1.0f;
    adjustLimbSoftLimits(index, limbControls[index], limbSoftLimitStiffnessScale * wholeBodySoftLimitStiffnessScale);
  }

  for (uint32_t i = 0; i < m_character->getBody().m_definition->m_numSpineLimbs; ++i)
  {
    uint32_t index = data.firstSpineRigIndex + i;
    limbControls[index] = spines[i].out.controlImportance ? &spines[i].out.control : &emptyControl;
    limbControlImportances[index] = spines[i].out.controlImportance;

    // Soft limits are adjusted based on the strength of each limb.
    // TODO(port): spine soft limit stiffness reduction from the characteristics behaviour interface.
    const float limbSoftLimitStiffnessScale = 1.0f;
    adjustLimbSoftLimits(index, limbControls[index], limbSoftLimitStiffnessScale * wholeBodySoftLimitStiffnessScale);
  }

  // Update limb's end-effector constraints
  // First, find out if and which end-constraint allows it to be broken when hands are crossed:
  // Choose the one with maximum HoldBreakageOpportunity.
  float maxBreakageOpportunity = 0.000001f;
  uint32_t armBreakageIndex = data.numArms; // impossible index
  for (uint32_t i = 0; i < data.numArms; i++)
  {
    float breakageOpportunity = arms[i].out.holdBreakageOpportunity;
    if (breakageOpportunity > maxBreakageOpportunity)
    {
      armBreakageIndex = i;
      maxBreakageOpportunity = breakageOpportunity;
    }
  }

  for (uint32_t i = 0; i < data.numArms; i++)
  {
    Limb& limb = m_character->getBody().getLimb(data.firstArmRigIndex + i);
    EndConstraint& endConstraint = limb.getEndConstraint();
    const EndConstraintControl& holdParams = arms[i].out.endConstraint;
    // only update these parameters if not constrained yet. If already grabbing, cached values are used.
    if ((i != armBreakageIndex) /*&& !endConstraint.isConstrained()*/ && arms[i].out.endConstraintImportance > 0.0f)
    {
      endConstraint.doConstrain(true);
      endConstraint.setDesiredTransformWs(holdParams.desiredTM, holdParams.targetShapeID);
      endConstraint.setLockedDofs(holdParams.lockedLinearDofs, holdParams.lockedAngularDofs);
      endConstraint.disableCollisions(holdParams.disableCollisions);
      endConstraint.constrainOnContact(holdParams.constrainOnContact);
      endConstraint.setSeparationThresholds(holdParams.createDistance, holdParams.destroyDistance,
        holdParams.startOrientationAngle, holdParams.stopOrientationAngle);
      endConstraint.useCheatForces(holdParams.useCheatForces);
    }
    // this needs to be set irrespective, to disable when already constrained
    else if (arms[i].out.endConstraintImportance == 0.0f || i == armBreakageIndex)
    {
      endConstraint.doConstrain(false);
      endConstraint.constrainOnContact(false);
    }
  }

  // Note that we should allow for strength increasing here
  // TODO(port): whole body strength / control compensation / external compliance reductions come from
  // the characteristics behaviour interface (not ported yet) - no reductions applied.
  float wholeBodyStrengthScale = 1.0f;
  float wholeBodyStrengthScaleSquared  = sqr(wholeBodyStrengthScale);
  float wholeBodyControlCompensationScale = 1.0f;
  float wholeBodyExternalComplianceScale = 1.0f;

  for (uint32_t i = 0; i < (uint32_t)m_character->getBody().m_definition->m_numLimbs; ++i)
  {
    Limb& limb = m_character->getBody().getLimb(i);

    // fill in the limb effector params from the control
    const LimbControl* lc = limbControls[i];
    const float maxDriveVelocityOffset = SCALE_DIST(1.2f);
    if (getDebugInterface())
    {
      float stiffness = sqrtf(lc->getStrength());
      float stiffnessFraction = stiffness / data.normalStiffness;
      limb.setDebugControlAmounts(*lc->getControlAmounts(), stiffnessFraction);
    }

    float strength = lc->getStrength();
    strength = clampValue(strength, 0.0f, sqr(data.maxStiffness));
    float damping = lc->getDamping();
    float driveCompensation = lc->getDriveCompensation();
    float implicitStiffness = lc->getImplicitStiffness();
    // fast blend with the empty control, ignoring bits that don't matter
    float blend = 1.0f - limbControlImportances[i];
    strength += (emptyControl.getStrength() - strength) * blend;
    damping += (emptyControl.getDamping() - damping) * blend;
    driveCompensation += (emptyControl.getDriveCompensation() - driveCompensation) * blend;
    implicitStiffness += (emptyControl.getImplicitStiffness() - implicitStiffness) * blend;

    LimbInterface::EffectorControlParams ecp =
    {
      // target and root data (geometry + weights)
      lc->getTargetPos(),
      lc->getTargetNormal(),
      lc->getLocalNormalVector(),
      lc->getTargetOrientation(),
      lc->getTargetsVelocity(),
      lc->getTargetsAngularVelocity(),

      lc->getExpectedRootPosForTarget(),
      lc->getExpectedRootOrientationForTarget(),
      lc->getRootsVelocity(),
      lc->getRootsAngularVelocity(),

      lc->getPositionWeight(),
      lc->getNormalWeight(),
      lc->getOrientationWeight(),
      lc->getRootPositionWeight(),
      lc->getRootOrientationWeight(),

      strength * wholeBodyStrengthScaleSquared,
      maximum(damping, data.minDamping) * wholeBodyStrengthScale,
      driveCompensation * wholeBodyControlCompensationScale,
      wholeBodyExternalComplianceScale,
      implicitStiffness,
      maxDriveVelocityOffset,
      lc->getTargetDeltaStep(),
      lc->getSwivelAmount(),
      lc->getStrengthReductionTowardsEnd(),
      lc->getUseIncrementalIK()
    };

    limb.setEffectorControlParams(ecp);

    limb.applySkinWidthIncrease(lc->getSkinWidthIncrease());
    limb.setEndFrictionScale(lc->getEndFrictionScale());

    // Configure per-limb gravity compensation parameters:
    // The end is supported if it is either set to supported or if externally supported
    bool limbEndSupported = limbControls[i]->getEndSupportAmount() > 0.0f || limb.getEndIsExternallySupported();
    m_character->getBody().m_gravComp->setLimbEndSupported(i, limbEndSupported);

    // This code prevents the ankles moving in non-support behaviours
    limb.setLeafLimitScale(1.0f);
    if (limb.getType() == LimbTypeEnum::L_leg)
    {
      bool useAnkleRange = legs[i - data.firstLegRigIndex].out.useFullAnkleRange;
      if (!useAnkleRange)
      {
        limb.setLeafLimitScale(0.01f);
      }
    }
    else if (limb.getType() == LimbTypeEnum::L_arm)
    {
      limb.setLeafLimitScale(1.0f - arms[i - data.firstArmRigIndex].out.wristLimitReduction);
    }
    const bool limbRootSupported =
      limb.getRootIsExternallySupported() || limbControls[i]->getRootSupportedAmount() > 0.0f;
    m_character->getBody().m_gravComp->setLimbRootSupported(i, limbRootSupported);
    m_character->getBody().m_gravComp->setSupportForceMultiplier(i, limbControls[i]->getSupportForceMultiplier());
    // here we convert the gravity compensation from the limb into a simple multiplier for GC
    float GCmultiplier = minimum(
      limbControls[i]->getGravityCompensation() * sqrtf(ecp.strength) / data.normalStiffness, 1.0f);
    m_character->getBody().m_gravComp->setLimbGravityCompensationMultiplier(i, GCmultiplier);

    // We only want to use the collision set info if it came from a single source - i.e. if
    // importance is basically 1.
    limb.activateCollisionGroupIndex(-1); // default
    if (limbControlImportances[i] > 0.9999f)
    {
      float indexF = lc->getCollisionGroupIndex();
      int index = indexF > 0.0f ? (int) (indexF + 0.5f) : (int) (indexF - 0.5f);
      if (index >= 0)
        limb.activateCollisionGroupIndex(index);
    }
  }

  // Configure the gravity compensation
  // the ZMPOffset is a lean vector based on clamping the centre of mass to the support polygon in bodyFrame
  Vector3 ZMPOffset = bodyFrame.feedOut.leanVector * -1.0f;
  ZMPOffset -= data.up * data.up.dot(ZMPOffset); // flatten it
  m_character->getBody().m_gravComp->setZMPOffset(ZMPOffset);
  m_character->getBody().m_gravComp->setBridgeSupportLimb(data.firstSpineRigIndex);
}

//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::executeNetworkUpdate(float timeStep)
{
  DebugInterface* dbg = getDebugInterface();

  // 1. The behaviour interface converts the behaviour parameters into the network inputs.
  balanceBehaviourInterface.update(timeStep, dbg);
  lookBehaviourInterface.update(timeStep, dbg);
  writheBehaviourInterface.update(timeStep, dbg);
  hazardManagement.update(timeStep, dbg);

  // 2. Balance management: the static and stepping balance modules (need the BI outputs from this
  // frame and the feedback-combined inputs from the previous frame's feedback).
  combineBalanceUpdateInputs();
  balanceManagement.m_staticBalance.update(timeStep, dbg);
  balanceManagement.m_steppingBalance.update(timeStep, dbg);
  balanceManagement.combineOutputs();
  // bodyBalance.in.pelvisRelSupport = balanceManagement.out.pelvisRelSupport
  bodyFrame.m_bodyBalance.in.pelvisRelSupport = balanceManagement.out.pelvisRelSupport;
  bodyFrame.m_bodyBalance.in.pelvisRelSupportImportance = balanceManagement.out.pelvisRelSupportImportance;

  // 3. BodyFrame children: the support polygons collect the support points from the limb standing
  // support modules, the body balance does the balancing, and the balance assistant applies its
  // global assistance forces.
  bodyFrame.m_supportPolygon.update(timeStep, dbg);
  bodyFrame.m_sittingSupportPolygon.update(timeStep, dbg);
  // bodyBalance.in.supportPolygon = bodyFrame.supportPolygon.out.polygon
  bodyFrame.m_bodyBalance.in.supportPolygon = bodyFrame.m_supportPolygon.out.polygon;
  bodyFrame.m_bodyBalance.in.supportPolygonImportance = bodyFrame.m_supportPolygon.out.polygonImportance;
  bodyFrame.m_bodyBalance.update(timeStep, dbg);
  // The balance assistant's targets come from the body balance outputs of this frame.
  bodyFrame.m_balanceAssistant.in.desiredPelvisTM = bodyFrame.m_bodyBalance.out.targetPelvisTM;
  bodyFrame.m_balanceAssistant.in.desiredPelvisTMImportance = bodyFrame.m_bodyBalance.out.targetPelvisTMImportance;
  bodyFrame.m_balanceAssistant.in.balanceAmount = bodyFrame.m_bodyBalance.feedOut.balanceAmount;
  bodyFrame.m_balanceAssistant.in.balanceAmountImportance = 1.0f;
  bodyFrame.m_balanceAssistant.in.balanceAssistanceParameters =
    balanceBehaviourInterface.out.balanceAssistanceParameters;
  bodyFrame.m_balanceAssistant.in.balanceAssistanceParametersImportance =
    balanceBehaviourInterface.out.balanceAssistanceParametersImportance;
  bodyFrame.m_balanceAssistant.update(timeStep, dbg);

  // 4. BodySection children: the rotate/position cores forward the core requests, then the body
  // sections combine their outputs for the spine/head inputs.
  upperBody.combineInputs();
  upperBody.m_rotate.update(timeStep, dbg);
  upperBody.m_position.update(timeStep, dbg);
  upperBody.combineOutputs();
  lowerBody.combineInputs();
  lowerBody.m_rotate.update(timeStep, dbg);
  lowerBody.m_position.update(timeStep, dbg);
  lowerBody.combineOutputs();

  combineUpdateInputs();

  for (uint32_t i = 0; i < data.numArms; ++i)
  {
    arms[i].update(timeStep, dbg);
  }
  for (uint32_t i = 0; i < data.numLegs; ++i)
  {
    legs[i].update(timeStep, dbg);
  }
  for (uint32_t i = 0; i < data.numSpines; ++i)
  {
    spines[i].update(timeStep, dbg);
  }
  for (uint32_t i = 0; i < data.numHeads; ++i)
  {
    heads[i].update(timeStep, dbg);
  }
}

//----------------------------------------------------------------------------------------------------------------------
// Copies the (junction-combined) feedback input values between the modules before their feedback.
//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::combineFeedbackInputs()
{
  // Body section feedback combining.
  upperBody.feedIn.externallyControlledAmount = spines[0].feedOut.pelvisControlledAmount;
  lowerBody.feedIn.externallyControlledAmount = spines[0].feedOut.chestControlledAmount;
  // feedIn.controlledAmount = sum of the standingSupport chest/pelvis control amounts.
  upperBody.feedIn.controlledAmount = 0.0f;
  for (uint32_t i = 0; i < data.numArms; ++i)
  {
    upperBody.feedIn.controlledAmount += arms[i].m_standingSupport.feedOut.chestControlAmount;
  }
  lowerBody.feedIn.controlledAmount = 0.0f;
  for (uint32_t i = 0; i < data.numLegs; ++i)
  {
    lowerBody.feedIn.controlledAmount += legs[i].m_standingSupport.feedOut.pelvisControlAmount;
  }
  // feedIn.oneWayRotationRequest / oneWayTranslationRequest = spines[0].feedOut.upstream/downstream
  // requests (upper/lower body respectively).
  upperBody.feedIn.oneWayRotationRequest = spines[0].feedOut.upstreamOnlyRotationRequest;
  upperBody.feedIn.oneWayRotationRequestImportance = spines[0].feedOut.upstreamOnlyRotationRequestImportance;
  upperBody.feedIn.oneWayTranslationRequest = spines[0].feedOut.upstreamOnlyTranslationRequest;
  upperBody.feedIn.oneWayTranslationRequestImportance = spines[0].feedOut.upstreamOnlyTranslationRequestImportance;
  lowerBody.feedIn.oneWayRotationRequest = spines[0].feedOut.downstreamOnlyRotationRequest;
  lowerBody.feedIn.oneWayRotationRequestImportance = spines[0].feedOut.downstreamOnlyRotationRequestImportance;
  lowerBody.feedIn.oneWayTranslationRequest = spines[0].feedOut.downstreamOnlyTranslationRequest;
  lowerBody.feedIn.oneWayTranslationRequestImportance = spines[0].feedOut.downstreamOnlyTranslationRequestImportance;
  // TODO(port): feedIn.rotationRequest / translationRequest come from the brace/reach/dodge modules
  // (not ported yet) - left at defaults.
  upperBody.feedIn.inContact =
    heads[0].feedOut.inContact || arms[0].feedOut.inContact || arms[1].feedOut.inContact ||
    spines[0].feedOut.inContact;
  lowerBody.feedIn.inContact =
    legs[0].feedOut.inContact || legs[1].feedOut.inContact || spines[0].feedOut.inContact;
  // feedOut.controlledAmount = maxFloatValue(feedIn.controlledAmount, feedIn.externallyControlledAmount)
  upperBody.feedOut.controlledAmount =
    maximum(upperBody.feedIn.controlledAmount, upperBody.feedIn.externallyControlledAmount);
  lowerBody.feedOut.controlledAmount =
    maximum(lowerBody.feedIn.controlledAmount, lowerBody.feedIn.externallyControlledAmount);

  // Support polygon feedIn: the support points from the limb standing support modules (legs first,
  // then arms, then the spine root support point from the spine support module).
  for (uint32_t i = 0; i < data.numLegs; ++i)
  {
    bodyFrame.m_supportPolygon.feedIn.supportPoints[i] = legs[i].m_standingSupport.feedOut.endSupportPoint;
    bodyFrame.m_supportPolygon.feedIn.supportPointsImportance[i] =
      legs[i].m_standingSupport.feedOut.endSupportPointImportance;
  }
  for (uint32_t i = 0; i < data.numArms; ++i)
  {
    bodyFrame.m_supportPolygon.feedIn.supportPoints[NetworkConstants::networkMaxNumLegs + i] =
      arms[i].m_standingSupport.feedOut.endSupportPoint;
    bodyFrame.m_supportPolygon.feedIn.supportPointsImportance[NetworkConstants::networkMaxNumLegs + i] =
      arms[i].m_standingSupport.feedOut.endSupportPointImportance;
  }
  for (uint32_t i = 0; i < data.numSpines; ++i)
  {
    bodyFrame.m_supportPolygon.feedIn.supportPoints[
      NetworkConstants::networkMaxNumLegs + NetworkConstants::networkMaxNumArms + i] =
        spines[i].m_support.feedOut.rootSupportPoint;
    bodyFrame.m_supportPolygon.feedIn.supportPointsImportance[
      NetworkConstants::networkMaxNumLegs + NetworkConstants::networkMaxNumArms + i] =
        spines[i].m_support.feedOut.rootSupportPointImportance;
  }
  bodyFrame.m_supportPolygon.feedIn.fullySupported = spines[0].feedOut.externalSupportAmount;
  // The sitting support polygon shares the same support points connection.
  bodyFrame.m_sittingSupportPolygon.feedIn = bodyFrame.m_supportPolygon.feedIn;
  // TODO(port): the sitting support polygon's include flags (in.includeLeg/SpineSupportPoints)
  // come from the sit behaviour interface (not ported yet) - left at defaults. The standing
  // support polygon's include flags are wired from the balance behaviour interface at update time.

  // Balance assistant feedIn: isStepping from the leg step modules.
  for (uint32_t i = 0; i < data.numLegs; ++i)
  {
    bodyFrame.m_balanceAssistant.feedIn.isStepping[i] = legs[i].m_step.feedOut.isStepping;
  }

  // Backdoor set body frame feedin to ensure it's valid.
  bodyFrame.feedIn.externalSpineSupportAmount = data.spineLimbSharedStates[0].m_externalSupportAmount;

  // feedIn.chestState = spines[0].feedOut.chestState
  bodyFrame.feedIn.chestState = spines[0].feedOut.chestState;

  // feedIn.averageShoulders = average(arms[*].feedOut.basePosition)
  if (data.numArms > 0)
  {
    Vector3 averageShoulders(Vector3::InitZero);
    for (uint32_t i = 0; i < data.numArms; ++i)
    {
      averageShoulders += arms[i].feedOut.basePosition;
    }
    averageShoulders *= 1.0f / data.numArms;
    bodyFrame.feedIn.averageShoulders = averageShoulders;
  }

  // feedIn.averageHips = average(legs[*].feedOut.hipPosition)
  if (data.numLegs > 0)
  {
    Vector3 averageHips(Vector3::InitZero);
    for (uint32_t i = 0; i < data.numLegs; ++i)
    {
      averageHips += legs[i].feedOut.hipPosition;
    }
    averageHips *= 1.0f / data.numLegs;
    bodyFrame.feedIn.averageHips = averageHips;
  }

  // feedIn.legsInContact = isBoolSet(legs[*].feedOut.inContact)
  bodyFrame.feedIn.legsInContact = false;
  for (uint32_t i = 0; i < data.numLegs; ++i)
  {
    bodyFrame.feedIn.legsInContact = bodyFrame.feedIn.legsInContact || legs[i].feedOut.inContact;
  }
  // feedIn.spineInContact = spines[0].feedOut.inContact
  bodyFrame.feedIn.spineInContact = spines[0].feedOut.inContact;
  // feedIn.maxLegCollidingTime = maxFloatValue(legs[*].feedOut.collidingTime)
  bodyFrame.feedIn.maxLegCollidingTime = 0.0f;
  for (uint32_t i = 0; i < data.numLegs; ++i)
  {
    bodyFrame.feedIn.maxLegCollidingTime = maximum(bodyFrame.feedIn.maxLegCollidingTime, legs[i].feedOut.collidingTime);
  }
  // feedIn.isBodyBarFeetContacting = isBoolSet(legs[*].feedOut.limbBarEndIsColliding,
  //   arms[*].feedOut.inContact, heads[*].feedOut.inContact, spines[*].feedOut.inContact)
  bodyFrame.feedIn.isBodyBarFeetContacting = false;
  for (uint32_t i = 0; i < data.numLegs; ++i)
  {
    bodyFrame.feedIn.isBodyBarFeetContacting =
      bodyFrame.feedIn.isBodyBarFeetContacting || legs[i].feedOut.limbBarEndIsColliding;
  }
  for (uint32_t i = 0; i < data.numArms; ++i)
  {
    bodyFrame.feedIn.isBodyBarFeetContacting =
      bodyFrame.feedIn.isBodyBarFeetContacting || arms[i].feedOut.inContact;
  }
  for (uint32_t i = 0; i < data.numHeads; ++i)
  {
    bodyFrame.feedIn.isBodyBarFeetContacting =
      bodyFrame.feedIn.isBodyBarFeetContacting || heads[i].feedOut.inContact;
  }
  for (uint32_t i = 0; i < data.numSpines; ++i)
  {
    bodyFrame.feedIn.isBodyBarFeetContacting =
      bodyFrame.feedIn.isBodyBarFeetContacting || spines[i].feedOut.inContact;
  }
  // feedIn.isInContact = isBoolSet(legs/arms/heads/spines feedOut.inContact)
  bodyFrame.feedIn.isInContact = bodyFrame.feedIn.legsInContact || bodyFrame.feedIn.spineInContact;
  for (uint32_t i = 0; i < data.numArms; ++i)
  {
    bodyFrame.feedIn.isInContact = bodyFrame.feedIn.isInContact || arms[i].feedOut.inContact;
  }
  for (uint32_t i = 0; i < data.numHeads; ++i)
  {
    bodyFrame.feedIn.isInContact = bodyFrame.feedIn.isInContact || heads[i].feedOut.inContact;
  }

  // feedIn.averageOfSupportingFeet = average(legs[*].standingSupport.feedOut.endSupportPoint)
  // feedIn.averageOfSupportingHands = average(arms[*].standingSupport.feedOut.endSupportPoint)
  // feedIn.averageOfSupportingHandsAndFeet = average of both (junction semantics: importance-weighted
  // mean, importance = sum of squared importances over the total).
  {
    Vector3 averageFeet(Vector3::InitZero), averageHands(Vector3::InitZero);
    float totalImpFeet = 0.0f, totalImpHands = 0.0f;
    float sqrImpFeet = 0.0f, sqrImpHands = 0.0f;
    for (uint32_t i = 0; i < data.numLegs; ++i)
    {
      float imp = legs[i].m_standingSupport.feedOut.endSupportPointImportance;
      averageFeet += legs[i].m_standingSupport.feedOut.endSupportPoint * imp;
      totalImpFeet += imp;
      sqrImpFeet += imp * imp;
    }
    for (uint32_t i = 0; i < data.numArms; ++i)
    {
      float imp = arms[i].m_standingSupport.feedOut.endSupportPointImportance;
      averageHands += arms[i].m_standingSupport.feedOut.endSupportPoint * imp;
      totalImpHands += imp;
      sqrImpHands += imp * imp;
    }
    bodyFrame.feedIn.averageOfSupportingFeetImportance = 0.0f;
    if (totalImpFeet > g_minImportanceForJunction)
    {
      bodyFrame.feedIn.averageOfSupportingFeet = averageFeet / totalImpFeet;
      bodyFrame.feedIn.averageOfSupportingFeetImportance = sqrImpFeet / totalImpFeet;
    }
    bodyFrame.feedIn.averageOfSupportingHandsImportance = 0.0f;
    if (totalImpHands > g_minImportanceForJunction)
    {
      bodyFrame.feedIn.averageOfSupportingHands = averageHands / totalImpHands;
      bodyFrame.feedIn.averageOfSupportingHandsImportance = sqrImpHands / totalImpHands;
    }
    float totalImpAll = totalImpFeet + totalImpHands;
    bodyFrame.feedIn.averageOfSupportingHandsAndFeetImportance = 0.0f;
    if (totalImpAll > g_minImportanceForJunction)
    {
      bodyFrame.feedIn.averageOfSupportingHandsAndFeet = (averageFeet + averageHands) / totalImpAll;
      bodyFrame.feedIn.averageOfSupportingHandsAndFeetImportance = (sqrImpFeet + sqrImpHands) / totalImpAll;
    }
  }

  // BodyBalance feedback inputs.
  {
    BodyBalance& bb = bodyFrame.m_bodyBalance;
    // feedIn.limbSupportAmounts = direct(legs/arms standingSupport.feedOut.supportAmount)
    for (uint32_t i = 0; i < data.numLegs; ++i)
      bb.feedIn.limbSupportAmounts[i] = legs[i].m_standingSupport.feedOut.supportAmount;
    for (uint32_t i = 0; i < data.numArms; ++i)
      bb.feedIn.limbSupportAmounts[NetworkConstants::networkMaxNumLegs + i] =
        arms[i].m_standingSupport.feedOut.supportAmount;
    // feedIn.isSupportedByConstraint = isBoolSet(legs/arms feedOut.supportedByConstraint)
    bb.feedIn.isSupportedByConstraint = false;
    for (uint32_t i = 0; i < data.numLegs; ++i)
      bb.feedIn.isSupportedByConstraint = bb.feedIn.isSupportedByConstraint || legs[i].feedOut.supportedByConstraint;
    for (uint32_t i = 0; i < data.numArms; ++i)
      bb.feedIn.isSupportedByConstraint = bb.feedIn.isSupportedByConstraint || arms[i].feedOut.supportedByConstraint;
    // feedIn.limbEndOnGroundAmounts = direct(legs/arms feedOut.endOnGroundAmount)
    for (uint32_t i = 0; i < data.numLegs; ++i)
      bb.feedIn.limbEndOnGroundAmounts[i] = legs[i].feedOut.endOnGroundAmount;
    for (uint32_t i = 0; i < data.numArms; ++i)
      bb.feedIn.limbEndOnGroundAmounts[NetworkConstants::networkMaxNumLegs + i] = arms[i].feedOut.endOnGroundAmount;
    // feedIn.stepLengths = direct(legs/arms step.feedOut.stepLength)
    for (uint32_t i = 0; i < data.numLegs; ++i)
      bb.feedIn.stepLengths[i] = legs[i].m_step.feedOut.stepLength;
    for (uint32_t i = 0; i < data.numArms; ++i)
      bb.feedIn.stepLengths[NetworkConstants::networkMaxNumLegs + i] = arms[i].m_step.feedOut.stepLength;
    // feedIn.lowerPelvisDistance = maxFloat(legs[*].step.feedOut.lowerRootDistance,
    //   legs[*].standingSupport.feedOut.lowerRootDistance)
    bb.feedIn.lowerPelvisDistance = 0.0f;
    for (uint32_t i = 0; i < data.numLegs; ++i)
    {
      bb.feedIn.lowerPelvisDistance = maximum(bb.feedIn.lowerPelvisDistance,
        legs[i].m_step.feedOut.lowerRootDistance * legs[i].m_step.feedOut.lowerRootDistanceImportance);
      bb.feedIn.lowerPelvisDistance = maximum(bb.feedIn.lowerPelvisDistance,
        legs[i].m_standingSupport.feedOut.lowerRootDistance * legs[i].m_standingSupport.feedOut.lowerRootDistanceImportance);
    }
    // feedIn.isSteppingBeingSuppressed = isBoolSet(legs/arms step.feedOut.isSteppingBeingSuppressed)
    bb.feedIn.isSteppingBeingSuppressed = false;
    // feedIn.isStepping = direct(legs/arms step.feedOut.isStepping)
    // feedIn.isDoingRecoveryStep = isBoolSet(legs/arms step.feedOut.isDoingRecoveryStep)
    bb.feedIn.isDoingRecoveryStep = false;
    for (uint32_t i = 0; i < data.numLegs; ++i)
    {
      bb.feedIn.isStepping[i] = legs[i].m_step.feedOut.isStepping;
      bb.feedIn.isSteppingBeingSuppressed =
        bb.feedIn.isSteppingBeingSuppressed || legs[i].m_step.feedOut.isSteppingBeingSuppressed;
      bb.feedIn.isDoingRecoveryStep = bb.feedIn.isDoingRecoveryStep || legs[i].m_step.feedOut.isDoingRecoveryStep;
    }
    for (uint32_t i = 0; i < data.numArms; ++i)
    {
      bb.feedIn.isStepping[NetworkConstants::networkMaxNumLegs + i] = arms[i].m_step.feedOut.isStepping;
      bb.feedIn.isSteppingBeingSuppressed =
        bb.feedIn.isSteppingBeingSuppressed || arms[i].m_step.feedOut.isSteppingBeingSuppressed;
      bb.feedIn.isDoingRecoveryStep = bb.feedIn.isDoingRecoveryStep || arms[i].m_step.feedOut.isDoingRecoveryStep;
    }
    // feedIn.stepDir = average(legs[*].step.feedOut.stepDir, arms[*].step.feedOut.stepDir)
    {
      Vector3 stepDir(Vector3::InitZero);
      float totalImp = 0.0f;
      for (uint32_t i = 0; i < data.numLegs; ++i)
      {
        float imp = legs[i].m_step.feedOut.stepDirImportance;
        stepDir += legs[i].m_step.feedOut.stepDir * imp;
        totalImp += imp;
      }
      for (uint32_t i = 0; i < data.numArms; ++i)
      {
        float imp = arms[i].m_step.feedOut.stepDirImportance;
        stepDir += arms[i].m_step.feedOut.stepDir * imp;
        totalImp += imp;
      }
      if (totalImp > 0.0f)
      {
        stepDir *= 1.0f / totalImp;
        stepDir.normalise();
        bb.feedIn.stepDir = stepDir;
        bb.feedIn.stepDirImportance = 1.0f;
      }
      else
      {
        bb.feedIn.stepDirImportance = 0.0f;
      }
    }
    // feedIn.enableSupportOnLegs/Arms = balanceBehaviourFeedback.feedOut.supportWithLegs/Arms
    bb.feedIn.enableSupportOnLegs = balanceBehaviourFeedback.feedOut.supportWithLegs;
    bb.feedIn.enableSupportOnArms = balanceBehaviourFeedback.feedOut.supportWithArms;
  }

  // BalanceManagement feedback inputs.
  {
    // feedIn.impendingInstability = bodyFrame.feedOut.impendingInstability
    balanceManagement.feedIn.impendingInstability = bodyFrame.feedOut.impendingInstability;
    balanceManagement.feedIn.impendingInstabilityImportance = bodyFrame.feedOut.impendingInstabilityImportance;
    // feedIn.supportAmount = bodyFrame.feedOut.supportAmount
    balanceManagement.feedIn.supportAmount = bodyFrame.feedOut.supportAmount;
    // feedIn.pelvisRotationRequest = average(arms[*].reachForBodyPart.feedOut.rotationRequest
    //   [not ported], lowerBody.rotate.feedOut.rotationRequest)
    balanceManagement.feedIn.pelvisRotationRequest = lowerBody.m_rotate.feedOut.rotationRequest;
    balanceManagement.feedIn.pelvisRotationRequestImportance = lowerBody.m_rotate.feedOut.rotationRequestImportance;
    // feedIn.pelvisTranslationRequest = winnerTakesAll of the reach averages
    //   (only lowerBody.position.feedOut.translationRequest is ported)
    balanceManagement.feedIn.pelvisTranslationRequest = lowerBody.m_position.feedOut.translationRequest;
    balanceManagement.feedIn.pelvisTranslationRequestImportance =
      lowerBody.m_position.feedOut.translationRequestImportance;
    // TODO(port): pelvis/chestDirectionRequest come from the reach modules (not ported).
    // feedIn.isStepping = bodyFrame.bodyBalance.feedOut.isStepping
    balanceManagement.feedIn.isStepping = bodyFrame.m_bodyBalance.feedOut.isStepping;
  }

  // StaticBalance feedback inputs.
  {
    StaticBalance& sb = balanceManagement.m_staticBalance;
    // feedIn.supportTM = bodyFrame.bodyBalance.feedOut.supportTM
    sb.feedIn.supportTM = bodyFrame.m_bodyBalance.feedOut.supportTM;
    sb.feedIn.supportTMImportance = bodyFrame.m_bodyBalance.feedOut.supportTMImportance;
    // feedIn.currHeadEndPositions = heads[*].feedOut.currEndPartPosition
    for (uint32_t i = 0; i < data.numHeads; ++i)
      sb.feedIn.currHeadEndPositions[i] = heads[i].feedOut.currEndPartPosition;
    // the core requests are forwarded from the balance management feedIns
    sb.feedIn.pelvisRotationRequest = balanceManagement.feedIn.pelvisRotationRequest;
    sb.feedIn.pelvisRotationRequestImportance = balanceManagement.feedIn.pelvisRotationRequestImportance;
    sb.feedIn.pelvisTranslationRequest = balanceManagement.feedIn.pelvisTranslationRequest;
    sb.feedIn.pelvisTranslationRequestImportance = balanceManagement.feedIn.pelvisTranslationRequestImportance;
    sb.feedIn.pelvisDirectionRequest = balanceManagement.feedIn.pelvisDirectionRequest;
    sb.feedIn.pelvisDirectionRequestImportance = balanceManagement.feedIn.pelvisDirectionRequestImportance;
    sb.feedIn.chestDirectionRequest = balanceManagement.feedIn.chestDirectionRequest;
    sb.feedIn.chestDirectionRequestImportance = balanceManagement.feedIn.chestDirectionRequestImportance;
  }

  // SteppingBalance feedback inputs.
  {
    SteppingBalance& stb = balanceManagement.m_steppingBalance;
    // feedIn.isLegStepping = direct(legs[*].step.feedOut.isStepping)
    // feedIn.stepDir = direct(legs[*].step.feedOut.stepDir)
    for (uint32_t i = 0; i < data.numLegs; ++i)
    {
      stb.feedIn.isLegStepping[i] = legs[i].m_step.feedOut.isStepping;
      stb.feedIn.stepDir[i] = legs[i].m_step.feedOut.stepDir;
    }
    // feedIn.isDoingRecoveryStep = bodyFrame.bodyBalance.feedIn.isDoingRecoveryStep
    stb.feedIn.isDoingRecoveryStep = bodyFrame.m_bodyBalance.feedIn.isDoingRecoveryStep;
    // feedIn.centreOfMassBodyState = bodyFrame.feedOut.centreOfMassBodyState
    stb.feedIn.centreOfMassBodyState = bodyFrame.feedOut.centreOfMassBodyState;
    // feedIn.groundVel = bodyFrame.bodyBalance.out.groundVelocity
    stb.feedIn.groundVel = bodyFrame.m_bodyBalance.out.groundVelocity;
  }

  // BalanceBehaviourInterface feedback inputs.
  {
    // feedIn.balanceAmount = bodyFrame.bodyBalance.feedOut.balanceAmount
    balanceBehaviourInterface.feedIn.balanceAmount = bodyFrame.m_bodyBalance.feedOut.balanceAmount;
    // feedIn.supportTM = bodyFrame.bodyBalance.feedOut.supportTM
    balanceBehaviourInterface.feedIn.supportTM = bodyFrame.m_bodyBalance.feedOut.supportTM;
    balanceBehaviourInterface.feedIn.supportTMImportance = bodyFrame.m_bodyBalance.feedOut.supportTMImportance;
    // feedIn.supportVelocity = bodyFrame.bodyBalance.feedOut.supportVelocity
    balanceBehaviourInterface.feedIn.supportVelocity = bodyFrame.m_bodyBalance.feedOut.supportVelocity;
    // feedIn.steppingTime/stepCount/timeSinceLastStep = balanceManagement.steppingBalance.feedOut.*
    balanceBehaviourInterface.feedIn.steppingTime = balanceManagement.m_steppingBalance.feedOut.steppingTime;
    balanceBehaviourInterface.feedIn.stepCount = balanceManagement.m_steppingBalance.feedOut.stepCount;
    balanceBehaviourInterface.feedIn.timeSinceLastStep = balanceManagement.m_steppingBalance.feedOut.timeSinceLastStep;
    balanceBehaviourInterface.feedIn.timeSinceLastStepImportance = 1.0f;
    // feedIn.coMBodyState = bodyFrame.feedOut.centreOfMassBodyState
    balanceBehaviourInterface.feedIn.coMBodyState = bodyFrame.feedOut.centreOfMassBodyState;
    // feedIn.maxLegCollidingTime = bodyFrame.feedIn.maxLegCollidingTime
    balanceBehaviourInterface.feedIn.maxLegCollidingTime = bodyFrame.feedIn.maxLegCollidingTime;
    // feedIn.legStepFractions = legs[*].step.feedOut.stepFraction
    for (uint32_t i = 0; i < data.numLegs; ++i)
      balanceBehaviourInterface.feedIn.legStepFractions[i] = legs[i].m_step.feedOut.stepFraction;
  }
}

//----------------------------------------------------------------------------------------------------------------------
static EPH_INLINE bool isPartInContactWithPatch(const RigPart* const part, const int64_t patchShapeID)
{
  bool inContact = false;

  const uint16_t numContacts =
    RigPartUserData::getFromPart(part)->getNumContacts();
  for (uint16_t contactIndex = 0; (contactIndex < numContacts) && !inContact; ++contactIndex)
  {
    const int64_t collisionShapeId =
      RigPartUserData::getFromPart(part)->getContactedShapeID(contactIndex);
    // if the part contact id matches the patch id then the part is in contact with the patch
    inContact = (collisionShapeId == patchShapeID);
  }

  return inContact;
}

//----------------------------------------------------------------------------------------------------------------------
// Called after physics and after limb's post step. Reads the data from the limb and passes back up to its child limb
// modules.
//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::feedback(float timeStep)
{
  EPH_ASSERT(m_character);
  EPH_ASSERT(timeStep > 0.0f); // Guaranteed by Character::feedbackNetwork

  // update self avoidance data
  const Matrix34& pelvis =  m_character->getBody().getLimb(data.firstSpineRigIndex).getRootTransform();
  const Matrix34& chest =  m_character->getBody().getLimb(data.firstSpineRigIndex).getEndTransform();

  // Gravity & up/down
  data.gravity = m_character->getBody().getTotalGravity();
  data.gravityMagnitude = data.gravity.magnitude();
  if (data.gravityMagnitude > 0.0f)
  {
    data.down = data.gravity.getNormalised();
  }
  else
  {
    data.down = (pelvis.translation() - chest.translation()).getNormalised();
  }
  data.up = data.down * -1.0f;

  // acquire data for/from each limb and update corresponding state of limb modules in behaviour network

  // TODO(port): the brace patch contact test (updateArmOrLeg) requires the arm/leg brace modules,
  // which are not ported yet.

  //////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
  // Update the new shared limb data structures: arms, legs, spines, heads
  //
  DebugInterface* dbg = getDebugInterface();

  for (uint32_t i = 0; i < data.numArms; ++i)
  {
    Limb& limb = m_character->getBody().getLimb(data.firstArmRigIndex + i);
    data.armLimbSharedStates[i].update(*this, limb, timeStep, dbg);
  }
  for (uint32_t i = 0; i < data.numLegs; ++i)
  {
    Limb& limb = m_character->getBody().getLimb(data.firstLegRigIndex + i);
    data.legLimbSharedStates[i].update(*this, limb, timeStep, dbg);
  }
  for (uint32_t i = 0; i < data.numHeads; ++i)
  {
    data.headLimbSharedStates[i].update(
      *this, m_character->getBody().getLimb(data.firstHeadRigIndex + i), timeStep, dbg);
  }
  for (uint32_t i = 0; i < data.numSpines; ++i)
  {
    Limb& limb = m_character->getBody().getLimb(data.firstSpineRigIndex + i);
    data.spineLimbSharedStates[i].update(*this, limb, timeStep, dbg);
  }
  // note: this relies on data from spine 0 and legs updates so must come after
  data.spineLimbSharedStates[0].updateMainSpineExternalSupportAmount(*this);
  // summary body state.
  data.bodyLimbSharedState.update(*this,
    data.armLimbSharedStates, data.legLimbSharedStates, data.headLimbSharedStates, data.spineLimbSharedStates);

  // Debug viz for the average quantities calculated by the limb and body states updates.
  //
  if (dbg)
  {
    dbg->drawMatrix(data.bodyLimbSharedState.m_averageOfFeetTM, SCALE_DIST(0.2f));
    dbg->drawMatrix(data.bodyLimbSharedState.m_averageOfDefaultPoseFeetTMWorld, SCALE_DIST(0.5f));
    dbg->drawMatrix(data.bodyLimbSharedState.m_averageOfDefaultPoseShouldersTMWorld, SCALE_DIST(1.5f));
  }

  // TODO(port): the reachForBody hit info forwarding requires the reachForBody behaviour interface
  // and reachForBody module, which are not ported yet.

  // Special case code for getting most relevant ground contacts. Used in get-up, but may also be
  // useful in other behaviours. Basically it finds the contact closest to the requested normal in
  // the upper body and lower body by requesting the closest on each limb in turn
  bool upperContactRequest = upperBody.out.contactDirectionRequestImportance > 0.0f;
  bool lowerContactRequest = lowerBody.out.contactDirectionRequestImportance > 0.0f;
  if (upperContactRequest || lowerContactRequest)
  {
    float closestDistUpper = 1e10f;
    float closestDistLower = 1e10f;
    RigPartUserData* dataLower = 0;
    RigPartUserData* dataUpper = 0;
    for (uint32_t i = 0; i < (uint32_t)m_character->getBody().m_definition->m_numLimbs; i++)
    {
      Limb& limb = m_character->getBody().getLimb(i);
      float dist;
      RigPartUserData* userData = 0;
      if (limb.getDefinition()->m_type == LimbTypeEnum::L_leg)
      {
        userData = limb.getClosestContactInDirection(lowerBody.out.contactDirectionRequest, dist);
        if (lowerContactRequest && userData && dist < closestDistUpper)
        {
          closestDistUpper = dist;
          dataLower = userData;
        }
      }
      else
      {
        userData = limb.getClosestContactInDirection(upperBody.out.contactDirectionRequest, dist);
        if (upperContactRequest && userData && dist < closestDistLower)
        {
          closestDistLower = dist;
          dataUpper = userData;
        }
      }
    }

    if (dataUpper)
    {
      ContactInfo& contact = upperBody.feedIn.closestContact;
      contact.lastVelocity = dataUpper->getLastAverageVelocity();
      contact.lastPosition = dataUpper->getLastAveragePosition();
      contact.lastNormal = dataUpper->getLastAverageNormal();
      // Behaviours are normally interested mostly in forces - e.g. the foot/ground contact forces,
      // rather than impulses. If behaviours need to analyse impacts they should convert to impulse
      // using the timestep.
      contact.lastForce = dataUpper->getLastTotalImpulse() / timeStep;
    }

    if (dataLower)
    {
      ContactInfo& contact = lowerBody.feedIn.closestContact;
      contact.lastVelocity = dataLower->getLastAverageVelocity();
      contact.lastPosition = dataLower->getLastAveragePosition();
      contact.lastNormal = dataLower->getLastAverageNormal();
      contact.lastForce = dataLower->getLastTotalImpulse() / timeStep;
    }
  }

  // recursive feedback call to child modules
  executeNetworkFeedback(timeStep);
}

//----------------------------------------------------------------------------------------------------------------------
void MyNetwork::executeNetworkFeedback(float timeStep)
{
  DebugInterface* dbg = getDebugInterface();

  for (uint32_t i = 0; i < data.numArms; ++i)
  {
    arms[i].feedback(timeStep, dbg);
  }
  for (uint32_t i = 0; i < data.numLegs; ++i)
  {
    legs[i].feedback(timeStep, dbg);
  }
  for (uint32_t i = 0; i < data.numHeads; ++i)
  {
    heads[i].feedback(timeStep, dbg);
  }
  for (uint32_t i = 0; i < data.numSpines; ++i)
  {
    spines[i].feedback(timeStep, dbg);
  }

  combineFeedbackInputs();

  // The body balance runs before the body frame so the frame's support amount uses this frame's
  // balance amount; the behaviour interfaces run last as they report the network state back out.
  bodyFrame.m_bodyBalance.feedback(timeStep, dbg);
  balanceManagement.m_steppingBalance.feedback(timeStep, dbg);
  bodyFrame.feedback(timeStep, dbg);
  hazardManagement.feedback(timeStep, dbg);
  balanceBehaviourInterface.feedback(timeStep, dbg);
  balanceBehaviourFeedback.feedback(timeStep, dbg);
}

//----------------------------------------------------------------------------------------------------------------------
// ramps down large accelerations. The reason is that very large accelerations are usually caused by impulses
// rather than continuous accelerations, so they won't continue, and so this function ramps the perceived (continued)
// acceleration down to 0
bool MyNetwork::rampDownLargeAccelerations(Vector3& acc) const
{
  float maxAcc = data.dimensionalScaling.scaleAccel(20.0f); // consistent value used here for all modules that call this function
  float accMag2 = acc.magnitudeSquared();
  if (accMag2 > sqr(maxAcc))
  {
    float length = sqrtf(accMag2);
    float scale = (2.0f * maxAcc - length) / length;
    acc *= maximum(scale, 0.0f);
    return true; // we are ramping down
  }
  return false;
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 MyNetwork::smoothAcceleration(const Vector3& currentAcc, const Vector3& newAcc, float timeStep) const
{
  // this is exponential smoothing towards the passed in, new acceleration, stable at timeSteps
  Vector3 smoothedAcc = currentAcc;
  smoothExponential(smoothedAcc, timeStep, newAcc, data.dimensionalScaling.scaleTime(0.5f));
  // value ramping 0 up to 1 if acceleration is downwards like gravity
  float accDown = newAcc.dot(data.down);

  float ratioOfAccelerationToGravity = accDown / (data.gravityMagnitude + 1e-10f);
  float downScale = clampValue(ratioOfAccelerationToGravity, 0.000001f, 1.0f);

  // people are very sensitive to the feeling of falling, since it is important we give it high weight here
  Vector3 newAccDown = data.down * accDown;
  float fallSensitivity = data.dimensionalScaling.scaleFrequency(5.0f) * downScale;

  // again, apply smoothing
  smoothExponential(smoothedAcc, timeStep, newAccDown, 1.0f / fallSensitivity);
  return smoothedAcc;
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 MyNetwork::smoothAngularVelocity(const Vector3& currentAngVel, const Vector3& newAngVel, float timeStep) const
{
  Vector3 smoothedAngVel = currentAngVel;
  smoothExponential(smoothedAngVel, timeStep, newAngVel, data.dimensionalScaling.scaleTime(1.0f));
  return smoothedAngVel;
}

} // namespace eph
