#pragma once

// BalanceBehaviourInterface module: the behaviour-level class that owns and
// drives the balance network modules (ported from the BalanceBehaviourInterface
// module implementation). It converts the behaviour parameters into the
// network inputs (balance parameters, step parameters, poses, support/step
// enables, assistance parameters) and reports the balance state back out.
//
// Unlike the reference, which reads the parameters from a runtime behaviour
// node, this module owns a plain Params struct (defaults from the Balance
// behaviour definition) that the application can modify before or between
// updates.

#include "epinephrine/core/Module.h"
#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/behaviours/BalanceParameters.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/StepParameters.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
// A whole-body pose: per-limb end transforms relative to the limb roots, with per-limb weights
// (using the network limb indexing: arms, heads, legs, spines).
struct BodyPoseData
{
  float m_poseWeight = 1.0f;
  float m_poseWeights[NetworkConstants::networkMaxNumLimbs] = {};
  Matrix34 m_poseEndRelativeToRoots[NetworkConstants::networkMaxNumLimbs];
};

//----------------------------------------------------------------------------------------------------------------------
class BalanceBehaviourInterface : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour parameters (defaults from the Balance behaviour definition).
  struct Params
  {
    // Stand
    bool enableStand = true;
    bool supportWithArms = false;
    float footBalanceAmount = 481.191376f;
    float decelerationAmount = 0.549265f;
    float maxAngle = 60.0f;
    float footLength = 0.392197f;
    float lowerPelvisDistanceWhenFootLifts = 0.456781f;

    // Arm spin
    bool allowArmSpin = false;
    float spinAmount = 1.0f;
    float spinThreshold = 2.0f;

    // Step
    bool enableCollisionGroup = true;
    int32_t collisionGroupIndex = -1;
    bool stepWithLegs = true;
    bool stepWithArms = false;
    float suppressSteppingTime = 0.0f;
    float armSwingStrengthScaleWhenStepping = 0.5f;
    float stepCountResetTime = 1.0f;
    bool suppressFootCrossing = false;
    float footCrossingOffset = 0.1f;
    float stepPredictionTimeForward = 0.127242f;
    float stepPredictionTimeBackward = 0.408668f;
    float stepUpDistance = 0.702910f;
    float stepDownDistance = 0.945113f;
    float maxStepLength = 2.0f;
    float stepDownSpeed = 0.942423f;
    float footSeparationFraction = 0.8f;
    float alignFootToFloorWeight = 0.0f;
    float lowerPelvisAmount = 0.354872f;
    float strengthScale = 1.6f;
    float dampingRatioScale = 1.134721f;
    float steppingOrientationWeight = 0.475309f;
    float ikSubStep = 0.5f;
    float steppingGravityCompensation = 0.042387f;
    float steppingLimbLengthToAbort = 0.7f;
    float steppingRootDownSpeedToAbort = 1.0f;
    float steppingDirectionThreshold = -0.502405f;
    float steppingImplicitStiffness = 0.0f;

    // Look
    bool enableLook = true;
    int32_t stepsBeforeLooking = 3;
    float stopLookingTime = 1.0f;
    float minSpeedForLooking = 0.3f;
    float wholeBodyLook = 0.0f;
    float lookDownAngle = 20.0f;
    float lookWeight = 1.0f;

    // Step to recover
    bool stepToRecoverPose = true;
    float fwdDistanceToTriggerStep = 0.15f;
    float sidewaysDistanceToTriggerStep = 0.15f;
    float timeBeforeShiftingWeight = 0.2f;
    float weightShiftingTime = 0.5f;

    // Pose clamping
    bool enablePoseClamping = true;
    bool dynamicClamping = false;
    float minPelvisPitch = -45.0f;
    float maxPelvisPitch = 25.0f;
    float minPelvisRoll = -30.0f;
    float maxPelvisRoll = 30.0f;
    float minPelvisYaw = -45.0f;
    float maxPelvisYaw = 45.0f;
    float minPelvisHeight = 0.4f;
    float maxPelvisHeight = 1.0f;
    float pelvisPositionChangeTimescale = 0.3f;
    float pelvisOrientationChangeTimescale = 0.4f;

    // Stand pose
    bool useSingleFrameForBalancePose = false;
    float nonSupportingGravityCompensationScale = 0.0f;
    float nonSupportingDampingScale = 1.0f;
    float nonSupportingDriveCompensationScale = 0.2f;

    // Arm pose during step
    bool useSingleFrameForReadyPose = false;
    float armDisplacementTime = 1.0f;

    // Assistance
    bool enableAssistance = true;
    bool reduceAssistanceWhenFalling = true;
    float maxLinearAccelerationAssistance = 0.0f;
    float maxAngularAccelerationAssistance = 0.0f;
    float assistanceChestToPelvisRatio = 0.5f;

    // Emitted messages
    float fallenTimeToEmitRequests = 1.0f;

    // Desired pelvis direction
    bool ignoreDirectionWhenOutOfRange = false;
    float targetYawRight = -90.0f;
    float targetYawLeft = 90.0f;
    float targetPitchDown = -90.0f;
    float targetPitchUp = 90.0f;

    // Animation inputs (body poses). NOTE: the per-limb transforms default to identity; the
    // application should populate them from the character's default pose (Fase 3c).
    BodyPoseData balancePose;
    BodyPoseData readyPose;

    // Control params
    Vector3 targetVelocity{Vector3::InitZero};
    bool targetVelocityInCharacterSpace = false;
    float balanceFwdOffset = 0.0f;
    float balanceRightOffset = 0.0f;
    float legStepStrength[NetworkConstants::networkMaxNumLegs] = {1.0f, 1.0f};
    float armStepStrength[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f};
    bool lookInStepDirection = true;
    Vector3 targetPelvisDirection{Vector3::InitZero};
    float balanceWithAnimationPose = 0.0f;
    float legStandStrength[NetworkConstants::networkMaxNumLegs] = {1.0f, 1.0f};
    float armStandStrength[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f};
    Vector3 exclusionZonePoint{Vector3::InitZero};
    Vector3 exclusionZoneDirection{Vector3::InitZero};
    float orientationAssistanceAmount = 0.0f;
    float positionAssistanceAmount = 0.0f;
    float velocityAssistanceAmount = 0.0f;
    bool useCounterForceOnFeet = false;

    Params()
    {
      // Stand pose weights (arms 0.3, head 1, legs 1, spine 1 - network indexing:
      // arms 0-1, head 2, legs 3-4, spine 5).
      balancePose.m_poseWeight = 1.0f;
      balancePose.m_poseWeights[0] = 0.3f;
      balancePose.m_poseWeights[1] = 0.3f;
      balancePose.m_poseWeights[2] = 1.0f;
      balancePose.m_poseWeights[3] = 1.0f;
      balancePose.m_poseWeights[4] = 1.0f;
      balancePose.m_poseWeights[5] = 1.0f;
      for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLimbs; ++i)
        balancePose.m_poseEndRelativeToRoots[i].identity();

      // Ready pose weights (arms 1, head 0, legs 0, spine 0).
      readyPose.m_poseWeight = 1.0f;
      readyPose.m_poseWeights[0] = 1.0f;
      readyPose.m_poseWeights[1] = 1.0f;
      for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLimbs; ++i)
        readyPose.m_poseEndRelativeToRoots[i].identity();
    }
  };

  // Emitted messages.
  enum Message
  {
    HasFallen = 0x1,
    HasRecoveredBalance = 0x2,
  };

  BalanceBehaviourInterface(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "BalanceBehaviourInterface"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    float standingStillTime = 0.0f;
    float fallenTime = 0.0f;
    float runningTime = 0.0f;
    float onGroundTime = 0.0f;

    PoseData cachedBalancePose[NetworkConstants::networkMaxNumLimbs];
    Matrix34 cachedReadyPoseArmEndRelativeToRoot[NetworkConstants::networkMaxNumArms];
    float cachedReadyPoseArmEndRelativeToRootWeights[NetworkConstants::networkMaxNumArms] = {};

    // Pose input enables (the reference stores these in the behaviour's pose requirements).
    bool enablePoseInput_BalancePose = true;
    bool enablePoseInput_ReadyPose = true;

    // Emitted messages bitmask (cleared by the application after reading).
    uint32_t messages = 0;
  };

  struct UpdateInputs
  {
    // TODO(port): strength reductions come from the characteristics behaviour interface (not ported).
    float legStrengthReduction[NetworkConstants::networkMaxNumLegs] = {};
    float armStrengthReduction[NetworkConstants::networkMaxNumArms] = {};
  };

  struct FeedbackInputs
  {
    float balanceAmount = 0.0f;
    LimbTransform supportTM;
    float supportTMImportance = 0.0f;
    Vector3 supportVelocity{Vector3::InitZero};
    float steppingTime = 0.0f;
    int32_t stepCount = 0;
    float timeSinceLastStep = 0.0f;
    float timeSinceLastStepImportance = 0.0f;
    BodyState coMBodyState;
    float maxLegCollidingTime = 0.0f;
    float legStepFractions[NetworkConstants::networkMaxNumLegs] = {};
  };

  struct Outputs
  {
    BalanceParameters balanceParameters;
    float balanceParametersImportance = 0.0f;
    BalancePoseClamping balancePoseClamping;
    float balancePoseClampingImportance = 0.0f;
    StepParameters stepParameters;
    float stepParametersImportance = 0.0f;
    StepRecoveryParameters stepRecoveryParameters;
    float stepRecoveryParametersImportance = 0.0f;
    SteppingBalanceParameters steppingBalanceParameters;
    float steppingBalanceParametersImportance = 0.0f;
    BalanceAssistanceParameters balanceAssistanceParameters;
    float balanceAssistanceParametersImportance = 0.0f;

    bool supportWithLegs = false;
    bool supportWithArms = false;
    bool stepWithLegs = false;
    bool stepWithArms = false;
    float balanceUsingAnimationHorizontalPelvisOffsetAmount = 0.0f;
    Vector3 targetPelvisDirection{Vector3::InitZero};
    float targetPelvisDirectionImportance = 0.0f;

    PoseData armBalancePose[NetworkConstants::networkMaxNumArms];
    float armBalancePoseImportance[NetworkConstants::networkMaxNumArms] = {};
    Matrix34 armBalancePoseEndRelativeToRoot[NetworkConstants::networkMaxNumArms];
    float armBalancePoseEndRelativeToRootImportance[NetworkConstants::networkMaxNumArms] = {};
    Matrix34 headBalancePoseEndRelativeToRoot[NetworkConstants::networkMaxNumHeads];
    float headBalancePoseEndRelativeToRootImportance[NetworkConstants::networkMaxNumHeads] = {};
    Matrix34 legBalancePoseEndRelativeToRoot[NetworkConstants::networkMaxNumLegs];
    float legBalancePoseEndRelativeToRootImportance[NetworkConstants::networkMaxNumLegs] = {};
    Matrix34 spineBalancePoseEndRelativeToRoot[NetworkConstants::networkMaxNumSpines];
    float spineBalancePoseEndRelativeToRootImportance[NetworkConstants::networkMaxNumSpines] = {};
    Matrix34 armReadyPoseEndRelativeToRoot[NetworkConstants::networkMaxNumArms];
    float armReadyPoseEndRelativeToRootImportance[NetworkConstants::networkMaxNumArms] = {};
  };

  struct FeedbackOutputs
  {
    float balanceAmount = 0.0f;
    float steppingTime = 0.0f;
    int32_t stepCount = 0;
    BodyState coMBodyState;
    float fallenTime = 0.0f;
    float onGroundTime = 0.0f;
    float standingStillTime = 0.0f;
    Vector3 forwardsDirection{Vector3::InitZero};
    Vector3 rightDirection{Vector3::InitZero};
    Vector3 supportVelocity{Vector3::InitZero};
    float legStepFractions[NetworkConstants::networkMaxNumLegs] = {};
  };

  Params params;
  Data data;
  UpdateInputs in;
  FeedbackInputs feedIn;
  Outputs out;
  FeedbackOutputs feedOut;

  MyNetwork* m_owner;
};

} // namespace eph
