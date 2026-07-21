#pragma once

// BodyBalance module: overall module dealing with applying overall body
// balance (ported from the BodyBalance module implementation). Note that this
// deals with balancing on legs and arms; where legs and arms are treated
// identically the legs are stored first, and the leg/arm is called a limb.

#include "epinephrine/core/Module.h"
#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/behaviours/BalanceParameters.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/EnvironmentSupportPoly.h"

namespace eph
{

class BodyFrame;
class DebugInterface;

// Some globals that may get accessed during testing/tuning (defined in BodyBalance.cpp).
extern float g_armsRotateScale;
extern float g_bodyBalanceSupportDirSmoothTime;
extern float g_bodyBalancePelvisStabilisationDuringStepping;

//----------------------------------------------------------------------------------------------------------------------
class BodyBalance : public Module
{
public:
  enum Constants { rigMaxNumSupports = NetworkConstants::networkMaxNumLegs + NetworkConstants::networkMaxNumArms };

  BodyBalance(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "BodyBalance"; }

  void create(BodyFrame* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    /// True only right at the start of the update (and then cleared).
    bool isFirstUpdate = false;

    /// When we start swinging our arms to balance we use this timer to prevent them stopping too soon.
    float continueArmsTimer = 0.0f;
    /// The time-smoothed centre of support position
    LimbTransform supportTM;
    /// horizontal version of supportTM
    LimbTransform horizontalSupportTM;
    /// This is the position on the ground around which balancing is done.
    Vector3 groundContactPoint;
    /// Rate of change of the support forward direction (units of /s)
    Vector3 supportForwardRate;
    /// The current (smoothed) ground velocity (averaged over all supporting limbs)
    Vector3 groundVel;
    Vector3 groundVelRate;
    Vector3 lastGroundVel;
    /// (Smoothed) Acceleration of the feet/standing surface
    Vector3 groundAccel;
    Vector3 groundAccelRate;
    Vector3 COMVel;
    Vector3 horCOMVelRelGround;
    /// Direction of the effective gravity (adjusted if the floor is accelerating)
    Vector3 effectiveGravityDir;
    /// Average of all the supporting limb's contact normals
    Vector3 averageSupportingLimbContactNormal;

    // The COM error from the desired position, normalised to the support dimensions (but then squared
    // and scaled)
    float sidewaysPosErrorFrac = 0.0f;
    float forwardsPosErrorFrac = 0.0f;

    float limbWeights[rigMaxNumSupports] = {}; ///< weights per supporting limb calculated in feedback for use in update
    float supportPointWeightingPerLimb[rigMaxNumSupports] = {};

    float balanceAmount = 0.0f; ///< From 0 to 1
    bool isStepping = false;

    bool needToInitialiseSupportTM = false;
    uint32_t numStepsTaken = 0;
    float timeSinceLastStep = 0.0f;

    /// Use this to "dot product" against arrays of all arms/legs
    float enableSupportOnLimbs[rigMaxNumSupports] = {};
    float enableStepOnLimbs[rigMaxNumSupports] = {};

    bool needToStep = false;

    // Used to adjust/correct the incoming desired pose
    Vector3 targetPelvisRelSupportPosition;
    Vector3 targetPelvisRelSupportOrientation;
    Vector3 targetPelvisRelSupportPositionRate;
    Vector3 lastTargetPelvisRelSupportPosition; ///< used in stabilise_method 3
    Vector3 targetPelvisRelSupportOrientationRate;
    bool initialisedTargetPelvisRelSupport = false;
    Matrix34 targetPelvisRelSupport;

    // Used when clamping the desired pose to smooth the IK error and use that to limit the deviations
    float smoothedLegIKOrientationError = 0.0f;
    float smoothedLegIKOrientationErrorRate = 0.0f;

    float smoothedLegStrength[NetworkConstants::networkMaxNumLegs] = {};
    float smoothedArmStrength[NetworkConstants::networkMaxNumArms] = {};
    float smoothedLegStrengthRate[NetworkConstants::networkMaxNumLegs] = {};
    float smoothedArmStrengthRate[NetworkConstants::networkMaxNumArms] = {};
  };

  struct UpdateInputs
  {
    BalanceParameters balanceParameters;
    float balanceParametersImportance = 0.0f;
    BalancePoseClamping balancePoseClamping;
    float balancePoseClampingImportance = 0.0f;
    StepRecoveryParameters stepRecoveryParameters;
    float stepRecoveryParametersImportance = 0.0f;
    /// The desired rotation and offset of the pelvis relative to the centre and direction of support.
    Matrix34 pelvisRelSupport;
    float pelvisRelSupportImportance = 0.0f;
    /// Spine balance pose
    Matrix34 spinePoseEndRelativeToRoot[NetworkConstants::networkMaxNumSpines];
    float spinePoseEndRelativeToRootImportance[NetworkConstants::networkMaxNumSpines] = {};
    /// Leg balance pose
    Matrix34 legEndRelativeToRoot[NetworkConstants::networkMaxNumLegs];
    float legEndRelativeToRootImportance[NetworkConstants::networkMaxNumLegs] = {};

    /// If 1 then the incoming horizontal pelvis offset from support should be kept. If 0 then the CoM will be used
    float balanceUsingAnimationHorizontalPelvisOffsetAmount = 0.0f;

    Environment::SupportPoly supportPolygon;
    float supportPolygonImportance = 0.0f;

    bool enableSupportOnLegs = false;
    bool enableSupportOnArms = false;
    bool enableStepOnLegs = false;
    bool enableStepOnArms = false;
  };

  struct Outputs
  {
    /// This request can be acted on by any part of the body (hint - arm swing!) to try to rotate the pelvis.
    RotationRequest pelvisRotationRequest;
    float pelvisRotationRequestImportance = 0.0f;
    /// Desired spine root transform that support modules may try to reach for balance
    LimbTransform desiredPelvisTM;
    float desiredPelvisTMImportance = 0.0f;
    /// Desired spine end transform that support modules may try to reach for balance
    LimbTransform desiredChestTM;
    float desiredChestTMImportance = 0.0f;

    /// How much the root of the spine should be stabilised by support
    float stabilisePelvisAmount = 0.0f;
    /// How much the end of the spine should be stabilised by support
    float stabiliseChestAmount = 0.0f;

    /// The velocity of the ground, if there is at least one limb supporting
    Vector3 groundVelocity{Vector3::InitZero};

    /// Top-down allowing of stepping - needed to prevent both feet from stepping at once etc.
    bool allowLegStep[NetworkConstants::networkMaxNumLegs] = {};
    float allowLegStepImportance[NetworkConstants::networkMaxNumLegs] = {};
    bool allowArmStep[NetworkConstants::networkMaxNumArms] = {};
    float allowArmStepImportance[NetworkConstants::networkMaxNumArms] = {};

    /// Top-down evaluation of stepping
    bool evaluateStep = false;

    /// Indicate to stepping that it should try to step to recover the feet, and where to.
    Matrix34 recoveryLegStepTarget[NetworkConstants::networkMaxNumLegs];
    float recoveryLegStepTargetImportance[NetworkConstants::networkMaxNumLegs] = {};
    Matrix34 recoveryArmStepTarget[NetworkConstants::networkMaxNumArms];
    float recoveryArmStepTargetImportance[NetworkConstants::networkMaxNumArms] = {};

    /// Strength scales for the arms/legs that are supporting (should also be used by stepping)
    float legSupportStrengthScales[NetworkConstants::networkMaxNumLegs] = {};
    float legSupportStrengthScalesImportance[NetworkConstants::networkMaxNumLegs] = {};
    float armSupportStrengthScales[NetworkConstants::networkMaxNumArms] = {};
    float armSupportStrengthScalesImportance[NetworkConstants::networkMaxNumArms] = {};

    /// The centre of support position. Same as feedOut.supportTM
    LimbTransform supportTM;
    float supportTMImportance = 0.0f;

    /// This is the target pelvis position that is given by the target pose offset from the
    /// (horizontal) support TM, with the CoM offset from the pelvis applied - so is statically balanced
    LimbTransform targetPelvisTM;
    float targetPelvisTMImportance = 0.0f;

    /// Average contact normal of the supporting limbs that are touching the ground
    Vector3 averageSupportingLimbContactNormal{Vector3::InitZero};
    float averageSupportingLimbContactNormalImportance = 0.0f;

    /// Control how the balance swing/spin the arms
    bool armsSwingOutwardsOnly = false;
    bool armsSpinInPhase = false;

    /// Increase the spine damping when balancing to reduce oscillations
    float spineDampingIncrease = 0.0f;
  };

  struct FeedbackOutputs
  {
    /// The centre of support position
    LimbTransform supportTM;
    float supportTMImportance = 0.0f;

    /// If the body as a whole is supported (includes standing or stepping). Will be 0 when fallen.
    float balanceAmount = 0.0f;

    /// Velocity of the support poly - note that this is not the same as the ground velocity as we may
    /// have the feet off the floor (e.g. stepping).
    Vector3 supportVelocity{Vector3::InitZero};

    /// This indicates if the legs are currently trying to step (though will be wrong if the step
    /// output is overridden)
    bool isStepping = false;
  };

  struct FeedbackInputs
  {
    float limbSupportAmounts[rigMaxNumSupports] = {};
    bool isSupportedByConstraint = false;

    float limbEndOnGroundAmounts[rigMaxNumSupports] = {};

    // What the stepping module is doing
    bool isStepping[rigMaxNumSupports] = {};
    float stepLengths[rigMaxNumSupports] = {};
    Vector3 stepDir{Vector3::InitZero};
    float stepDirImportance = 0.0f;
    /// Indicates if any of the legs are stepping to recover pose
    bool isDoingRecoveryStep = false;

    bool isSteppingBeingSuppressed = false;

    /// Amount that we should lower the pelvis by to help the stepping
    float lowerPelvisDistance = 0.0f;

    /// Backup indications if we should support - needed for the first feedback pass
    bool enableSupportOnLegs = false;
    bool enableSupportOnArms = false;
  };

  Data data;
  UpdateInputs in;
  Outputs out;
  FeedbackOutputs feedOut;
  FeedbackInputs feedIn;

  BodyFrame* m_owner;
};

} // namespace eph
