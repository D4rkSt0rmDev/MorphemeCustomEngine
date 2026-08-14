#pragma once

// IdleAwakeBehaviourInterface module: the behaviour-level class that makes the
// character seem less unconscious/robotic by adding some variation to existing
// capabilities (ported from the IdleAwakeBehaviourInterface module
// implementation). This includes: perturbing the balance slightly so the
// character shifts his weight, choosing random low-importance look targets,
// and, if he has fallen over, getting into a suitable on-ground pose.
//
// Unlike the reference, which reads the parameters from a runtime behaviour
// node, this module owns a plain Params struct (defaults from the IdleAwake
// behaviour definition) that the application can modify before or between
// updates.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BalanceBehaviourInterface.h" // for BodyPoseData
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/math/RNG.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
// Settings for the random look module (ported from the RandomLookParameters type).
struct RandomLookParameters
{
  float lookTimescale = 0.0f;      ///< Scale time used to modify the look targets
  float lookAmount = 0.0f;         ///< Importance of the random look
  float lookRangeUpDown = 0.0f;    ///< Range of angles to look up/down (radians)
  float lookRangeSideways = 0.0f;  ///< Range of positions to look at sideways (radians)
  float lookWithWholeBody = 0.0f;  ///< How much of the body to move when looking, 0 to 1
  float lookFocusDistance = 0.0f;  ///< Distance at which to focus
  float lookVerticalOffset = 0.0f; ///< Positive looks vertically higher, negative looks down
  float lookTransitionTime = 0.0f; ///< How slowly/smoothly to switch between look targets
};

//----------------------------------------------------------------------------------------------------------------------
class IdleAwakeBehaviourInterface : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour parameters (defaults from the IdleAwake behaviour definition).
  struct Params
  {
    // The reference behaviour node only exists while the game instantiates it; here the
    // interface is always present, so it starts disabled (inert) and the application opts in
    // (CE_IDLE_AWAKE=1 / the ImGui checkbox) - this keeps the verified balance baseline
    // unchanged.
    bool enabled = false;

    // Balance: settings that define how the balance pose varies over time (distances
    // in metres, times in seconds, standard character).
    float fwdRange = 0.0f;          ///< Amount the Centre of Mass may drift forwards
    float backRange = 0.0f;         ///< Amount the Centre of Mass may drift backwards
    float leftRange = 0.0f;         ///< Amount the Centre of Mass may drift left
    float rightRange = 0.0f;        ///< Amount the Centre of Mass may drift right
    float stanceChangeTime = 0.0f;  ///< How often to choose a new stance
    float poseAdjustTime = 0.0f;    ///< Time period over which to adjust to the new stance

    // Look: settings that define how the character changes its gaze over time.
    float lookTimescale = 1.0f;              ///< Scales how long to look at each target
    float lookRangeUpDown = 30.0f;           ///< Range of angles to look up/down (degrees)
    float lookRangeSideways = 90.0f;         ///< Range of positions to look at sideways (degrees)
    float lookStrengthWhenSupported = 0.5f;  ///< Look importance when balancing
    float lookStrengthWhenUnsupported = 1.0f;///< Look importance when fallen
    float lookTransitionTime = 0.5f;         ///< How slowly/smoothly to switch between look targets (seconds)
    float lookFocusDistance = 5.0f;          ///< Distance at which to focus (metres)
    float lookVerticalOffset = -0.8f;        ///< Positive looks higher, negative looks down (metres)

    // Control params.
    float wholeBodyLook = 0.25f; ///< How much of the body to move when looking, 0 to 1.

    // Animation input: the pose to adopt when unsupported and lying on the ground.
    // NOTE: the per-limb transforms default to identity and the pose weight to 0
    // (disabled); the application should populate them from the character's animation.
    BodyPoseData fallenPose;

    Params()
    {
      fallenPose.m_poseWeight = 0.0f;
      for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLimbs; ++i)
        fallenPose.m_poseEndRelativeToRoots[i].identity();
    }
  };

  IdleAwakeBehaviourInterface(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "IdleAwakeBehaviourInterface"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
    // For random drift of the balance.
    float balanceOffsetFwd = 0.0f;
    float balanceOffsetRight = 0.0f;
    float balanceOffsetFwdRate = 0.0f;
    float balanceOffsetRightRate = 0.0f;
    float balanceOffsetFwdTarget = 0.0f;
    float balanceOffsetRightTarget = 0.0f;
    float timeSinceLastOffsetTarget = 0.0f;

    ModuleRNG rng;

    // Pose input enable (the reference stores this in the behaviour's pose requirements).
    bool enablePoseInput_FallenPose = false;
  };

  struct FeedbackInputs
  {
    float supportAmount = 0.0f;
    bool spineInContact = false;
    bool legsInContact = false;
    bool headsInContact = false;
    bool armsInContact = false;
    float armOrLegSupportAmount = 0.0f;
    bool isStepping = false;
  };

  struct Outputs
  {
    // Don't go completely limp when supported and in some kind of contact (0 or 1).
    float useSpineDefaultPose = 0.0f;

    // Poses for each of the limb ends relative to their root (fallen pose).
    PoseData armPose[NetworkConstants::networkMaxNumArms];
    float armPoseImportance[NetworkConstants::networkMaxNumArms] = {};
    PoseData headPose[NetworkConstants::networkMaxNumHeads];
    float headPoseImportance[NetworkConstants::networkMaxNumHeads] = {};
    PoseData legPose[NetworkConstants::networkMaxNumLegs];
    float legPoseImportance[NetworkConstants::networkMaxNumLegs] = {};
    PoseData spinePose[NetworkConstants::networkMaxNumSpines];
    float spinePoseImportance[NetworkConstants::networkMaxNumSpines] = {};

    RandomLookParameters randomLookParameters;
    float randomLookParametersImportance = 0.0f;

    // Desired offset for the balance so it doesn't always balance perfectly over the CoM.
    float balanceOffsetFwd = 0.0f;
    float balanceOffsetFwdImportance = 0.0f;
    float balanceOffsetRight = 0.0f;
    float balanceOffsetRightImportance = 0.0f;
  };

  Params params;
  Data data;
  FeedbackInputs feedIn;
  Outputs out;

  MyNetwork* m_owner;
};

} // namespace eph
