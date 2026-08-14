#pragma once

// ReachForWorldBehaviourInterface module: the behaviour-level class of the
// ReachForWorld behaviour (makes the character reach to game-specified world
// targets with the hands, using the whole body). It converts the behaviour
// parameters into the limb controls and reach params consumed by each arm's
// ArmReachForWorld child module, requests extra spine damping while reaching,
// and blends a look target from the per-arm reach targets (ported, in
// simplified form, from the ReachForWorldBehaviourInterface module
// implementation). Owns a plain Params struct (defaults from the ReachForWorld
// behaviour definition) in place of the reference's runtime behaviour node.
//
// OPT-IN GUARD: in the reference the behaviour node (and hence these outputs)
// only exists while the game activates it; this engine has no behaviour
// lifecycle, so the interface always runs. With the default Params
// (reachImportanceForArm = 0) update() emits nothing - all output importances
// stay 0 - so no phantom reaching occurs. The application opts in per arm by
// setting reachImportanceForArm (and positionForArm/normalForArm).
//
// Deviation notes:
//  - The reference reads the params from the morpheme behaviour node every
//    frame; here the application writes the plain Params struct instead.
//  - feedOut.distanceToTarget is an output control parameter on the reference
//    behaviour node; here it is exposed for the application to read.
//  - selfAvoidanceSlackAngle is not a behaviour attribute in the reference;
//    the reference interface never sets it, so the (frame-cleared) value it
//    transmits is 0. It is exposed as a param here, defaulting to 0 to match
//    that effective behaviour (the ReachWorldParameters type default is
//    PI / 60).
//
// Wiring (from the reference ReachForWorldBehaviourInterfacePackaging.cpp and
// consumers):
//  MyNetwork must provide:
//   - feedIn.distanceToTarget[i](+importance): arms[i] reachForWorld
//     feedOut.distanceToTarget (direct input).
//  Consumers:
//   - out.limbControls[i] -> arms[i] reachForWorld in.limbControl
//     (winner-takes-all against ArmGrab, not ported).
//   - out.reachParams[i] -> arms[i] reachForWorld in.reachParams
//     (winner-takes-all against ArmGrab, not ported).
//   - out.lookTarget -> heads[*] eyes target junction (HeadEyesPackaging).
//   - out.spineDampingIncrease -> spines[*] control dampingIncrease input
//     (SpineControlPackaging).

#include <malloc.h>

#include "epinephrine/core/Module.h"
#include "epinephrine/core/SharedEnums.h"
#include "epinephrine/behaviours/ArmReachForWorld.h" // for ReachWorldParameters
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class ReachForWorldBehaviourInterface : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour parameters (defaults from the ReachForWorld behaviour definition).
  struct Params
  {
    // Target Weight (attributes)
    float positionWeightForArm[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f}; ///< IK solver
      ///< weight of the target position; larger gets the hand closer to the position.
    float normalWeightForArm[NetworkConstants::networkMaxNumArms] = {0.0f, 0.0f};   ///< IK solver
      ///< weight of the target normal; larger gets the hand closer to the orientation.

    // Arm Movement (attributes)
    bool slideAlongNormalForArm[NetworkConstants::networkMaxNumArms] = {}; ///< slide the hand along
      ///< the target normal when approaching (only used by ArmReachForBodyPart, not ported).
    float ikSubstepSize = 1.0f; ///< IK target substep proportion, 1 means no substepping (0.01 - 1).
    int32_t swivelModeForArm[NetworkConstants::networkMaxNumArms] =
      {REACH_SWIVEL_AUTOMATIC, REACH_SWIVEL_AUTOMATIC}; ///< REACH_SWIVEL_* mode per arm.
    float swivelAmountForArm[NetworkConstants::networkMaxNumArms] = {-1.0f, -1.0f}; ///< swivel used
      ///< when the mode is REACH_SWIVEL_SPECIFIED; +ve drives elbows out/up, -ve in/down (-1 - 1).
    float maxReachScaleForArm[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f};  ///< maximum
      ///< reach as a scale of the full arm length (0 - 1).

    // Self Avoidance (attributes)
    bool selfAvoidanceEnableForArm[NetworkConstants::networkMaxNumArms] = {true, true}; ///< avoid
      ///< collisions between the arm and torso when reaching.
    float torsoAvoidanceRadiusMultiplierForArm[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f};
      ///< scales the self avoidance radius set on the spine limb.

    // Full Body Motion (attributes)
    float chestRotationScaleForArm[NetworkConstants::networkMaxNumArms] = {};  ///< multiplier on any
      ///< rotation this arm requests from the chest (0 - 1).
    float pelvisRotationScaleForArm[NetworkConstants::networkMaxNumArms] = {}; ///< multiplier on any
      ///< rotation this arm requests from the pelvis (0 - 1).
    float maxChestTranslationForArm[NetworkConstants::networkMaxNumArms] = {}; ///< max chest
      ///< displacement (relative to spine length) this arm will request (0 - 1).
    float maxPelvisTranslationForArm[NetworkConstants::networkMaxNumArms] = {}; ///< max pelvis
      ///< displacement (relative to leg length) this arm will request (0 - 1).

    // Look at Target (attribute)
    float lookWeightToPositionForArm[NetworkConstants::networkMaxNumArms] = {}; ///< weight to look
      ///< at each arm's reach target (0 - 1).

    // Control params
    Vector3 positionForArm[NetworkConstants::networkMaxNumArms]; ///< point to reach for, world space.
    Vector3 normalForArm[NetworkConstants::networkMaxNumArms];   ///< normal of the reach point, world
      ///< space; the back of the hand is aligned with this direction.
    float reachImportanceForArm[NetworkConstants::networkMaxNumArms] = {}; ///< reaching weight per
      ///< arm; 0 (the default) will not reach with that arm - this is the opt-in guard.
    float reachImminenceForArm[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f}; ///< reciprocal
      ///< of the time period to achieve the reach, in 1/s (standard character).
    float stiffnessScaleForArm[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f};  ///< 1 is normal.
    float dampingScaleForArm[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f};    ///< larger gives
      ///< slower movement without oscillation.
    float driveCompensationScaleForArm[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f}; ///< larger
      ///< gives more controlled motion, smaller more springy.
    float lookImminenceForArm[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f};   ///< reciprocal
      ///< of the time period to achieve the look at, in 1/s (standard character).
    float unreachableTargetImportanceScale = 1.0f; ///< how hard to try for out-of-range targets (0 - 1).

    // Not a behaviour attribute in the reference - see the deviation note in the class comment.
    float selfAvoidanceSlackAngle = 0.0f; ///< deadzone in which the self-avoidance winding direction
      ///< follows the current effector position, in radians.
  };

  ReachForWorldBehaviourInterface(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // 16-byte aligned math members (LimbControl / TargetRequest) require aligned allocation.
  static void* operator new(size_t size) { return _aligned_malloc(size, 16); }
  static void operator delete(void* ptr) { _aligned_free(ptr); }

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "ReachForWorldBehaviourInterface"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
  };

  struct Outputs
  {
    LimbControl limbControls[NetworkConstants::networkMaxNumArms]; ///< per-arm reach control
    float limbControlsImportance[NetworkConstants::networkMaxNumArms] = {};
    ReachWorldParameters reachParams[NetworkConstants::networkMaxNumArms]; ///< per-arm reach params
    float reachParamsImportance[NetworkConstants::networkMaxNumArms] = {};
    TargetRequest lookTarget;        ///< blended from the reach targets of arms with a look weight
    float lookTargetImportance = 0.0f;
    float spineDampingIncrease = 0.0f;        ///< extra spine damping while any reach is active
    float spineDampingIncreaseImportance = 0.0f;
  };

  struct FeedbackInputs
  {
    float distanceToTarget[NetworkConstants::networkMaxNumArms] = {}; ///< from each arm's
      ///< ArmReachForWorld feedback (Distance)
    float distanceToTargetImportance[NetworkConstants::networkMaxNumArms] = {};
  };

  struct FeedbackOutputs
  {
    float distanceToTarget[NetworkConstants::networkMaxNumArms] = {}; ///< pass-through of feedIn,
      ///< for the application to read (a behaviour node OCP in the reference)
    float distanceToTargetImportance[NetworkConstants::networkMaxNumArms] = {};
  };

  Params params;
  Data data;
  Outputs out;
  FeedbackInputs feedIn;
  FeedbackOutputs feedOut;

  MyNetwork* m_owner;
};

} // namespace eph
