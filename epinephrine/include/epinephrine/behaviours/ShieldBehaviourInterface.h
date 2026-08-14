#pragma once

// ShieldBehaviourInterface module: the behaviour-level class of the Shield
// behaviour (protect head and chest from extreme danger by taking a
// boxer-like shield pose). It converts the behaviour parameters into the
// network inputs (per-limb shield poses, shield thresholds, turn-away and
// smooth-return parameters) and reports the shield state back out (ported, in
// simplified form, from the ShieldBehaviourInterface module implementation).
// Owns a plain Params struct (defaults from the Shield behaviour definition)
// in place of the reference's runtime behaviour node.
//
// Deviation note: the reference reads the ShieldPose animation input through
// the morpheme runtime; this engine has no animation layer, so the pose is a
// plain BodyPoseData the application populates (same pattern as
// BalanceBehaviourInterface's balancePose/readyPose). The output control
// params (isShielding, hazardAngle) are exposed on feedOut for the
// application to read instead of being written back to a behaviour node.

#include <malloc.h>

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BalanceBehaviourInterface.h" // for BodyPoseData
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/ShieldManagement.h" // for ShieldParameters

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
// Parameters of a pose offset applied through the balancer (ported from the BalancePoseParameters
// type; consumed by the BalancePoser module once it exists - until then this is output by the
// shield behaviour interfaces with nothing reading it).
struct BalancePoseParameters
{
  Vector3 chestTranslation{Vector3::InitZero};
  float yaw = 0.0f;   ///< around the spine axis
  float pitch = 0.0f; ///< lean fwd/bwd
  float roll = 0.0f;  ///< lean left/right
  float pelvisMultiplier = 0.0f; ///< used only for the rotations
  float spineMultiplier = 0.0f;  ///< used only for the rotations
  float headMultiplier = 0.0f;   ///< used only for the rotations
  float crouchAmount = 0.0f;     ///< fraction of the balance pose to crouch
};

//----------------------------------------------------------------------------------------------------------------------
class ShieldBehaviourInterface : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour parameters (defaults from the Shield behaviour definition).
  struct Params
  {
    // Shield
    float impactResponseForShield = 7.0f;  ///< shield if the impact will change speed by more than
                                           ///< this, in m/s (standard character)
    float angularSpeedForShield = 1.5f;    ///< shield if rotating faster than this, in
                                           ///< revolutions/second (standard character)
    float tangentialSpeedForShield = 6.0f; ///< shield if sliding along a bigger object faster than
                                           ///< this, in m/s (standard character)
    float smoothReturnTimePeriod = 1.0f;   ///< time to completely stop shielding, in seconds
                                           ///< (standard character)

    // Balance
    float defaultPitchAngle = 15.0f; ///< pitch of the spine when the character stands up, in degrees
    float crouchAmount = 0.2f;       ///< level of crouching, larger values crouch more when shielding

    // Cache pose
    bool useSingleFrameForShieldPoses = false; ///< cache the shield pose on the first update

    // Animation input (the basic shield pose itself). NOTE: no animation layer - the application
    // populates this, see BalanceBehaviourInterface's balancePose/readyPose for the pattern.
    BodyPoseData shieldPose;

    // Control params
    float turnAwayScale = 1.0f; ///< amount the character can turn away from a hazard (0 - 1)
  };

  ShieldBehaviourInterface(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "ShieldBehaviourInterface"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
    // Only used when Params::useSingleFrameForShieldPoses is set.
    PoseData shieldPoseCache[NetworkConstants::networkMaxNumLimbs];
    float shieldPoseCacheImportance[NetworkConstants::networkMaxNumLimbs] = {};

    // Pose input enable (the reference stores this in the behaviour's pose requirements).
    bool enablePoseInput_ShieldPose = true;
  };

  struct FeedbackInputs
  {
    float yawAngle = 0.0f; ///< current yaw rotation required to turn away from the hazard
    float yawAngleImportance = 0.0f;
    float hazardAngle = 0.0f; ///< relative to the support forwards direction
    float doShieldWithUpperBody = 0.0f;
    float doShieldWithLowerBody = 0.0f; ///< only sent when the character is not supported
    // Note: currently unused - in the reference it feeds a local PoseData that is never output
    // (the shield poses go out with driveCompensationScale 1.0f). Kept for wiring fidelity.
    float driveCompensationScale = 1.0f;
    bool suppress = false; ///< set when a higher-priority behaviour needs the arms (grab, freefall, ShieldAction)
  };

  struct Outputs
  {
    PoseData armPose[NetworkConstants::networkMaxNumArms];
    float armPoseImportance[NetworkConstants::networkMaxNumArms] = {};
    PoseData headPose[NetworkConstants::networkMaxNumHeads];
    float headPoseImportance[NetworkConstants::networkMaxNumHeads] = {};
    PoseData spinePose[NetworkConstants::networkMaxNumSpines];
    float spinePoseImportance[NetworkConstants::networkMaxNumSpines] = {};
    PoseData legPose[NetworkConstants::networkMaxNumLegs];
    float legPoseImportance[NetworkConstants::networkMaxNumLegs] = {};

    ShieldParameters shieldParameters;
    float shieldParametersImportance = 0.0f;

    float smoothReturnTP = 1.0f; ///< minimum time period the character will shield (already time-scaled)
    float smoothReturnTPImportance = 0.0f;
    float turnAwayScale = 1.0f;
    float turnAwayScaleImportance = 0.0f;
    BalancePoseParameters poseParameters;
    float poseParametersImportance = 0.0f;
  };

  struct FeedbackOutputs
  {
    bool isShielding = false;
    float hazardAngleDegrees = 0.0f; ///< angle towards the hazard; 0 = straight ahead, +ve = right
  };

  Params params;
  Data data;
  FeedbackInputs feedIn;
  Outputs out;
  FeedbackOutputs feedOut;

  // The module contains 16-byte aligned math types, which plain new does not
  // guarantee in 32-bit builds.
  static void* operator new(size_t size) { return _aligned_malloc(size, 16); }
  static void operator delete(void* ptr) { _aligned_free(ptr); }

  MyNetwork* m_owner;
};

} // namespace eph
