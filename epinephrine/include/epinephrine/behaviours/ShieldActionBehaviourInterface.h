#pragma once

// ShieldActionBehaviourInterface module: the behaviour-level class of the
// ShieldAction behaviour (makes the character form a shield pose against a
// specified hazard position). Unlike Shield (which reacts to hazards found by
// ImpactPredictor), ShieldAction is forced by the game: it feeds a
// game-specified hazard direction straight into ShieldManagement and outputs
// the shield pose while active (ported, in simplified form, from the
// ShieldActionBehaviourInterface module implementation). Owns a plain Params
// struct (defaults from the ShieldAction behaviour definition) in place of
// the reference's runtime behaviour node.
//
// Deviation note: the reference reads the ShieldPose animation input through
// the morpheme runtime; this engine has no animation layer, so the pose is a
// plain BodyPoseData the application populates (same pattern as
// ShieldBehaviourInterface's shieldPose). The output control param
// (hazardAngle) is exposed on feedOut for the application to read instead of
// being written back to a behaviour node.

#include <malloc.h>

#include "epinephrine/core/Module.h"
#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/ShieldBehaviourInterface.h" // for BodyPoseData, BalancePoseParameters

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class ShieldActionBehaviourInterface : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour parameters (defaults from the ShieldAction behaviour definition).
  struct Params
  {
    // Balance
    float defaultPitchAngle = 15.0f; ///< pitch of the spine when the character stands up, in degrees
    float crouchAmount = 0.2f;       ///< level of crouching, larger values crouch more when shielding

    // Cache pose
    bool useSingleFrameForShieldPose = false; ///< cache the shield pose on the first update

    // Shield
    float smoothReturnTimePeriod = 1.0f; ///< minimum time period the character will continue to
                                         ///< shield after shielding against a hazard, in seconds
                                         ///< (standard character)

    // Animation input (the basic shield pose itself). NOTE: no animation layer - the application
    // populates this, see ShieldBehaviourInterface's shieldPose for the pattern. If the character
    // is supported, only the head and arm poses are used (the spine turns away from the hazard
    // instead); if not supported, the poses are applied to the whole body.
    BodyPoseData shieldPose;

    // Control params
    // Deviation: in the reference the behaviour only exists (and only emits) while its behaviour
    // node is active. With no behaviour lifecycle here, importance defaults to 0 = inactive; the
    // application opts in by setting importance (and hazardPos) - otherwise the interface would
    // permanently force a shield towards the origin.
    float importance = 0.0f;                  ///< 1 forces the character to shield (0 - 1)
    Vector3 hazardPos{Vector3::InitZero};     ///< position of the hazard to shield against, world space
    float turnAwayScale = 1.0f;               ///< amount of rotation to turn away from the hazard (0 - 1)
  };

  ShieldActionBehaviourInterface(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "ShieldActionBehaviourInterface"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
    // Pose caching is only used when Params::useSingleFrameForShieldPose is set.
    PoseData cachedPose[NetworkConstants::networkMaxNumLimbs];
    float cachedPoseImportance[NetworkConstants::networkMaxNumLimbs] = {};

    // Pose input enable (the reference stores this in the behaviour's pose requirements).
    bool enablePoseInput_ShieldPose = true;
  };

  struct FeedbackInputs
  {
    float hazardAngle = 0.0f;           ///< relative to the support forwards direction
    float hazardAngleImportance = 0.0f;
    float doShieldWithUpperBody = 0.0f;
    float doShieldWithLowerBody = 0.0f; ///< only sent when the character is not supported
    LimbTransform currPelvisPartTM;     ///< current pelvis part transform, world space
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

    Vector3 shieldActionDirectionToHazard{Vector3::InitZero}; ///< in world space
    float shieldActionDirectionToHazardImportance = 0.0f;     ///< clamped to 0.999f * importance
    float turnAwayScale = 1.0f;
    float turnAwayScaleImportance = 0.0f;
    float smoothReturnTP = 1.0f; ///< already time-scaled
    float smoothReturnTPImportance = 0.0f;
    bool isRunning = false;
    BalancePoseParameters poseParameters;
    float poseParametersImportance = 0.0f;
  };

  struct FeedbackOutputs
  {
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
