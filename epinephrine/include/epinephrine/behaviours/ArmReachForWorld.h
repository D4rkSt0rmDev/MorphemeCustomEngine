#pragma once

// ArmReachForWorld module: reaches for a target (point + normal) in the world
// with the hand (ported from the ArmReachForWorld module implementation).
// In update it filters the incoming limb control target (reach-sphere
// projection for out-of-reach targets, self-avoidance around the torso,
// effector speed limiting, max-reach clamp, swivel heuristic, normal weight
// falloff) and emits the modified LimbControl. In feedback it emits the
// whole-body motion requests (chest/pelvis direction and translation, or a
// root rotation when unsupported) plus the remaining distance to the target.
//
// This header also carries the shared ReachWorldParameters type (the reference
// shares it via the Types/ReachWorldParameters extern type); it is produced by
// ReachForWorldBehaviourInterface and consumed here.
//
// Deviation notes:
//  - The reference's feedOut.pelvisRotationRequest pin is never set by the
//    module implementation nor consumed by any junction, so it is not ported.
//  - ReachWorldParameters::controlColour and avoidLegsArea are unused by these
//    modules and are not ported; slideAlongNormal is carried for parity with
//    the reference interface but is only consumed by ArmReachForBodyPart,
//    which is not ported.
//  - The self-avoidance Strategies enum is reduced to disable/automatic, the
//    only values the ReachForWorld behaviour interface produces (the
//    shoulderSide/targetSide/shortest strategies live in the unported
//    reach-for-body code path).
//  - The reference's automatic swivel heuristic computes a zero shoulder-to-
//    spine offset (chest and shoulder positions are the same point) and can
//    divide by it; the degenerate case is guarded here (swivel 0).
//
// Wiring (from the reference ArmReachForWorldPackaging.cpp and consumers):
//  Arm/MyNetwork must provide:
//   - in.limbControl(+importance): winner-takes-all of ArmGrab.out.limbControl
//     (ArmGrab is not ported) and
//     reachForWorldBehaviourInterface.out.limbControls[childIndex].
//   - in.reachParams(+importance): winner-takes-all of ArmGrab.out.reachParams
//     (not ported) and reachForWorldBehaviourInterface.out.reachParams[childIndex].
//   - in.supportAmount: bodyFrame.feedOut.supportAmount (direct input).
//   - in.supportTM: bodyFrame.m_bodyBalance.out.supportTM (direct input).
//  Consumers:
//   - out.control -> Arm's control priority junction (edge 7 in the reference
//     ArmPackaging, between armSpin and reachForBodyPart).
//   - feedOut.pelvisTranslationRequest/pelvisDirectionRequest/chestDirectionRequest
//     -> BalanceManagement feedback inputs (avgReachForWorldPTR/PDR/CDR).
//   - feedOut.chestTranslationRequest/rootRotationRequest -> upperBody
//     (BodySection) feedIn.translationRequest/rotationRequest.
//   - feedOut.distanceToTarget -> reachForWorldBehaviourInterface
//     feedIn.distanceToTarget[childIndex].

#include <malloc.h>

#include "epinephrine/core/Module.h"
#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/core/SharedEnums.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class Arm;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
// ReachWorldParameters: shared behaviour-network type controlling how the arm
// reach modules approach a world target (ported from the ReachWorldParameters
// extern type; defaults from its setToDefaults()).
struct ReachWorldParameters
{
  enum Strategies
  {
    disable = 0,  ///< No self avoidance.
    automatic = 1 ///< Path the hand around the torso automatically.
  };

  int32_t swivelMode = REACH_SWIVEL_NONE; ///< REACH_SWIVEL_* code directing how swivel is applied.
  float swivelAmount = 0.0f;     ///< Only used when swivelMode is REACH_SWIVEL_SPECIFIED, range [-1,1].
  float chestRotationScale = 0.0f;   ///< How much rotation this arm may request from the chest.
  float pelvisRotationScale = 0.0f;  ///< How much rotation this arm may request from the pelvis.
  float maxChestTranslation = 0.0f;  ///< Max chest displacement (relative to spine length).
  float maxPelvisTranslation = 0.0f; ///< Max pelvis displacement (relative to leg length).
  float unreachableTargetImportanceScale = 1.0f; ///< Importance scale for out-of-range targets.
  float torsoRadiusMultiplier = 1.0f;  ///< (carried for parity; not used by ArmReachForWorld)
  float reachImminence = 0.0f;       ///< 1 / time period in which the reach should complete.
  float maxReachScale = 1.0f;        ///< Clamp on IK target distance, relative to the arm length.
  float ikSubstepSize = 1.0f;        ///< Advanced IK substep proportion, 1 = no substepping.
  int32_t selfAvoidanceStrategy = disable;
  float selfAvoidanceSlackAngle = PI / 60.0f; ///< Deadzone in which winding direction follows the effector.
  bool slideAlongNormal = false; ///< (carried for parity; only used by ArmReachForBodyPart, not ported)
};

//----------------------------------------------------------------------------------------------------------------------
class ArmReachForWorld : public Module
{
public:
  ArmReachForWorld(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // 16-byte aligned math members (LimbControl / requests) require aligned allocation.
  static void* operator new(size_t size) { return _aligned_malloc(size, 16); }
  static void operator delete(void* ptr) { _aligned_free(ptr); }

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "ArmReachForWorld"; }

  void create(Arm* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
    float effectorToTargetAngle = 0.0f; ///< winding angle around the torso, used by feedback
    float reachImportance = 0.0f; ///< apparent effort for the current target, cached in update for feedback
    float maxReach = 0.0f;        ///< arm length scaled by the max reach scale parameter (Length)
  };

  struct UpdateInputs
  {
    LimbControl limbControl;             ///< reach target (point + normal) and limb drive setup
    float limbControlImportance = 0.0f;
    ReachWorldParameters reachParams;
    float reachParamsImportance = 0.0f;
    LimbTransform supportTM;    ///< in support this is considered the "fixed root" of the system
    float supportTMImportance = 0.0f;
    float supportAmount = 0.0f;
    float supportAmountImportance = 0.0f;
  };

  struct Outputs
  {
    LimbControl control;
    float controlImportance = 0.0f;
  };

  struct FeedbackOutputs
  {
    DirectionRequest pelvisDirectionRequest;   ///< only sent when the character is supported
    float pelvisDirectionRequestImportance = 0.0f;
    DirectionRequest chestDirectionRequest;    ///< only sent when the character is supported
    float chestDirectionRequestImportance = 0.0f;
    TranslationRequest pelvisTranslationRequest;
    float pelvisTranslationRequestImportance = 0.0f;
    TranslationRequest chestTranslationRequest;
    float chestTranslationRequestImportance = 0.0f;
    RotationRequest rootRotationRequest;       ///< only sent when the character is not supported
    float rootRotationRequestImportance = 0.0f;
    float distanceToTarget = 0.0f;             ///< end effector to (reach-sphere projected) target (Distance)
    float distanceToTargetImportance = 0.0f;
  };

  Data data;
  UpdateInputs in;
  Outputs out;
  FeedbackOutputs feedOut;

  Arm* m_owner;
};

} // namespace eph
