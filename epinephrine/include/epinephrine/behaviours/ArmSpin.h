#pragma once

// ArmSpin module: performs a long term spin (windmill) motion with the arm in
// order to control the orientation of the body, e.g. to right the character
// while balancing or falling (ported from the ArmSpin module implementation).
//
// This header also carries the shared SpinParameters type and the spin helper
// functions used by both ArmSpin and LegSpin (the reference shares them via
// Helpers/Spin.h); the helpers are defined in ArmSpin.cpp.

#include <malloc.h>

#include "epinephrine/core/Module.h"
#include "epinephrine/core/DimensionalScaling.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class Arm;
class MyNetwork;
class DebugInterface;
class ArmAndLegLimbSharedState;

//----------------------------------------------------------------------------------------------------------------------
// SpinParameters: shared behaviour-network type controlling how the arm/leg spin
// modules perform the spin motion (ported from the SpinParameters extern type).
struct SpinParameters
{
  float maxRadius = 0.0f;                        ///< (Length)
  float maxAngSpeed = 0.0f;                      ///< (AngularSpeed)
  float spinWeightLateral = 0.0f;  ///< To control which direction he can spin in (Weight)
  float spinWeightUp = 0.0f;                     ///< (Weight)
  float spinWeightForward = 0.0f;                ///< (Weight)
  float spinCentreLateral = 0.0f;  ///< These are just used for arms spin (Distance)
  float spinCentreUp = 0.0f;                     ///< (Distance)
  float spinCentreForward = 0.0f;                ///< (Distance)
  float spinOutwardsDistanceWhenBehind = 0.0f;   ///< (Distance)
  float spinArmControlCompensationScale = 0.0f;  ///< (Weight)
  float strengthReductionTowardsEnd = 0.0f;      ///< (Weight)
  bool synchronised = false;       ///< Synchronization between limbs.
};

//----------------------------------------------------------------------------------------------------------------------
// Shared spin helpers (ported from Helpers/Spin.h), used by ArmSpin and LegSpin.

// Calculate torque required to get to requested rotation within requested time.
// spinAmount is the raw input value (0 means unset, so the default smoothing is used).
Vector3 getRequiredNormalisedTorque(
  Vector3& torque,
  const MyNetwork* network,
  const RotationRequest& rotationRequest,
  float spinWeightLateral,
  float spinWeightUp,
  float spinWeightForward,
  float spinAmount,
  const ArmAndLegLimbSharedState& limbState,
  const DimensionalScaling& scaling,
  float timeStep,
  float maxNormalTorque,
  DebugInterface* pDebugDrawInst);

// Convert torque to a radius, stiffness and an angular speed.
void scaleParametersProportionallyFromTorque(
  float& angSpeed,
  float& radius,
  float& stiffness,
  float normalisedTorque,
  float normalStiffness,
  const DimensionalScaling& scaling);

//----------------------------------------------------------------------------------------------------------------------
class ArmSpin : public Module
{
public:
  ArmSpin(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // 16-byte aligned math members (RotationRequest / Vector3) require aligned allocation.
  static void* operator new(size_t size) { return _aligned_malloc(size, 16); }
  static void operator delete(void* ptr) { _aligned_free(ptr); }

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "ArmSpin"; }

  void create(Arm* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    Vector3 targetTorque{Vector3::InitZero};    ///< Smoothed torque the arm is applying (Torque)
    Vector3 targetDirection{Vector3::InitZero}; ///< Unit direction of the hand on the spin circle
  };

  struct UpdateInputs
  {
    RotationRequest rotationRequest;   ///< Rotation this limb will try to achieve by spinning (world space)
    float rotationRequestImportance = 0.0f;

    Vector3 combinedTargetDirection{Vector3::InitZero}; ///< Shared spin direction coordinating the limbs
    float combinedTargetDirectionImportance = 0.0f;

    SpinParameters spinParams;
    float spinParamsImportance = 0.0f;

    float spinAmount = 0.0f;           ///< Multiplier scaling both importance and the spin strength
    float spinAmountImportance = 0.0f;

    bool armsSpinInPhase = true;       ///< If false the right arm spins in antiphase to the left
    float armsSpinInPhaseImportance = 0.0f;

    bool ignoreContacts = false;       ///< Spin action is suppressed when rig is in contact unless this flag is set
    float ignoreContactsImportance = 0.0f;
  };

  struct Outputs
  {
    LimbControl control;
    float controlImportance = 0.0f;
  };

  struct FeedbackOutputs
  {
    Vector3 targetDirection{Vector3::InitZero}; ///< Used for coordinating control between limbs
    float targetDirectionImportance = 0.0f;
  };

  Data data;
  UpdateInputs in;
  Outputs out;
  FeedbackOutputs feedOut;

  Arm* m_owner;
};

} // namespace eph
