#pragma once

// LegSpin module: performs a long term spin (pedal) motion with the leg in
// order to control the orientation of the body, e.g. to right the character
// while balancing or falling (ported from the LegSpin module implementation).
// The shared SpinParameters type and spin helpers are declared in ArmSpin.h
// (the reference shares them via Helpers/Spin.h).

#include <malloc.h>

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/ArmSpin.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class Leg;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class LegSpin : public Module
{
public:
  LegSpin(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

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
  const char* getClassName() const override { return "LegSpin"; }

  void create(Leg* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    Vector3 targetTorque{Vector3::InitZero};    ///< Smoothed torque the leg is applying (Torque)
    Vector3 targetDirection{Vector3::InitZero}; ///< Unit direction of the foot on the spin circle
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

  Leg* m_owner;
};

} // namespace eph
