#pragma once

// FreeFallManagement module: while airborne with no ground detected nearby,
// orients the spine towards a safe landing attitude and looks in the
// direction of travel (ported, in simplified form, from the
// FreeFallManagement module implementation).
//
// Deviation note: the reference aligns up to two configurable character axes
// against up to two configurable target axes (velocity/world-up/landing-up),
// plus an optional "cheat" wrench impulse applied directly to the physics rig
// (driven by AssistanceAmount/DampingAmount, 0 by default in the authored
// behaviour - i.e. off unless a game explicitly turns them on). This port
// only implements the default configuration: align the spine's up axis to
// the computed "landing up" axis, driven purely through the existing spine
// rotation-request path (no wrench impulse - that would need new rig
// infrastructure). The arm/leg windmill spin requests (ArmsAmount/LegsAmount)
// ARE emitted here and consumed by the ArmSpin/LegSpin modules.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/Environment.h"

namespace eph
{

class HazardManagement;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class FreeFallManagement : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour-level parameters (defaults from the FreeFall behaviour definition).
  struct Params
  {
    float startOrientationTime = 0.2f;
    float stopOrientationTime = 0.4f;
    bool startOrientationAtTimeBeforeImpact = false;
    bool stopOrientationAtTimeBeforeImpact = true;
    float rotationTime = 0.5f;
    float weight = 1.0f;
    float angleLandingAmount = 0.5f; ///< 0 lands vertical, 1 lands angled with lateral velocity
    float armsAmount = 0.0f;         ///< How much the arms windmill to help reorient (spin request)
    float legsAmount = 0.0f;         ///< How much the legs pedal to help reorient (spin request)
    bool disableWhenInContact = true;
  };

  FreeFallManagement(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "FreeFallManagement"; }

  void create(HazardManagement* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
    int32_t noHazardDetected = 0;
    bool isInFreefall = false;
    float isInFreefallTimer = 0.0f;
    float orientationError = 0.0f;
  };

  struct FeedbackInputs
  {
    float supportAmount = 0.0f;
    bool isInContact = false;
    Hazard chestHazard;
    float chestHazardImportance = 0.0f;
  };

  struct Outputs
  {
    RotationRequest spineRotationRequest;
    float spineRotationRequestImportance = 0.0f;
    RotationRequest armsSpinRotationRequest; ///< Windmill request for the ArmSpin modules
    float armsSpinRotationRequestImportance = 0.0f;
    RotationRequest legsSpinRotationRequest; ///< Pedal request for the LegSpin modules
    float legsSpinRotationRequestImportance = 0.0f;
    TargetRequest focalCentre;
    float focalCentreImportance = 0.0f;
    bool isInFreefall = false;
    float isInFreefallImportance = 0.0f;
    float orientationError = 0.0f;
  };

  Params params;
  Data data;
  FeedbackInputs feedIn;
  Outputs out;

  HazardManagement* m_owner;
};

} // namespace eph
