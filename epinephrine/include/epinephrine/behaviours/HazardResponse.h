#pragma once

// HazardResponse module: decides how to react to the hazard ImpactPredictor
// found - packages it as a BraceHazard for the limbs to brace against, and
// computes a "prepare for instability" signal (ported, in simplified form,
// from the HazardResponse module implementation).
//
// Deviation note: the reference also decides between bracing and a "shield"
// response (protecting the head/torso in a foetal-like pose for extreme
// danger - fast spins, heavy impacts, multiple simultaneous hazards); in this
// port that decision lives in ShieldManagement (which runs after this module),
// and this module reads its last-frame decision to suppress brace/dodge/avoid
// while shielding, like the reference does. The Placement behaviour (arm
// placement target from the possible-future-hazard track) is not ported.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/Environment.h"
#include "epinephrine/behaviours/HeadDodge.h" // for DodgeHazard

namespace eph
{

class HazardManagement;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class HazardResponse : public Module
{
public:
  HazardResponse(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "HazardResponse"; }

  void create(HazardManagement* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
  };

  struct UpdateInputs
  {
    float braceWeight = 1.0f;     ///< 0 disables bracing entirely
    float headDodgeWeight = 1.0f; ///< 0 disables head dodging (default from Protect.behaviour)
    float headAvoidWeight = 1.0f; ///< 0 disables head avoiding (default from Protect.behaviour)
  };

  struct FeedbackInputs
  {
    Hazard hazard;
    float hazardImportance = 0.0f;
    /// Nearby accelerating object not (yet) on a collision course (ImpactPredictor feedOut).
    SpatialTarget possibleFutureHazard;
    float possibleFutureHazardImportance = 0.0f;
  };

  struct Outputs
  {
    BraceHazard braceHazard;
    float braceHazardImportance = 0.0f;
    DodgeHazard dodgeHazard;      ///< For the HeadDodge modules (environmental path)
    float dodgeHazardImportance = 0.0f;
    float instabilityPreparation = 0.0f;
    float instabilityPreparationImportance = 0.0f;
    SpatialTarget avoidTarget;    ///< For the HeadAvoid modules (environmental path)
    float avoidTargetImportance = 0.0f;
  };

  Data data;
  UpdateInputs in;
  FeedbackInputs feedIn;
  Outputs out;

  HazardManagement* m_owner;
};

} // namespace eph
