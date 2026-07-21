#pragma once

// HazardResponse module: decides how to react to the hazard ImpactPredictor
// found - packages it as a BraceHazard for the limbs to brace against, and
// computes a "prepare for instability" signal (ported, in simplified form,
// from the HazardResponse module implementation).
//
// Deviation note: the reference also decides between bracing and a "shield"
// response (protecting the head/torso in a foetal-like pose for extreme
// danger - fast spins, heavy impacts, multiple simultaneous hazards) and
// feeds HeadDodge/Placement/Avoid for hazards that aren't imminent yet. Only
// the brace-packaging and instability-preparation outputs are ported here;
// Shield/Dodge/Placement/Avoid are separate, unported behaviours.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/Environment.h"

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
    float braceWeight = 1.0f; ///< 0 disables bracing entirely
  };

  struct FeedbackInputs
  {
    Hazard hazard;
    float hazardImportance = 0.0f;
  };

  struct Outputs
  {
    BraceHazard braceHazard;
    float braceHazardImportance = 0.0f;
    float instabilityPreparation = 0.0f;
    float instabilityPreparationImportance = 0.0f;
  };

  Data data;
  UpdateInputs in;
  FeedbackInputs feedIn;
  Outputs out;

  HazardManagement* m_owner;
};

} // namespace eph
