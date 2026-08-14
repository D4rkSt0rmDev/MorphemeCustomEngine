#pragma once

// HazardManagement module: owns the impact-prediction sensing and brace
// arbitration shared by Brace and FreeFall (ported, in simplified form, from
// the HazardManagement module implementation).
//
// Deviation note: the reference's HazardManagement also owns GrabDetection
// and Grab as children (not ported here). Ported children: ImpactPredictor
// (sensing), HazardResponse (brace packaging + instability prep), BraceChooser
// (which leg should brace), FreeFallManagement and ShieldManagement.
//
// The potentialEnvironmentHazards patch set is populated by the engine (a
// PhysX scene query outside the eph:: layer, see EphCharacterSystem) once
// per frame before the network updates - the eph:: layer only ever sees the
// abstract Environment::Patch data, not PhysX types.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BraceChooser.h"
#include "epinephrine/behaviours/Environment.h"
#include "epinephrine/behaviours/FreeFallManagement.h"
#include "epinephrine/behaviours/HazardResponse.h"
#include "epinephrine/behaviours/ImpactPredictor.h"
#include "epinephrine/behaviours/ShieldManagement.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class HazardManagement : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour-level parameters for the chest protect sphere and brace response (in the reference
  // these come from whichever behaviour - Brace, FreeFall - is currently active; simplified here
  // to a single set of always-on parameters, with defaults from the Protect-family behaviours).
  struct Params
  {
    ProtectParameters protectParameters;
    float probeRadius = 0.0f; ///< 0 means "use the default radius" (see ImpactPredictor)
    float braceWeight = 1.0f; ///< 0 disables bracing entirely

    Params()
    {
      protectParameters.headLookAmount = 1.0f;
      protectParameters.sensitivityToCloseMovements = 1.0f;
      protectParameters.supportIgnoreRadius = 0.5f;
      protectParameters.objectTrackingRadius = 1.0f;
      protectParameters.hazardLookTime = 2.0f;
    }
  };

  HazardManagement(ModuleCon* moduleCon) :
    Module(moduleCon),
    m_chestImpactPredictor(moduleCon),
    m_hazardResponse(moduleCon),
    m_braceChooser(moduleCon),
    m_freeFallManagement(moduleCon),
    m_shieldManagement(moduleCon),
    m_owner(0)
  {
  }

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 5; }
  Module* getChild(int32_t index) const override;
  const char* getChildName(int32_t index) const override;
  const Module* getOwner() const override;
  const char* getClassName() const override { return "HazardManagement"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
    /// Set by the engine (scene query) once per frame before the network updates.
    Environment::PatchSet potentialEnvironmentHazards;
  };

  Params params;
  Data data;

  ImpactPredictor m_chestImpactPredictor;
  HazardResponse m_hazardResponse;
  BraceChooser m_braceChooser;
  FreeFallManagement m_freeFallManagement;
  ShieldManagement m_shieldManagement;

  MyNetwork* m_owner;
};

} // namespace eph
