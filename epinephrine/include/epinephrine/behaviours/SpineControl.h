#pragma once

// SpineControl module: basic control of the spine with local orientation and
// position offsets (ported from the SpineControl module implementation).
// Builds the limb control that drives the spine joints from the requests
// forwarded by the spine support.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class Spine;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class SpineControl : public Module
{
public:
  SpineControl(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "SpineControl"; }

  void create(Spine* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct UpdateInputs
  {
    RotationRequest endRotationRequest;       ///< Desired rotation of the chest
    float endRotationRequestImportance = 0.0f;
    RotationRequest rootRotationRequest;      ///< Desired rotation of the pelvis
    float rootRotationRequestImportance = 0.0f;
    TranslationRequest endTranslationRequest; ///< Desired translation of the chest
    float endTranslationRequestImportance = 0.0f;
    TranslationRequest rootTranslationRequest;///< Desired translation of the pelvis
    float rootTranslationRequestImportance = 0.0f;

    float dampingIncrease = 0.0f;             ///< 0 is normal damping
    float dampingIncreaseImportance = 0.0f;
  };

  struct Outputs
  {
    LimbControl control;  ///< IK control of the spine
    float controlImportance = 0.0f;
  };

  UpdateInputs in;
  Outputs out;

  Spine* m_owner;
};

} // namespace eph
