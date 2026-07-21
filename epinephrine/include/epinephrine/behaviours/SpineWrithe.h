#pragma once

// SpineWrithe module: randomly displaces and rotates the chest from a base
// pose at a fixed frequency, for flailing/unconscious motion (ported from the
// SpineWrithe module implementation).

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/LimbControl.h"
#include "epinephrine/behaviours/WritheParameters.h"
#include "epinephrine/math/RNG.h"

namespace eph
{

class Spine;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class SpineWrithe : public Module
{
public:
  SpineWrithe(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "SpineWrithe"; }

  void create(Spine* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    Matrix34 targetTM = Matrix34(Matrix34::kIdentity); ///< Relative to the root
    ModuleRNG rng;
    float lastResetTimer = 0.0f;
  };

  struct UpdateInputs
  {
    WritheParameters writheParams;
    float writheParamsImportance = 0.0f;
  };

  struct Outputs
  {
    LimbControl control;
    float controlImportance = 0.0f;
  };

  Data data;
  UpdateInputs in;
  Outputs out;

  Spine* m_owner;
};

} // namespace eph
