#pragma once

// ArmWrithe module: randomly displaces the hand from a base pose at a fixed
// frequency, for flailing/unconscious motion (ported from the ArmWrithe
// module implementation).

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/LimbControl.h"
#include "epinephrine/behaviours/WritheParameters.h"
#include "epinephrine/math/RNG.h"

namespace eph
{

class Arm;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class ArmWrithe : public Module
{
public:
  ArmWrithe(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "ArmWrithe"; }

  void create(Arm* owner, int childIndex);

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

  Arm* m_owner;
};

} // namespace eph
