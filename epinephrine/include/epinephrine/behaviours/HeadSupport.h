#pragma once

// HeadSupport module: keeps the head supported and lifted above the chest in
// a comfortable posture (ported from the HeadSupport module implementation).

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class Head;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class HeadSupport : public Module
{
public:
  HeadSupport(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "HeadSupport"; }

  void create(Head* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct UpdateInputs
  {
    /// Desired rotation of the end of the head relative to the root (in root's space)
    Quat desiredHeadRelChestOrientation;
    float desiredHeadRelChestOrientationImportance = 0.0f;
  };

  struct Outputs
  {
    LimbControl control;
    float controlImportance = 0.0f;
  };

  UpdateInputs in;
  Outputs out;

  Head* m_owner;
};

} // namespace eph
