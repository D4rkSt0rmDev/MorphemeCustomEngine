#pragma once

// ArmStandingSupport module: maintains a raised stance of the body relative to
// the ground; controls the position of the chest (ported from the
// ArmStandingSupport module implementation). Uses the shared standing support
// helpers in StandingSupport.h.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/StandingSupport.h"

namespace eph
{

class Arm;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class ArmStandingSupport : public Module
{
public:
  ArmStandingSupport(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = StandingSupportData(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "ArmStandingSupport"; }

  void create(Arm* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct FeedbackOutputs : public StandingSupportFeedbackOutputs
  {
    float chestControlAmount = 0.0f; ///< How much chest control due to arm strength
  };

  StandingSupportUpdateInputs in;
  StandingSupportOutputs out;
  FeedbackOutputs feedOut;
  StandingSupportData data;

  Arm* m_owner;
};

} // namespace eph
