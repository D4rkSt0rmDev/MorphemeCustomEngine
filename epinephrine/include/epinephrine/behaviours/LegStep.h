#pragma once

// LegStep module: makes the leg move to prepare to support the pelvis
// (ported from the LegStep module implementation). Uses the shared step
// helpers in Step.h.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/Step.h"

namespace eph
{

class Leg;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class LegStep : public Module
{
public:
  LegStep(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = StepData(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "LegStep"; }

  void create(Leg* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  StepUpdateInputs in;
  StepOutputs out;
  StepFeedbackOutputs feedOut;
  StepData data;

  Leg* m_owner;
};

} // namespace eph
