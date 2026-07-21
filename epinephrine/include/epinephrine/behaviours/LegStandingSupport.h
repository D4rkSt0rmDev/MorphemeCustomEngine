#pragma once

// LegStandingSupport module: maintains a raised stance of the body relative to
// the ground; controls the position of the pelvis (ported from the
// LegStandingSupport module implementation). Uses the shared standing support
// helpers in StandingSupport.h.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/StandingSupport.h"

namespace eph
{

class Leg;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class LegStandingSupport : public Module
{
public:
  LegStandingSupport(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = StandingSupportData(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "LegStandingSupport"; }

  void create(Leg* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct FeedbackOutputs : public StandingSupportFeedbackOutputs
  {
    float pelvisControlAmount = 0.0f; ///< How much pelvis control due to leg strength
  };

  StandingSupportUpdateInputs in;
  StandingSupportOutputs out;
  FeedbackOutputs feedOut;
  StandingSupportData data;

  Leg* m_owner;
};

} // namespace eph
