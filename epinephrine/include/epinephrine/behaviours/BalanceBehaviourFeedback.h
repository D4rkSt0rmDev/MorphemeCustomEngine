#pragma once

// BalanceBehaviourFeedback module: mirrors the balance behaviour's
// support-with-legs/arms enables into the feedback path (ported from the
// BalanceBehaviourFeedback module implementation). The body balance module
// uses these as backup indications during the first feedback pass.

#include "epinephrine/core/Module.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class BalanceBehaviourFeedback : public Module
{
public:
  BalanceBehaviourFeedback(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "BalanceBehaviourFeedback"; }

  void create(MyNetwork* owner, int childIndex);

  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct FeedbackOutputs
  {
    bool supportWithLegs = false;
    bool supportWithArms = false;
  };

  FeedbackOutputs feedOut;

  MyNetwork* m_owner;
};

} // namespace eph
