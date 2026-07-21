#pragma once

// BraceChooser module: decides which leg(s) should brace, based on how far
// each leg's intended brace placement is from its current position (smaller
// motion for larger gain in stability wins) - ported from the BraceChooser
// module implementation.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class BraceChooser : public Module
{
public:
  BraceChooser(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { out = Outputs(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "BraceChooser"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct FeedbackInputs
  {
    BraceState braceStates[NetworkConstants::networkMaxNumLegs];
    int32_t numBraceStates = 0;
  };

  struct Outputs
  {
    bool shouldBrace[NetworkConstants::networkMaxNumLegs] = {};
  };

  FeedbackInputs feedIn;
  Outputs out;

  MyNetwork* m_owner;
};

} // namespace eph
