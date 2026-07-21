#pragma once

// BalanceAssistant module: applies global assistance forces/torques on the
// pelvis, chest and feet to help the character keep its balance (ported from
// the BalanceAssistant module implementation). It is a global-access module:
// it reads the network state and writes forces directly to the physics rig.

#include "epinephrine/core/Module.h"
#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/behaviours/BalanceParameters.h"
#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

class BodyFrame;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class BalanceAssistant : public Module
{
public:
  BalanceAssistant(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "BalanceAssistant"; }

  void create(BodyFrame* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct UpdateInputs
  {
    LimbTransform desiredPelvisTM;
    float desiredPelvisTMImportance = 0.0f;
    BalanceAssistanceParameters balanceAssistanceParameters;
    float balanceAssistanceParametersImportance = 0.0f;
    float balanceAmount = 0.0f;
    float balanceAmountImportance = 0.0f;
  };

  struct FeedbackInputs
  {
    bool isStepping[NetworkConstants::networkMaxNumLegs] = {};
  };

  UpdateInputs in;
  FeedbackInputs feedIn;

  BodyFrame* m_owner;
};

} // namespace eph
