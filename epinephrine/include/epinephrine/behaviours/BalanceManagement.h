#pragma once

// BalanceManagement module: high-level balance control/management (ported
// from the BalanceManagement module). It is a junction hub with no update or
// feedback logic of its own; it owns the StaticBalance/SteppingBalance
// children (BalancePoser is ported in a later stage) and forwards the
// pelvis-relative balance pose to the body balance module.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/StaticBalance.h"
#include "epinephrine/behaviours/SteppingBalance.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class BalanceManagement : public Module
{
public:
  BalanceManagement(ModuleCon* moduleCon) :
    Module(moduleCon),
    m_staticBalance(moduleCon),
    m_steppingBalance(moduleCon),
    m_owner(0)
  {
  }

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 2; }
  Module* getChild(int32_t index) const override;
  const char* getChildName(int32_t index) const override;
  const Module* getOwner() const override;
  const char* getClassName() const override { return "BalanceManagement"; }

  void create(MyNetwork* owner, int childIndex);

  // Junction combining of the children's outputs (update phase).
  void combineOutputs();

  struct UpdateInputs
  {
    bool supportWithLegs = false;
    bool supportWithArms = false;
  };

  struct FeedbackInputs
  {
    float impendingInstability = 0.0f; ///< magnitude of the instability, importance is 1/(1+time to instability)
    float impendingInstabilityImportance = 0.0f;
    float supportAmount = 0.0f;

    RotationRequest pelvisRotationRequest;
    float pelvisRotationRequestImportance = 0.0f;
    TranslationRequest pelvisTranslationRequest;
    float pelvisTranslationRequestImportance = 0.0f;
    DirectionRequest chestDirectionRequest;
    float chestDirectionRequestImportance = 0.0f;
    DirectionRequest pelvisDirectionRequest;
    float pelvisDirectionRequestImportance = 0.0f;

    bool isStepping = false;
  };

  struct Outputs
  {
    Matrix34 pelvisRelSupport;
    float pelvisRelSupportImportance = 0.0f;
    Quat headRelChestOrientation[NetworkConstants::networkMaxNumHeads];
    float headRelChestOrientationImportance[NetworkConstants::networkMaxNumHeads] = {};
  };

  UpdateInputs in;
  FeedbackInputs feedIn;
  Outputs out;

  // module children
  StaticBalance m_staticBalance;
  SteppingBalance m_steppingBalance;

  MyNetwork* m_owner;
};

} // namespace eph
