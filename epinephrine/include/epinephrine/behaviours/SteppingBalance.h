#pragma once

// SteppingBalance module: stepping balance control/management (ported from
// the SteppingBalance module implementation). Poses the arms when stepping and
// produces the look target for the step direction.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BalanceParameters.h"
#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

class BalanceManagement;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class SteppingBalance : public Module
{
public:
  SteppingBalance(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "SteppingBalance"; }

  void create(BalanceManagement* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    float timeSinceLastStep = 0.0f;
    float steppingTime = 0.0f;
    Vector3 horLookDir{Vector3::InitZero};
    float armPoseAmount = 0.0f;
    int32_t stepCount = 0;
    bool wasStepping = false;
    int32_t stepLegIndex = -1;
    enum BackwardsLookDir { NONE, LEFT, RIGHT };
    uint32_t backwardsLookDir = NONE;
  };

  struct UpdateInputs
  {
    SteppingBalanceParameters steppingBalanceParameters;
    float steppingBalanceParametersImportance = 0.0f;
    Matrix34 armReadyPoseEndRelativeToRoot[NetworkConstants::networkMaxNumArms];
    float armReadyPoseEndRelativeToRootImportance[NetworkConstants::networkMaxNumArms] = {};
    Matrix34 armBalancePoseEndRelativeToRoot[NetworkConstants::networkMaxNumArms];
    float armBalancePoseEndRelativeToRootImportance[NetworkConstants::networkMaxNumArms] = {};
  };

  struct FeedbackInputs
  {
    bool isDoingRecoveryStep = false;
    BodyState centreOfMassBodyState;
    bool isLegStepping[NetworkConstants::networkMaxNumLegs] = {};
    Vector3 stepDir[NetworkConstants::networkMaxNumLegs];
    Vector3 groundVel{Vector3::InitZero};
  };

  struct FeedbackOutputs
  {
    float timeSinceLastStep = 0.0f;
    float steppingTime = 0.0f;
    int32_t stepCount = 0;
  };

  struct Outputs
  {
    // When stepping, it's normal to look where you're going!
    TargetRequest lookTarget;
    float lookTargetImportance = 0.0f;

    // These will only be output when we're stepping.
    PoseData armPose[NetworkConstants::networkMaxNumArms];
    float armPoseImportance[NetworkConstants::networkMaxNumArms] = {};
  };

  Data data;
  UpdateInputs in;
  FeedbackInputs feedIn;
  FeedbackOutputs feedOut;
  Outputs out;

  BalanceManagement* m_owner;
};

} // namespace eph
