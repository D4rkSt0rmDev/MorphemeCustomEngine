#pragma once

// ArmPose module: applies a pose request to the arm, producing limb control
// targets for the arm end relative to the limb root (ported from the ArmPose
// module implementation).

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class Arm;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class ArmPose : public Module
{
public:
  ArmPose(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "ArmPose"; }

  void create(Arm* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct UpdateInputs
  {
    // priority(animateBehaviourInterface.armPoseLowPriority, balanceBehaviourInterface.armBalancePose,
    //          balanceManagement.steppingBalance.armPose, idleAwakeBehaviourInterface.armPose)
    PoseData poseLowImp;
    float poseLowImpImportance = 0.0f;
    // winnerTakesAll(shieldBehaviourInterface.armPose, shieldActionBehaviourInterface.armPose,
    //                animateBehaviourInterface.armPoseHighPriority)
    PoseData poseHighImp;
    float poseHighImpImportance = 0.0f;
  };

  struct Outputs
  {
    LimbControl controlLowImp;
    float controlLowImpImportance = 0.0f;
    LimbControl controlHighImp;
    float controlHighImpImportance = 0.0f;
  };

  UpdateInputs in;
  Outputs out;

  Arm* m_owner;
};

} // namespace eph
