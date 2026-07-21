#pragma once

// HeadPose module: applies a pose request to the head, producing limb control
// targets for the head end relative to the limb root (ported from the HeadPose
// module implementation).

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class Head;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class HeadPose : public Module
{
public:
  HeadPose(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "HeadPose"; }

  void create(Head* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct UpdateInputs
  {
    // priority(animateBehaviourInterface.headPoseLowPriority, idleAwakeBehaviourInterface.headPose,
    //          writheBehaviourInterface.headPose)
    PoseData poseLowImp;
    float poseLowImpImportance = 0.0f;
    // winnerTakesAll(shieldBehaviourInterface.headPose, shieldActionBehaviourInterface.headPose,
    //                animateBehaviourInterface.headPoseHighPriority)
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

  Head* m_owner;
};

} // namespace eph
