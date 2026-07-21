#pragma once

// LegPose module: applies a pose request to the leg, producing limb control
// targets for the leg end relative to the limb root (ported from the LegPose
// module implementation).

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class Leg;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class LegPose : public Module
{
public:
  LegPose(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "LegPose"; }

  void create(Leg* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct UpdateInputs
  {
    // priority(animateBehaviourInterface.legPoseLowPriority, idleAwakeBehaviourInterface.legPose)
    PoseData poseLowImp;
    float poseLowImpImportance = 0.0f;
    // winnerTakesAll(shieldBehaviourInterface.legPose, shieldActionBehaviourInterface.legPose,
    //                animateBehaviourInterface.legPoseHighPriority)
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

  Leg* m_owner;
};

} // namespace eph
