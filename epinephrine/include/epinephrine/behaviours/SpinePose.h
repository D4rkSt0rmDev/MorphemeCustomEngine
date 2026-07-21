#pragma once

// SpinePose module: applies a pose request to the spine, producing limb control
// targets for the spine end relative to the limb root (ported from the
// SpinePose module implementation).

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class Spine;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class SpinePose : public Module
{
public:
  SpinePose(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "SpinePose"; }

  void create(Spine* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct UpdateInputs
  {
    // priority(hazardManagement.freeFallManagement.spinePose,
    //          animateBehaviourInterface.spinePoseLowPriority, idleAwakeBehaviourInterface.spinePose)
    PoseData poseLowImp;
    float poseLowImpImportance = 0.0f;
    // winnerTakesAll(shieldBehaviourInterface.spinePose, shieldActionBehaviourInterface.spinePose,
    //                animateBehaviourInterface.spinePoseHighPriority)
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

  Spine* m_owner;
};

} // namespace eph
