#pragma once

// HeadPoint module: turns the head/neck to look at a target (ported from the
// HeadPoint module implementation).

#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class Head;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class HeadPoint : public Module
{
public:
  HeadPoint(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "HeadPoint"; }

  void create(Head* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    LimbTransform headTM; ///< Smoothed transform
    Vector3 lastTarget{Vector3::InitZero};
    Vector3 targetRotation{Vector3::InitZero};
    ProcessRequest process;
    float lastTargetImportance = 0.0f;
  };

  struct UpdateInputs
  {
    TargetRequest target;
    float targetImportance = 0.0f;
    float supportAmount = 0.0f; ///< Is chest supported in any way (unused by the reference algorithm; kept for fidelity)
    float supportAmountImportance = 0.0f;
  };

  struct Outputs
  {
    LimbControl control; ///< IK control of neck joints
    float controlImportance = 0.0f;
  };

  struct FeedbackOutputs
  {
    RotationRequest rootRotationRequest; ///< How much we want our root to be rotated to help us look
    float rootRotationRequestImportance = 0.0f;
  };

  Data data;
  UpdateInputs in;
  Outputs out;
  FeedbackOutputs feedOut;

  Head* m_owner;
};

} // namespace eph
