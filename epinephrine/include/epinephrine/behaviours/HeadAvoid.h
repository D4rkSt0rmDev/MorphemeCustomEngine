#pragma once

// HeadAvoid module: repositions the head to keep it a safe distance from a
// hazard plane, usually to prevent collision, just like humans tend to keep
// their head from touching objects (ported from the HeadAvoid module
// implementation).

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class Head;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class HeadAvoid : public Module
{
public:
  HeadAvoid(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "HeadAvoid"; }

  void create(Head* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    Vector3 headShift{Vector3::InitZero}; ///< Amount of translation required to avoid the target
    float importance = 0.0f;              ///< Used on control
    float safeRadius = 0.0f;              ///< The radius at which no head movement is necessary,
                                          ///< not the same as the equilibrium radius
  };

  struct UpdateInputs
  {
    SpatialTarget avoidTarget; ///< Position, normal of target to avoid
    float avoidTargetImportance = 0.0f;
    float avoidRadius = 0.0f;  ///< Max radius at which to avoid, equilibrium will be less than this radius
    float avoidRadiusImportance = 0.0f;
    bool twoSidedTarget = false; ///< True means a 2-sided plane (unused by the reference algorithm;
                                 ///< kept for fidelity)
  };

  struct Outputs
  {
    LimbControl control; ///< IK control of the neck joints
    float controlImportance = 0.0f;
  };

  struct FeedbackOutputs
  {
    // Request motion from the chest, to aid in achieving the avoid task
    TranslationRequest rootTranslationRequest;
    float rootTranslationRequestImportance = 0.0f;
    RotationRequest rootRotationRequest;
    float rootRotationRequestImportance = 0.0f;
  };

  Data data;
  UpdateInputs in;
  Outputs out;
  FeedbackOutputs feedOut;

  Head* m_owner;
};

} // namespace eph
