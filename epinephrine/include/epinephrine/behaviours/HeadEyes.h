#pragma once

// HeadEyes module: tracks a smoothed gaze vector towards a target and
// forwards the processed target down to HeadPoint (ported from the HeadEyes
// module implementation).

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

class Head;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class HeadEyes : public Module
{
public:
  HeadEyes(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "HeadEyes"; }

  void create(Head* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    Vector3 eyeVector{Vector3::InitZero};   ///< Vector from head to look target
    Vector3 focalCentre{Vector3::InitZero}; ///< Look target in world space
    float focalRadius = 0.0f;               ///< Radius of sphere of vision
    bool doingPoint = false;                ///< Used for hysteresis
  };

  struct UpdateInputs
  {
    TargetRequest target;
    float targetImportance = 0.0f;
    bool shutEyes = false;
    float shutEyesImportance = 0.0f;
  };

  struct Outputs
  {
    TargetRequest lookTarget; ///< Forwarded down to HeadPoint
    float lookTargetImportance = 0.0f;
    Vector3 focalCentre{Vector3::InitZero};
    float focalCentreImportance = 0.0f;
    float focalRadius = 0.0f;
    float focalRadiusImportance = 0.0f;
  };

  struct FeedbackOutputs
  {
    Vector3 focalCentre{Vector3::InitZero};
    float focalCentreImportance = 0.0f;
    Vector3 focalDirection{Vector3::InitZero};
    float focalDirectionImportance = 0.0f;
  };

  Data data;
  UpdateInputs in;
  Outputs out;
  FeedbackOutputs feedOut;

  Head* m_owner;
};

} // namespace eph
