#pragma once

// EyesBehaviourInterface module: the behaviour-level class that reports where
// the character's eyes are looking (ported from the EyesBehaviourInterface
// module implementation). It is feedback-only: it forwards the head eyes
// module's focal direction/centre/radius to the application (the reference
// reports them via output control params).

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class EyesBehaviourInterface : public Module
{
public:
  EyesBehaviourInterface(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "EyesBehaviourInterface"; }

  void create(MyNetwork* owner, int childIndex);

  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
  };

  struct FeedbackInputs
  {
    Vector3 focalDirection{Vector3::InitZero}; ///< Direction character is looking in
    Vector3 focalCentre{Vector3::InitZero};    ///< Position character is looking at
    float focalRadius = 0.0f;                  ///< Radius of vision
  };

  struct FeedbackOutputs
  {
    Vector3 lookDirection{Vector3::InitZero}; ///< Normalised direction the character is looking in
    Vector3 focalCentre{Vector3::InitZero};   ///< World-space position the character is focussing on
    float focalRadius = 0.0f;                 ///< Radius around focalCentre in which objects are noticed
  };

  Data data;
  FeedbackInputs feedIn;
  FeedbackOutputs feedOut;

  MyNetwork* m_owner;
};

} // namespace eph
