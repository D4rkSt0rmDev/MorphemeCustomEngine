#pragma once

// LookBehaviourInterface module: the behaviour-level class that turns a
// world-space look target into a TargetRequest for the heads (ported from the
// LookBehaviourInterface module implementation). Owns a plain Params struct
// (defaults from the Look behaviour definition) that the application can
// modify before or between updates, in place of the reference's runtime
// behaviour node.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class LookBehaviourInterface : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour parameters (defaults from the Look behaviour definition).
  struct Params
  {
    // Ignore out of range targets: don't look at a target if the direction from the pelvis to the
    // target is outside of this range. The centre of the range points in the pelvis forward
    // direction. Pitch and Yaw are in degrees.
    bool ignoreDirectionWhenOutOfRange = false;
    float targetYawRight = -90.0f;
    float targetYawLeft = 90.0f;
    float targetPitchDown = -90.0f;
    float targetPitchUp = 90.0f;

    // Control params.
    Vector3 lookPosition{Vector3::InitZero}; ///< Position in world space to look at.
    float wholeBodyLook = 0.2f;              ///< How much of the body to move when looking, 0 to 1.
    float lookWeight = 1.0f;                 ///< The weight (importance) of the look behaviour relative to others.
  };

  LookBehaviourInterface(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "LookBehaviourInterface"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
  };

  struct Outputs
  {
    TargetRequest target;
    float targetImportance = 0.0f;
  };

  Params params;
  Data data;
  Outputs out;

  MyNetwork* m_owner;
};

} // namespace eph
