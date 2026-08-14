#pragma once

// HeadDodgeBehaviourInterface module: the behaviour-level class that turns a
// game-specified hazard (position, velocity, radius) into a DodgeHazard for
// the heads (ported from the HeadDodgeBehaviourInterface module
// implementation). Owns a plain Params struct (defaults from the HeadDodge
// behaviour definition) that the application can modify before or between
// updates, in place of the reference's runtime behaviour node.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/HeadDodge.h" // for the DodgeHazard output type

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class HeadDodgeBehaviourInterface : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour parameters (defaults from the HeadDodge behaviour definition).
  struct Params
  {
    // Control params. Describe a hazard that the character should dodge in terms of its position,
    // velocity and radius. In absolute world space units.
    Vector3 hazardPosition{Vector3::InitZero}; ///< Position in absolute units and in world space.
    Vector3 hazardVelocity{Vector3::InitZero}; ///< Velocity in absolute units.
    float hazardRadius = 0.0f;                 ///< Radius of the hazard, this affects how far the
                                               ///< character leans when dodging. In absolute units.
    float weight = 1.0f;                       ///< The weight (importance) of this behaviour
                                               ///< relative to others, 0 to 1.
  };

  HeadDodgeBehaviourInterface(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "HeadDodgeBehaviourInterface"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
  };

  struct Outputs
  {
    DodgeHazard dodgeHazard; ///< Structure representing what needs to be dodged
    float dodgeHazardImportance = 0.0f;
  };

  Params params;
  Data data;
  Outputs out;

  MyNetwork* m_owner;
};

} // namespace eph
