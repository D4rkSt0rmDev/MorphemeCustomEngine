#pragma once

// HeadAvoidBehaviourInterface module: the behaviour-level class that turns a
// game-specified hazard plane into a SpatialTarget (plus safe radius) for the
// heads (ported from the HeadAvoidBehaviourInterface module implementation).
// Owns a plain Params struct (defaults from the HeadAvoid behaviour
// definition) that the application can modify before or between updates, in
// place of the reference's runtime behaviour node.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class HeadAvoidBehaviourInterface : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour parameters (defaults from the HeadAvoid behaviour definition).
  struct Params
  {
    // Attribute.
    bool twoSidedPlane = false; ///< Determines if the character always avoids the plane from both
                                ///< sides, or just one side.

    // Control params. The plane to avoid, in absolute world space units.
    Vector3 avoidPlanePosition{Vector3::InitZero}; ///< Position of the hazard plane to avoid.
    Vector3 avoidPlaneNormal{Vector3::InitZero};   ///< Surface normal of the hazard plane to avoid.
    float avoidSafeDistance = 0.5f;                ///< Sets the maximum distance a hazard plane can
                                                   ///< be from the character before it is ignored by
                                                   ///< the behaviour. In metres (standard character).
    float weight = 1.0f;                           ///< The weight (importance) of this behaviour
                                                   ///< relative to others, 0 to 1.
  };

  HeadAvoidBehaviourInterface(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "HeadAvoidBehaviourInterface"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
  };

  struct Outputs
  {
    SpatialTarget avoidTarget; ///< Choice of output defines whether it has priority or not when competing
    float avoidTargetImportance = 0.0f;
    float avoidRadius = 0.0f;  ///< Max radius at which to avoid, equilibrium will be less than this radius
    float avoidRadiusImportance = 0.0f;
    bool twoSidedTarget = false; ///< Since we avoid a plane, the plane can optionally be two-sided
  };

  Params params;
  Data data;
  Outputs out;

  MyNetwork* m_owner;
};

} // namespace eph
