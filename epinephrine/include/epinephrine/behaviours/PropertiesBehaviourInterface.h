#pragma once

// PropertiesBehaviourInterface module: the behaviour-level class that defines
// the common, limb-independent properties of the character (ported from the
// PropertiesBehaviourInterface module implementation). It pushes the support
// / ground / awareness properties into the network-global data.
//
// Unlike the reference, which reads the properties from runtime control
// params, this module owns a plain Params struct (defaults from the
// Properties behaviour definition) that the application can modify before or
// between updates.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class PropertiesBehaviourInterface : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour parameters (defaults from the Properties behaviour definition).
  struct Params
  {
    // When a supporting contact is lost, the character still considers itself partially
    // supported during this time period (so it does not suddenly "panic" if it hops off
    // the ground). In seconds (standard character).
    float collidingSupportTime = 0.5f;
    // If a surface slopes more than this angle, in degrees, then it will not be
    // considered "ground" for the purposes of balance etc.
    float maxSlopeForGround = 60.0f;
    // Only respond to objects in the environment when they are predicted to interact
    // with the character within this time. In seconds (standard character).
    float awarenessPredictionTime = 1.0f;

    // Joint projection: an additional solver step for correcting joint separation in
    // the physics rig. NOTE: this engine has no Morpheme physics rig, so these are
    // only forwarded to the outputs for the application to apply (see Outputs).
    bool enableJointProjection = false;
    float jointProjectionLinearTolerance = 0.1f;   ///< Tolerance above which joint separation will be corrected.
    float jointProjectionAngularTolerance = 10.0f; ///< Angular tolerance in degrees above which joint limit errors will be corrected.
    int32_t jointProjectionIterations = 1;         ///< Number of iterations used for resolving joint separation.
  };

  PropertiesBehaviourInterface(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "PropertiesBehaviourInterface"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
  };

  struct Outputs
  {
    // Joint projection request, for the application to forward to its physics rig
    // (the reference calls MR::PhysicsRig::requestJointProjectionParameters directly).
    // jointProjectionRequested is only true when params.enableJointProjection is set.
    bool jointProjectionRequested = false;
    int32_t jointProjectionIterations = 1;
    float jointProjectionLinearTolerance = 0.0f;
    float jointProjectionAngularTolerance = 0.0f;
  };

  Params params;
  Data data;
  Outputs out;

  MyNetwork* m_owner;
};

} // namespace eph
