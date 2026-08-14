#pragma once

// ObserveBehaviourInterface module: the behaviour-level class that makes the
// character automatically look at nearby moving objects (ported from the
// ObserveBehaviourInterface module implementation). It scores objects against
// relevance thresholds and outputs a look target for the selected object.
//
// Unlike the reference, which reads the parameters from a runtime behaviour
// node, this module owns a plain Params struct (defaults from the Observe
// behaviour definition) that the application can modify before or between
// updates.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/Environment.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
// Criteria for choosing which environment object to observe (ported from the
// ObjectMetric type, POD only - the reference's getMetric scoring helper is used by
// the EnvironmentAwareness module, which is not ported).
struct ObjectMetric
{
  // absolute cutoffs
  float minMass = 0.0f;
  float maxAverageSize = 0.0f;

  // coefficients which sum together
  float speedSquaredCoefficient = 0.0f;
  float accelerationSquaredCoefficient = 0.0f;
  float distanceSquaredCoefficient = 0.0f;

  Vector3 charactersPosition{Vector3::InitZero};
  Vector3 charactersVelocity{Vector3::InitZero};

  int64_t focusShapeID = -1;     ///< A shape to focus on
  float shapeAdvantage = 0.0f;   ///< For value hysteresis
  float interestReductionRate = 0.0f;
};

//----------------------------------------------------------------------------------------------------------------------
class ObserveBehaviourInterface : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour parameters (defaults from the Observe behaviour definition).
  struct Params
  {
    // Observed object.
    float minSpeed = 1.5f;        ///< Minimum relative speed at which a moving object is observed, m/s
    float minAcceleration = 8.0f; ///< Minimum relative acceleration at which a moving object is observed, m/s^2
    float maxDistance = 4.0f;     ///< Maximum distance at which an object is observed, metres
    float maxSize = 4.0f;         ///< Maximum size of an observed object, metres
    float minMass = 0.1f;         ///< Smallest mass at which an object is observed, kg
    float winnersAdvantage = 0.5f;///< Extra boost for the highest rated object, to reduce flipping
    float interestReductionRate = 0.5f; ///< Rate of exponential decrease of the observe weight, 1/seconds

    // Control params.
    float observeWeight = 1.0f; ///< The weight (importance) of the look relative to other looking.
  };

  ObserveBehaviourInterface(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "ObserveBehaviourInterface"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
    ObjectMetric findObject;
  };

  struct FeedbackInputs
  {
    Environment::State foundObject;
    float foundObjectMetric = 0.0f;
  };

  struct Outputs
  {
    ObjectMetric findObject;
    TargetRequest focalCentre;
    float focalCentreImportance = 0.0f;
  };

  struct FeedbackOutputs
  {
    // Indicates how strongly the selected object is being observed: 0 when no objects
    // are observed, 1 when the character is only looking at the selected object (the
    // reference reports this via an output control param).
    float observedWeight = 0.0f;
  };

  Params params;
  Data data;
  FeedbackInputs feedIn;
  Outputs out;
  FeedbackOutputs feedOut;

  MyNetwork* m_owner;
};

} // namespace eph
