#pragma once

// ImpactPredictor module: detects and predicts the single most dangerous
// upcoming impact against a "protect sphere" (e.g. around the chest), for
// Brace/FreeFall to react to (ported, in simplified form, from the
// ImpactPredictor module implementation - see Environment.h for the
// sphere-only patch simplification note).
//
// Deviation note: the reference also tracks a secondary "possible future
// hazard" (nearby, accelerating objects worth keeping an eye on even before
// they're on a collision course) and supports a separate, PxShape-filtered
// stream of "user hazards" injected by game code. Neither is ported here -
// they're refinements on top of the core "is something about to hit me"
// detection that Brace/FreeFall actually need.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/Environment.h"
#include "epinephrine/core/LimbTransforms.h"

namespace eph
{

class HazardManagement;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class ImpactPredictor : public Module
{
public:
  ImpactPredictor(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "ImpactPredictor"; }

  void create(HazardManagement* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    Hazard hazard;                    ///< so update() can access the hazard calculated in feedback()
    SphereTrajectory protectSphere;   ///< pos/vel/acc of the protection sphere (e.g. around the chest)
    Vector3 firstSeenPos{Vector3::InitZero}; ///< first-seen position of the hazard, for a stable look target
    float hazardUrgency = 0.0f;       ///< unitless 1/time-to-impact
    float lookTime = 1.0f;            ///< so the character doesn't look for too long at a former hazard
  };

  struct UpdateInputs
  {
    ProtectParameters protectParameters;
    float protectParametersImportance = 0.0f;
    float probeRadius = 0.0f;
    float probeRadiusImportance = 0.0f;
    float ignoreVerticalPredictionAmount = 0.0f;
  };

  struct FeedbackInputs
  {
    BodyState chestState;
    float supportAmount = 0.0f;
    Vector3 leanVector{Vector3::InitZero};
    float leanVectorImportance = 0.0f;
    LimbTransform supportTM;
    float supportTMImportance = 0.0f;
    Environment::PatchSet potentialEnvironmentHazards;
  };

  struct Outputs
  {
    TargetRequest focalCentre;
    float focalCentreImportance = 0.0f;
    SphereTrajectory sphereProjection; ///< always output, used by other awareness systems
  };

  struct FeedbackOutputs
  {
    Hazard hazard;
    float hazardImportance = 0.0f; ///< the hazard's urgency, doubling as importance
    bool hazardsNotBraceable = false;
  };

  Data data;
  UpdateInputs in;
  FeedbackInputs feedIn;
  Outputs out;
  FeedbackOutputs feedOut;

  HazardManagement* m_owner;
};

} // namespace eph
