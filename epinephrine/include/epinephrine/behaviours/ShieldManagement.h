#pragma once

// ShieldManagement module: coordinates the shielding of the whole character -
// decides when the danger is extreme enough to warrant a foetal-like shield
// pose (fast spins, heavy impacts, multiple simultaneous hazards, imminent
// unavoidable impacts), works out the yaw that turns the spine away from the
// hazard and drives the smooth return to the default pose once the danger has
// passed (ported, in simplified form, from the ShieldManagement module
// implementation).
//
// Deviation note: in the reference the shield *decision* logic lives in
// HazardResponse (which outputs shieldDirectionToHazard, winner-takes-all
// combined by a junction with the ShieldAction-forced direction before
// reaching this module). This engine's HazardResponse port deliberately
// skipped that logic, so it is ported here instead: ShieldManagement takes
// the same hazard inputs HazardResponse gets (from ImpactPredictor) and
// computes the shield direction itself. The brace-packaging outputs stay in
// HazardResponse - nothing here duplicates them.

#include <malloc.h>

#include "epinephrine/core/Module.h"
#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/Environment.h"

namespace eph
{

class HazardManagement;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
// Thresholds above which a hazard is dangerous enough to trigger a shield response (ported from
// the ShieldParameters type). Values are in scaled (per-character) units - the behaviour
// interface applies the dimensional scaling before outputting them.
struct ShieldParameters
{
  float impactResponseSpeedForShield = 0.0f; ///< shield if the impact will change speed by more than this
  float angularSpeedForShield = 0.0f;        ///< shield if the character is rotating faster than this
  float tangentialSpeedForShield = 0.0f;     ///< shield if sliding along a bigger object faster than this

  EPH_INLINE void operator*=(const float fVal)
  {
    impactResponseSpeedForShield *= fVal;
    angularSpeedForShield *= fVal;
    tangentialSpeedForShield *= fVal;
  }

  EPH_INLINE ShieldParameters operator*(const float fVal) const
  {
    ShieldParameters result;
    result.impactResponseSpeedForShield = impactResponseSpeedForShield * fVal;
    result.angularSpeedForShield = angularSpeedForShield * fVal;
    result.tangentialSpeedForShield = tangentialSpeedForShield * fVal;
    return result;
  }

  EPH_INLINE void operator+=(const ShieldParameters& rhs)
  {
    impactResponseSpeedForShield += rhs.impactResponseSpeedForShield;
    angularSpeedForShield += rhs.angularSpeedForShield;
    tangentialSpeedForShield += rhs.tangentialSpeedForShield;
  }

  EPH_INLINE ShieldParameters operator+(const ShieldParameters& rhs) const
  {
    ShieldParameters result;
    result.impactResponseSpeedForShield = impactResponseSpeedForShield + rhs.impactResponseSpeedForShield;
    result.angularSpeedForShield = angularSpeedForShield + rhs.angularSpeedForShield;
    result.tangentialSpeedForShield = tangentialSpeedForShield + rhs.tangentialSpeedForShield;
    return result;
  }
};

//----------------------------------------------------------------------------------------------------------------------
class ShieldManagement : public Module
{
public:
  ShieldManagement(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "ShieldManagement"; }

  void create(HazardManagement* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
    float shieldTimer = 0.0f; ///< time since the current shield started (0 = not shielding)
    float yawAngle = 0.0f;    ///< yaw angle the spine is currently turning away by

    // Hazard-tracking state used by the shield decision logic (in the reference this lives in
    // the HazardResponse data block - see the header note).
    int64_t lastHazardID = 0;
    Vector3 lastImpactPos{Vector3::InitZero};
    Vector3 lastHazardVel{Vector3::InitZero};
    float lastHazardDanger = 0.0f;
    float lastTimeToImpact = 0.0f;
    bool wasDoingShieldInUrgency = false;

    // Winner-takes-all combination of the internally decided shield direction and the
    // externally forced one (ShieldAction path), cached in update() for reuse in feedback().
    Vector3 directionToHazard{Vector3::InitZero};
    float directionToHazardImportance = 0.0f;
  };

  struct UpdateInputs
  {
    ShieldParameters shieldParameters;
    float shieldParametersImportance = 0.0f;
    Vector3 directionToHazard{Vector3::InitZero}; ///< externally forced shield direction, world space (ShieldAction path)
    float directionToHazardImportance = 0.0f;
    float smoothReturnTP = 1.0f; ///< time the character needs to stop shielding completely (already time-scaled)
    float turnAwayScale = 1.0f;  ///< scales the amount of rotation to turn away from the hazard (0 - 1)
  };

  struct FeedbackInputs
  {
    Hazard hazard;                    ///< the predicted incoming hazard (same input HazardResponse gets)
    float hazardImportance = 0.0f;
    bool hazardsNotBraceable = false; ///< multiple simultaneous hazards that can't all be braced against
    float supportAmount = 0.0f;       ///< how well the character is supported (bodyFrame.feedOut.supportAmount)
    LimbTransform supportTM;          ///< in support this is considered the "fixed root" of the system
    float supportTMImportance = 0.0f;
  };

  struct Outputs
  {
    RotationRequest spineRotationRequest[NetworkConstants::networkMaxNumSpines];
    float spineRotationRequestImportance[NetworkConstants::networkMaxNumSpines] = {};
  };

  struct FeedbackOutputs
  {
    float shieldSpineYawAngle = 0.0f; ///< yaw angle to turn away from the hazard
    float shieldSpineYawAngleImportance = 0.0f;
    float hazardAngle = 0.0f;         ///< relative to the support forwards direction
    float hazardAngleImportance = 0.0f;
    float doShieldWithUpperBody = 0.0f;
    float doShieldWithUpperBodyImportance = 0.0f;
    float doShieldWithLowerBody = 0.0f; ///< only sent when the character is not supported
    float doShieldWithLowerBodyImportance = 0.0f;
    float driveCompensationScale = 1.0f; ///< multiplies the normalDriveCompensation of each limb
    float driveCompensationScaleImportance = 0.0f;
  };

  Data data;
  UpdateInputs in;
  FeedbackInputs feedIn;
  Outputs out;
  FeedbackOutputs feedOut;

  // The module contains 16-byte aligned math types, which plain new does not
  // guarantee in 32-bit builds.
  static void* operator new(size_t size) { return _aligned_malloc(size, 16); }
  static void operator delete(void* ptr) { _aligned_free(ptr); }

  HazardManagement* m_owner;
};

} // namespace eph
