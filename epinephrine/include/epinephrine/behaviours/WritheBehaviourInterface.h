#pragma once

// WritheBehaviourInterface module: the behaviour-level class that turns the
// behaviour parameters into per-limb WritheParameters for the arm/leg/spine
// writhe modules (ported from the WritheBehaviourInterface module
// implementation). Owns a plain Params struct (defaults from the Writhe
// behaviour definition) in place of the reference's runtime behaviour node.
//
// Deviation note: the reference gates writhe per limb on an animated
// "DefaultPose" input's per-limb weight (bp.m_poseWeights[index] > 0). This
// engine has no animation layer, so defaultPose is populated once (like
// BalanceBehaviourInterface's balancePose/readyPose) from the character's
// bind pose with full weight, and head writhe (which the reference drives
// through the separate RandomLook module) is not ported.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BalanceBehaviourInterface.h" // for BodyPoseData
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/RandomLook.h" // for RandomLook::Params
#include "epinephrine/behaviours/WritheParameters.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class WritheBehaviourInterface : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour parameters (defaults from the Writhe behaviour definition).
  struct Params
  {
    // Sets an average pose for the character's body during the behaviour; random movement of body
    // parts is interpreted as offsets from this pose. No animation layer, so this defaults to the
    // character's bind pose with full weight (populated by the application, see BalancePose/ReadyPose
    // in BalanceBehaviourInterface for the equivalent pattern).
    BodyPoseData defaultPose;

    float armsDriveCompensationScale[NetworkConstants::networkMaxNumArms] = { 1.0f, 1.0f };
    float armsAmplitudeScale[NetworkConstants::networkMaxNumArms] = { 0.75f, 0.75f };
    float armsFrequency[NetworkConstants::networkMaxNumArms] = { 15.0f, 15.0f }; ///< Hz
    bool armsBasedOnDefaultPose[NetworkConstants::networkMaxNumArms] = { true, true };
    float importanceArm[NetworkConstants::networkMaxNumArms] = { 1.0f, 1.0f };

    float legsDriveCompensationScale[NetworkConstants::networkMaxNumLegs] = { 1.0f, 1.0f };
    float legsAmplitudeScale[NetworkConstants::networkMaxNumLegs] = { 0.75f, 0.75f };
    float legsFrequency[NetworkConstants::networkMaxNumLegs] = { 10.0f, 10.0f }; ///< Hz
    bool legsBasedOnDefaultPose[NetworkConstants::networkMaxNumLegs] = { true, true };
    float importanceLeg[NetworkConstants::networkMaxNumLegs] = { 1.0f, 1.0f };

    float spinesDriveCompensationScale[NetworkConstants::networkMaxNumSpines] = { 1.0f };
    float spinesAmplitudeScale[NetworkConstants::networkMaxNumSpines] = { 0.75f };
    float spinesFrequency[NetworkConstants::networkMaxNumSpines] = { 15.0f }; ///< Hz
    bool spinesBasedOnDefaultPose[NetworkConstants::networkMaxNumSpines] = { true };
    float importanceSpine[NetworkConstants::networkMaxNumSpines] = { 1.0f };

    // Head "writhe" in the reference is random glancing driven through the RandomLook module.
    float importanceHead[NetworkConstants::networkMaxNumHeads] = { 1.0f };
  };

  WritheBehaviourInterface(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "WritheBehaviourInterface"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
  };

  struct Outputs
  {
    WritheParameters armsParams[NetworkConstants::networkMaxNumArms];
    float armsParamsImportance[NetworkConstants::networkMaxNumArms] = {};
    WritheParameters legsParams[NetworkConstants::networkMaxNumLegs];
    float legsParamsImportance[NetworkConstants::networkMaxNumLegs] = {};
    WritheParameters spinesParams[NetworkConstants::networkMaxNumSpines];
    float spinesParamsImportance[NetworkConstants::networkMaxNumSpines] = {};
    // Head writhe: random glance parameters for the RandomLook module.
    RandomLook::Params randomLookParameters;
    float randomLookParametersImportance = 0.0f;
  };

  Params params;
  Data data;
  Outputs out;

  MyNetwork* m_owner;
};

} // namespace eph
