#pragma once

// CharacteristicsBehaviourInterface module: the behaviour-level class that
// converts the character's strength/damping characteristics into the
// per-limb "reduction" multipliers the rest of the network consumes (ported
// from the CharacteristicsBehaviourInterface module implementation).
//
// Unlike the reference, which reads the scales from runtime control params,
// this module owns a plain Params struct (defaults from the Characteristics
// behaviour definition) that the application can modify before or between
// updates.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class CharacteristicsBehaviourInterface : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Behaviour parameters (defaults from the Characteristics behaviour definition).
  // All scales default to 1 (no reduction).
  struct Params
  {
    // Input strength defaults: stronger limbs move faster and are better able to
    // reach and maintain target poses.
    float wholeBodyStrengthScale = 1.0f;
    float armStrengthScale[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f};
    float headStrengthScale[NetworkConstants::networkMaxNumHeads] = {1.0f};
    float legStrengthScale[NetworkConstants::networkMaxNumLegs] = {1.0f, 1.0f};
    float spineStrengthScale[NetworkConstants::networkMaxNumSpines] = {1.0f};

    // Input compensation defaults: high values make the character appear coordinated,
    // low values lead to loose, uncontrolled motion.
    float wholeBodyControlCompensationScale = 1.0f;
    float armControlCompensationScale[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f};
    float headControlCompensationScale[NetworkConstants::networkMaxNumHeads] = {1.0f};
    float legControlCompensationScale[NetworkConstants::networkMaxNumLegs] = {1.0f, 1.0f};
    float spineControlCompensationScale[NetworkConstants::networkMaxNumSpines] = {1.0f};

    // External compliance defaults: high values allow motion caused by external forces
    // to propagate through the rig, low values limit movement to the affected part.
    float wholeBodyExternalComplianceScale = 1.0f;
    float armExternalComplianceScale[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f};
    float headExternalComplianceScale[NetworkConstants::networkMaxNumHeads] = {1.0f};
    float legExternalComplianceScale[NetworkConstants::networkMaxNumLegs] = {1.0f, 1.0f};
    float spineExternalComplianceScale[NetworkConstants::networkMaxNumSpines] = {1.0f};

    // Input damping defaults.
    float wholeBodyDampingRatioScale = 1.0f;
    float armDampingRatioScale[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f};
    float headDampingRatioScale[NetworkConstants::networkMaxNumHeads] = {1.0f};
    float legDampingRatioScale[NetworkConstants::networkMaxNumLegs] = {1.0f, 1.0f};
    float spineDampingRatioScale[NetworkConstants::networkMaxNumSpines] = {1.0f};

    // Soft limits stiffness scale defaults: lowering below 1 reduces the effect of the
    // soft limits when the limb is being weakly controlled.
    float wholeBodySoftLimitStiffnessScale = 1.0f;
    float armSoftLimitStiffnessScale[NetworkConstants::networkMaxNumArms] = {1.0f, 1.0f};
    float headSoftLimitStiffnessScale[NetworkConstants::networkMaxNumHeads] = {1.0f};
    float legSoftLimitStiffnessScale[NetworkConstants::networkMaxNumLegs] = {1.0f, 1.0f};
    float spineSoftLimitStiffnessScale[NetworkConstants::networkMaxNumSpines] = {1.0f};
  };

  CharacteristicsBehaviourInterface(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "CharacteristicsBehaviourInterface"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
  };

  struct Outputs
  {
    float wholeBodyStrengthReduction = 0.0f;
    float armStrengthReduction[NetworkConstants::networkMaxNumArms] = {};
    float headStrengthReduction[NetworkConstants::networkMaxNumHeads] = {};
    float legStrengthReduction[NetworkConstants::networkMaxNumLegs] = {};
    float spineStrengthReduction[NetworkConstants::networkMaxNumSpines] = {};

    float wholeBodyControlCompensationReduction = 0.0f;
    float armControlCompensationReduction[NetworkConstants::networkMaxNumArms] = {};
    float headControlCompensationReduction[NetworkConstants::networkMaxNumHeads] = {};
    float legControlCompensationReduction[NetworkConstants::networkMaxNumLegs] = {};
    float spineControlCompensationReduction[NetworkConstants::networkMaxNumSpines] = {};

    float wholeBodyExternalComplianceReduction = 0.0f;
    float armExternalComplianceReduction[NetworkConstants::networkMaxNumArms] = {};
    float headExternalComplianceReduction[NetworkConstants::networkMaxNumHeads] = {};
    float legExternalComplianceReduction[NetworkConstants::networkMaxNumLegs] = {};
    float spineExternalComplianceReduction[NetworkConstants::networkMaxNumSpines] = {};

    float wholeBodyDampingRatioReduction = 0.0f;
    float armDampingRatioReduction[NetworkConstants::networkMaxNumArms] = {};
    float headDampingRatioReduction[NetworkConstants::networkMaxNumHeads] = {};
    float legDampingRatioReduction[NetworkConstants::networkMaxNumLegs] = {};
    float spineDampingRatioReduction[NetworkConstants::networkMaxNumSpines] = {};

    float wholeBodySoftLimitStiffnessReduction = 0.0f;
    float armSoftLimitStiffnessReduction[NetworkConstants::networkMaxNumArms] = {};
    float headSoftLimitStiffnessReduction[NetworkConstants::networkMaxNumHeads] = {};
    float legSoftLimitStiffnessReduction[NetworkConstants::networkMaxNumLegs] = {};
    float spineSoftLimitStiffnessReduction[NetworkConstants::networkMaxNumSpines] = {};
  };

  Params params;
  Data data;
  Outputs out;

  MyNetwork* m_owner;
};

} // namespace eph
