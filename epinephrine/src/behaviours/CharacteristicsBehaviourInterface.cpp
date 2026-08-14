// CharacteristicsBehaviourInterface module implementation (ported from
// CharacteristicsBehaviourInterfaceImpl.cpp). The scales are owned by the
// module (Params struct) instead of being read from runtime control params.

#include "epinephrine/behaviours/CharacteristicsBehaviourInterface.h"

#include "epinephrine/behaviours/MyNetwork.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void CharacteristicsBehaviourInterface::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* CharacteristicsBehaviourInterface::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void CharacteristicsBehaviourInterface::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  out.wholeBodyStrengthReduction = 1.0f - maximum(0.0f, params.wholeBodyStrengthScale);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumArms; ++i)
    out.armStrengthReduction[i] = 1.0f - maximum(0.0f, params.armStrengthScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumHeads; ++i)
    out.headStrengthReduction[i] = 1.0f - maximum(0.0f, params.headStrengthScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
    out.legStrengthReduction[i] = 1.0f - maximum(0.0f, params.legStrengthScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumSpines; ++i)
    out.spineStrengthReduction[i] = 1.0f - maximum(0.0f, params.spineStrengthScale[i]);

  out.wholeBodyControlCompensationReduction = 1.0f - maximum(0.0f, params.wholeBodyControlCompensationScale);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumArms; ++i)
    out.armControlCompensationReduction[i] = 1.0f - maximum(0.0f, params.armControlCompensationScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumHeads; ++i)
    out.headControlCompensationReduction[i] = 1.0f - maximum(0.0f, params.headControlCompensationScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
    out.legControlCompensationReduction[i] = 1.0f - maximum(0.0f, params.legControlCompensationScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumSpines; ++i)
    out.spineControlCompensationReduction[i] = 1.0f - maximum(0.0f, params.spineControlCompensationScale[i]);

  out.wholeBodyExternalComplianceReduction = 1.0f - maximum(0.0f, params.wholeBodyExternalComplianceScale);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumArms; ++i)
    out.armExternalComplianceReduction[i] = 1.0f - maximum(0.0f, params.armExternalComplianceScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumHeads; ++i)
    out.headExternalComplianceReduction[i] = 1.0f - maximum(0.0f, params.headExternalComplianceScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
    out.legExternalComplianceReduction[i] = 1.0f - maximum(0.0f, params.legExternalComplianceScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumSpines; ++i)
    out.spineExternalComplianceReduction[i] = 1.0f - maximum(0.0f, params.spineExternalComplianceScale[i]);

  out.wholeBodyDampingRatioReduction = 1.0f - maximum(0.0f, params.wholeBodyDampingRatioScale);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumArms; ++i)
    out.armDampingRatioReduction[i] = 1.0f - maximum(0.0f, params.armDampingRatioScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumHeads; ++i)
    out.headDampingRatioReduction[i] = 1.0f - maximum(0.0f, params.headDampingRatioScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
    out.legDampingRatioReduction[i] = 1.0f - maximum(0.0f, params.legDampingRatioScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumSpines; ++i)
    out.spineDampingRatioReduction[i] = 1.0f - maximum(0.0f, params.spineDampingRatioScale[i]);

  out.wholeBodySoftLimitStiffnessReduction = 1.0f - maximum(0.0f, params.wholeBodySoftLimitStiffnessScale);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumArms; ++i)
    out.armSoftLimitStiffnessReduction[i] = 1.0f - maximum(0.0f, params.armSoftLimitStiffnessScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumHeads; ++i)
    out.headSoftLimitStiffnessReduction[i] = 1.0f - maximum(0.0f, params.headSoftLimitStiffnessScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
    out.legSoftLimitStiffnessReduction[i] = 1.0f - maximum(0.0f, params.legSoftLimitStiffnessScale[i]);
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumSpines; ++i)
    out.spineSoftLimitStiffnessReduction[i] = 1.0f - maximum(0.0f, params.spineSoftLimitStiffnessScale[i]);
}

} // namespace eph
