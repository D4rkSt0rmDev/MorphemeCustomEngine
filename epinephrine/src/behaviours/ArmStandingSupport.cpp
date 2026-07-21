// ArmStandingSupport module implementation (ported from ArmStandingSupportImpl.cpp).

#include "epinephrine/behaviours/ArmStandingSupport.h"

#include "epinephrine/behaviours/Arm.h"
#include "epinephrine/behaviours/MyNetwork.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void ArmStandingSupport::create(Arm* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* ArmStandingSupport::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void ArmStandingSupport::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  // Outputs are recomputed every frame.
  out.controlImportance = 0.0f;
  out.useFullEndJointRangeImportance = 0.0f;

  const ArmAndLegLimbSharedState& armLimbState = m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex];
  updateStandingSupport(*m_owner, in, out, data, armLimbState, pDebugDrawInst);
}

//----------------------------------------------------------------------------------------------------------------------
void ArmStandingSupport::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  // Outputs are recomputed every frame.
  feedOut = FeedbackOutputs();

  const ArmAndLegLimbSharedState& armLimbState = m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex];
  float controlAmount = 0;
  feedbackStandingSupport(*m_owner, in, data, armLimbState, feedOut, controlAmount);
  feedOut.chestControlAmount = controlAmount; // done this way so we can have a clear name (e.g. chest / pelvis)
}

//----------------------------------------------------------------------------------------------------------------------
void ArmStandingSupport::entry()
{
  data.hasFeedbackRun = false;
  data.lostContactWithGround = false;
}

} // namespace eph
