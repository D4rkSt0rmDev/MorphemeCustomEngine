// LegStandingSupport module implementation (ported from LegStandingSupportImpl.cpp).

#include "epinephrine/behaviours/LegStandingSupport.h"

#include "epinephrine/behaviours/Leg.h"
#include "epinephrine/behaviours/MyNetwork.h"

// some globals that may get accessed during testing/tuning
float eph::g_supportForceMultipler = 1.0f;
float eph::g_supportImplicitStiffness = 0.75f;

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void LegStandingSupport::create(Leg* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* LegStandingSupport::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void LegStandingSupport::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  // Outputs are recomputed every frame.
  out.controlImportance = 0.0f;
  out.useFullEndJointRangeImportance = 0.0f;

  const ArmAndLegLimbSharedState& legLimbState = m_owner->m_owner->data.legLimbSharedStates[m_owner->data.childIndex];
  updateStandingSupport(*m_owner, in, out, data, legLimbState, pDebugDrawInst);
}

//----------------------------------------------------------------------------------------------------------------------
void LegStandingSupport::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  // Outputs are recomputed every frame.
  feedOut = FeedbackOutputs();

  const ArmAndLegLimbSharedState& legLimbState = m_owner->m_owner->data.legLimbSharedStates[m_owner->data.childIndex];
  float controlAmount = 0;
  feedbackStandingSupport(*m_owner, in, data, legLimbState, feedOut, controlAmount);
  feedOut.pelvisControlAmount = controlAmount; // done this way so we can have a clear name (e.g. chest / pelvis)
}

//----------------------------------------------------------------------------------------------------------------------
void LegStandingSupport::entry()
{
  data.hasFeedbackRun = false;
  data.lostContactWithGround = false;
}

} // namespace eph
