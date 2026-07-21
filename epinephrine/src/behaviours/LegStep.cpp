// LegStep module implementation (ported from LegStepImpl.cpp).

#include "epinephrine/behaviours/LegStep.h"

#include "epinephrine/behaviours/Leg.h"
#include "epinephrine/behaviours/MyNetwork.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void LegStep::create(Leg* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* LegStep::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void LegStep::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  // Outputs are recomputed every frame.
  out.controlImportance = 0.0f;
  out.useFullEndJointRangeImportance = 0.0f;

  updateStep(*m_owner, in, out, data, timeStep, stepTypeLeg, pDebugDrawInst);
}

//----------------------------------------------------------------------------------------------------------------------
void LegStep::feedback(float timeStep, DebugInterface* pDebugDrawInst)
{
  // Outputs are recomputed every frame.
  feedOut = StepFeedbackOutputs();

  const Vector3& avgOfFootPositions = m_owner->m_owner->data.bodyLimbSharedState.m_averageOfFeetTM.translation();
  feedbackStep(*m_owner, in, feedOut, data, avgOfFootPositions, timeStep, stepTypeLeg, pDebugDrawInst);
}

//----------------------------------------------------------------------------------------------------------------------
void LegStep::entry()
{
  data.stepLength = 1.0f; // avoid divide by zero if we step immediately
  data.isStepping = false;
  data.isDoingRecoveryStep = false;
  data.stepTargetPos = m_owner->m_owner->data.legLimbSharedStates[m_owner->data.childIndex].m_endTM.translation();
  data.recoveryStepTarget.identity();
  data.recoveryStepTarget.identity();
}

} // namespace eph
