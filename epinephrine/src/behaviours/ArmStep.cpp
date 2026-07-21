// ArmStep module implementation (ported from ArmStepImpl.cpp).

#include "epinephrine/behaviours/ArmStep.h"

#include "epinephrine/behaviours/Arm.h"
#include "epinephrine/behaviours/MyNetwork.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void ArmStep::create(Arm* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* ArmStep::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void ArmStep::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  // Outputs are recomputed every frame.
  out.controlImportance = 0.0f;
  out.useFullEndJointRangeImportance = 0.0f;

  updateStep(*m_owner, in, out, data, timeStep, stepTypeArm, pDebugDrawInst);
}

//----------------------------------------------------------------------------------------------------------------------
void ArmStep::feedback(float timeStep, DebugInterface* pDebugDrawInst)
{
  // Outputs are recomputed every frame.
  feedOut = StepFeedbackOutputs();

  const Vector3& avgHandPosition = m_owner->m_owner->data.bodyLimbSharedState.m_averageOfHandsTM.translation();
  feedbackStep(*m_owner, in, feedOut, data, avgHandPosition, timeStep, stepTypeArm, pDebugDrawInst);
}

//----------------------------------------------------------------------------------------------------------------------
void ArmStep::entry()
{
  data.stepLength = m_owner->data.dimensionalScaling.scaleDist(1.0f);
  data.isStepping = false;
  data.isDoingRecoveryStep = false;
  // NOTE: the reference indexes the shared states with the module's own child index; here we use the
  // owning arm's child index, which is the correct index into the arm shared state array.
  data.stepTargetPos = m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex].m_endTM.translation();
  data.recoveryStepTarget.identity();
  data.recoveryStepTarget.identity();
}

} // namespace eph
