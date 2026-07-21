// BodyFrame module implementation (ported from BodyFrameImpl.cpp).

#include "epinephrine/behaviours/BodyFrame.h"

#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void BodyFrame::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
  m_supportPolygon.create(this, -1);
  m_sittingSupportPolygon.create(this, -1);
  m_bodyBalance.create(this, -1);
  m_balanceAssistant.create(this, -1);
}

//----------------------------------------------------------------------------------------------------------------------
Module* BodyFrame::getChild(int32_t index) const
{
  EPH_ASSERT(index >= 0 && index < 4);
  switch (index)
  {
  case 0: return (Module*)&m_supportPolygon;
  case 1: return (Module*)&m_sittingSupportPolygon;
  case 2: return (Module*)&m_bodyBalance;
  default: return (Module*)&m_balanceAssistant;
  }
}

//----------------------------------------------------------------------------------------------------------------------
const char* BodyFrame::getChildName(int32_t index) const
{
  static const char* names[4] = { "supportPolygon", "sittingSupportPolygon", "bodyBalance", "balanceAssistant" };
  EPH_ASSERT(index >= 0 && index < 4);
  return names[index];
}

//----------------------------------------------------------------------------------------------------------------------
void BodyFrame::feedback(float timeStep, DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  // read com data
  Vector3 lastVel = data.chestState.velocity;
  data.chestState.velocity = feedIn.chestState.velocity;
  data.chestState.position = feedIn.averageShoulders;
  // calculate a smooth acceleration for the chest
  Vector3 newAcc = (data.chestState.velocity - lastVel) / timeStep;
  m_owner->rampDownLargeAccelerations(newAcc);
  data.chestState.acceleration = m_owner->smoothAcceleration(data.chestState.acceleration, newAcc, timeStep);
  // calculate a smoothed acceleration squared (this cannot be retrieved from the smoothed acceleration)
  float newAccSqr = newAcc.magnitudeSquared();
  smoothExponential(data.chestState.accSqr, timeStep, newAccSqr, SCALE_TIME(0.5f));

  // we want to use the mass of the upper body here, which is the mass of the whole body minus the legs
  data.chestState.mass = m_owner->data.bodyLimbSharedState.m_dynamicState.mass;
  for (unsigned i = 0; i < m_owner->data.numLegs; ++i)
  {
    data.chestState.mass -= m_owner->data.legLimbSharedStates[i].m_dynamicState.mass;
  }

  feedOut.chestState = data.chestState;

  // just change a couple of the attributes for the centre of mass bodyState
  BodyState COMstate;
  COMstate.position = m_owner->data.bodyLimbSharedState.m_dynamicState.getPosition();
  COMstate.velocity = m_owner->data.bodyLimbSharedState.m_dynamicState.getVelocity();
  COMstate.mass = m_owner->data.bodyLimbSharedState.m_dynamicState.mass;
  // we currently don't need to calculate an acceleration for the COM so leave this as 0
  COMstate.acceleration.setToZero();
  COMstate.accSqr = 0.0f;
  feedOut.centreOfMassBodyState = COMstate;

  // feedOut.supportAmount = maxFloatValue(bodyBalance.feedOut.balanceAmount,
  //   sittingBodyBalance.feedOut.sitAmount [not ported], feedIn.externalSpineSupportAmount)
  feedOut.supportAmount = maximum(m_bodyBalance.feedOut.balanceAmount, feedIn.externalSpineSupportAmount);

  feedOut.externalSpineSupportAmount = feedIn.externalSpineSupportAmount;

  // feedOut.impendingInstability = in.instabilityPreparation
  feedOut.impendingInstability = in.instabilityPreparation;
  feedOut.impendingInstabilityImportance = in.instabilityPreparationImportance;

  // out.pelvisRotationRequest = bodyBalance.out.pelvisRotationRequest (direct)
  out.pelvisRotationRequest = m_bodyBalance.out.pelvisRotationRequest;
  out.pelvisRotationRequestImportance = m_bodyBalance.out.pelvisRotationRequestImportance;

  // feedOut.leanVector = winnerTakesAll(supportPolygon.out.offsetFromPolygon,
  //   sittingBodyBalance.feedOut.leanVector [not ported])
  if (m_supportPolygon.out.offsetFromPolygonImportance > 0.0f)
  {
    feedOut.leanVector = m_supportPolygon.out.offsetFromPolygon;
    feedOut.leanVectorImportance = m_supportPolygon.out.offsetFromPolygonImportance;
  }
  else
  {
    feedOut.leanVectorImportance = 0.0f;
  }
}


//----------------------------------------------------------------------------------------------------------------------
const Module* BodyFrame::getOwner() const
{
  return m_owner;
}

} // namespace eph
