// HazardManagement module implementation (ported, in simplified form, from
// HazardManagementImpl.cpp).

#include "epinephrine/behaviours/HazardManagement.h"

#include "epinephrine/behaviours/MyNetwork.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void HazardManagement::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
  m_chestImpactPredictor.create(this, childIndex);
  m_hazardResponse.create(this, childIndex);
  m_braceChooser.create(owner, childIndex);
  m_freeFallManagement.create(this, childIndex);
  m_shieldManagement.create(this, childIndex);
}

//----------------------------------------------------------------------------------------------------------------------
const Module* HazardManagement::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
Module* HazardManagement::getChild(int32_t index) const
{
  EPH_ASSERT(index >= 0 && index < 5);
  switch (index)
  {
  case 0: return (Module*)&m_chestImpactPredictor;
  case 1: return (Module*)&m_hazardResponse;
  case 2: return (Module*)&m_braceChooser;
  case 3: return (Module*)&m_freeFallManagement;
  default: return (Module*)&m_shieldManagement;
  }
}

//----------------------------------------------------------------------------------------------------------------------
const char* HazardManagement::getChildName(int32_t index) const
{
  EPH_ASSERT(index >= 0 && index < 5);
  static const char* names[5] =
    { "chestImpactPredictor", "hazardResponse", "braceChooser", "freeFallManagement", "shieldManagement" };
  return names[index];
}

//----------------------------------------------------------------------------------------------------------------------
void HazardManagement::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  m_chestImpactPredictor.in.protectParameters = params.protectParameters;
  m_chestImpactPredictor.in.protectParametersImportance = 1.0f;
  m_chestImpactPredictor.in.probeRadius = params.probeRadius;
  m_chestImpactPredictor.in.probeRadiusImportance = params.probeRadius > 0.0f ? 1.0f : 0.0f;
  m_chestImpactPredictor.update(timeStep, pDebugDrawInst);

  // in.hazard / hazardImportance = chestImpactPredictor.feedOut.hazard / hazardImportance (from
  // last frame's feedback pass, same one-frame dataflow lag as the rest of the network)
  m_hazardResponse.feedIn.hazard = m_chestImpactPredictor.feedOut.hazard;
  m_hazardResponse.feedIn.hazardImportance = m_chestImpactPredictor.feedOut.hazardImportance;
  // feedIn.possibleFutureHazard = chestImpactPredictor.feedOut.possibleFutureHazard (same lag)
  m_hazardResponse.feedIn.possibleFutureHazard = m_chestImpactPredictor.feedOut.possibleFutureHazard;
  m_hazardResponse.feedIn.possibleFutureHazardImportance =
    m_chestImpactPredictor.feedOut.possibleFutureHazardImportance;
  m_hazardResponse.in.braceWeight = params.braceWeight;
  m_hazardResponse.update(timeStep, pDebugDrawInst);

  // feedIn.braceStates = legs[*].brace.feedOut.braceState (from last frame's feedback pass)
  for (uint32_t i = 0; i < m_owner->data.numLegs; ++i)
  {
    m_braceChooser.feedIn.braceStates[i] = m_owner->legs[i].m_brace.feedOut.braceState;
  }
  m_braceChooser.feedIn.numBraceStates = (int32_t)m_owner->data.numLegs;
  m_braceChooser.update(timeStep, pDebugDrawInst);

  // feedIn.supportAmount: the reference feeds this straight from bodyFrame.feedOut.supportAmount
  // (= bodyBalance.feedOut.balanceAmount), which is a postural-control metric ("is the balance
  // controller holding an upright pose") rather than a direct ground-contact measurement - a
  // controlled torso can stay "balanced" for a whole ballistic arc since joint drives don't need
  // ground reaction to hold an upright orientation. FreeFall specifically needs to know whether the
  // feet are actually near the ground, so it additionally requires the (real, decaying) average
  // per-leg ground-contact amount to be low too.
  float avgLegOnGround = 0.0f;
  for (uint32_t i = 0; i < m_owner->data.numLegs; ++i)
  {
    avgLegOnGround += m_owner->legs[i].feedOut.endOnGroundAmount;
  }
  if (m_owner->data.numLegs > 0)
  {
    avgLegOnGround /= (float)m_owner->data.numLegs;
  }
  m_freeFallManagement.feedIn.supportAmount = minimum(m_owner->bodyFrame.feedOut.supportAmount, avgLegOnGround);
  m_freeFallManagement.feedIn.isInContact = m_owner->bodyFrame.feedIn.isInContact;
  // feedIn.chestHazard / chestHazardImportance = chestImpactPredictor.feedOut.hazard / hazardImportance
  m_freeFallManagement.feedIn.chestHazard = m_chestImpactPredictor.feedOut.hazard;
  m_freeFallManagement.feedIn.chestHazardImportance = m_chestImpactPredictor.feedOut.hazardImportance;
  m_freeFallManagement.update(timeStep, pDebugDrawInst);

  // feedIn.hazard / hazardImportance / hazardsNotBraceable = chestImpactPredictor.feedOut.*
  // (same one-frame dataflow lag as hazardResponse above). in.shieldParameters /
  // directionToHazard / smoothReturnTP / turnAwayScale are wired by MyNetwork from the shield
  // behaviour interfaces before this update runs.
  m_shieldManagement.feedIn.hazard = m_chestImpactPredictor.feedOut.hazard;
  m_shieldManagement.feedIn.hazardImportance = m_chestImpactPredictor.feedOut.hazardImportance;
  m_shieldManagement.feedIn.hazardsNotBraceable = m_chestImpactPredictor.feedOut.hazardsNotBraceable;
  // feedIn.supportAmount = owner.bodyFrame.feedOut.supportAmount
  m_shieldManagement.feedIn.supportAmount = m_owner->bodyFrame.feedOut.supportAmount;
  // feedIn.supportTM = owner.bodyFrame.bodyBalance.feedOut.supportTM
  m_shieldManagement.feedIn.supportTM = m_owner->bodyFrame.m_bodyBalance.feedOut.supportTM;
  m_shieldManagement.feedIn.supportTMImportance = m_owner->bodyFrame.m_bodyBalance.feedOut.supportTMImportance;
  m_shieldManagement.update(timeStep, pDebugDrawInst);
}

//----------------------------------------------------------------------------------------------------------------------
void HazardManagement::feedback(float timeStep, DebugInterface* pDebugDrawInst)
{
  // feedIn.chestState / supportAmount = owner.bodyFrame.feedOut.chestState / supportAmount
  m_chestImpactPredictor.feedIn.chestState = m_owner->bodyFrame.feedOut.chestState;
  m_chestImpactPredictor.feedIn.supportAmount = m_owner->bodyFrame.feedOut.supportAmount;
  // feedIn.leanVector = owner.bodyFrame.feedOut.leanVector
  m_chestImpactPredictor.feedIn.leanVector = m_owner->bodyFrame.feedOut.leanVector;
  m_chestImpactPredictor.feedIn.leanVectorImportance = m_owner->bodyFrame.feedOut.leanVectorImportance;
  // feedIn.supportTM = owner.bodyFrame.bodyBalance.feedOut.supportTM
  m_chestImpactPredictor.feedIn.supportTM = m_owner->bodyFrame.m_bodyBalance.feedOut.supportTM;
  m_chestImpactPredictor.feedIn.supportTMImportance = m_owner->bodyFrame.m_bodyBalance.feedOut.supportTMImportance;
  // feedIn.potentialEnvironmentHazards: set by the engine each frame (scene query)
  m_chestImpactPredictor.feedIn.potentialEnvironmentHazards = data.potentialEnvironmentHazards;

  m_chestImpactPredictor.feedback(timeStep, pDebugDrawInst);

  m_shieldManagement.feedback(timeStep, pDebugDrawInst);
}

} // namespace eph
