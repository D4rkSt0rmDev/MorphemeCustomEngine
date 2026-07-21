// HazardResponse module implementation (ported, in simplified form, from
// HazardResponseImpl.cpp - see HazardResponse.h for the scope-reduction
// notes).

#include "epinephrine/behaviours/HazardResponse.h"

#include "epinephrine/behaviours/HazardManagement.h"
#include "epinephrine/behaviours/MyNetwork.h"

#define SCALING_SOURCE m_owner->m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void HazardResponse::create(HazardManagement* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* HazardResponse::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void HazardResponse::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  out.braceHazardImportance = 0.0f;
  out.instabilityPreparationImportance = 0.0f;

  const Hazard& hazard = feedIn.hazard;
  const float hazardDanger = feedIn.hazardImportance;
  if (hazardDanger == 0.0f)
    return;

  const Environment::State& state = hazard.object.state;
  const float timeToImpact = hazard.impactTime;
  const Vector3 objectVel = state.getVelocityAtPoint(hazard.impactPosition);

  if (in.braceWeight > 0.0f)
  {
    BraceHazard braceHazard;
    braceHazard.normal = hazard.contactNormal;
    braceHazard.position = hazard.impactPosition;
    braceHazard.velocity = objectVel;
    braceHazard.patch = hazard.object;
    out.braceHazard = braceHazard;
    out.braceHazardImportance = in.braceWeight;
  }

  // Lowering the stance before an impact is a strategy for preparing for it; base the amount on
  // how fast the hazard is approaching, and the importance on how urgent it is.
  const Vector3 toHazard = vNormalise(hazard.impactPosition - hazard.protectPath.position);
  const Vector3 relVelocity = hazard.protectPath.velocity - state.getVelocityAtPoint(hazard.impactPosition);
  const float relVel = relVelocity.dot(toHazard);
  const float incomingVelocity = maximum(0.0f, relVel);

  const float crouchPrepareTime = SCALE_TIME(0.4f);
  out.instabilityPreparation = incomingVelocity;
  out.instabilityPreparationImportance = crouchPrepareTime / (crouchPrepareTime + timeToImpact);
}

} // namespace eph
