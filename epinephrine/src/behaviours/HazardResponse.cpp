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
  out.dodgeHazardImportance = 0.0f;
  out.instabilityPreparationImportance = 0.0f;
  out.avoidTargetImportance = 0.0f;

  // If the danger is high enough for a full shield, brace/dodge/avoid are all suppressed to
  // avoid some blendings in rotation requests for the spine (reference: notOnlyShield). The
  // shield decision lives in ShieldManagement in this port and runs after this module, so this
  // reads its last-frame decision.
  const bool notOnlyShield = m_owner->m_shieldManagement.data.directionToHazardImportance < 1.0f;

  const Hazard& hazard = feedIn.hazard;
  const float hazardDanger = feedIn.hazardImportance;
  if (hazardDanger != 0.0f && notOnlyShield)
  {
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

    // Package the hazard for the head dodge modules (reference: HazardResponseImpl).
    if (in.headDodgeWeight > 0.0f)
    {
      DodgeHazard dodgeHazard;
      dodgeHazard.position = hazard.impactPosition;
      dodgeHazard.velocity = objectVel;
      dodgeHazard.radius = hazard.protectPath.radius * 0.5f * in.headDodgeWeight;
      dodgeHazard.dodgeableAmount = hazard.isDodgeable ? 1.0f : 0.0f;
      dodgeHazard.rampDownDurationScale = SCALE_TIME(0.5f);
      out.dodgeHazard = dodgeHazard;
      out.dodgeHazardImportance = 1.0f;
    }

    // Lowering the stance before an impact is a strategy for preparing for it; base the amount
    // on how fast the hazard is approaching, and the importance on how urgent it is.
    const Vector3 toHazard = vNormalise(hazard.impactPosition - hazard.protectPath.position);
    const Vector3 relVelocity = hazard.protectPath.velocity - state.getVelocityAtPoint(hazard.impactPosition);
    const float relVel = relVelocity.dot(toHazard);
    const float incomingVelocity = maximum(0.0f, relVel);

    const float crouchPrepareTime = SCALE_TIME(0.4f);
    out.instabilityPreparation = incomingVelocity;
    out.instabilityPreparationImportance = crouchPrepareTime / (crouchPrepareTime + timeToImpact);
  }

  // If not shielding, respond to passive hazards (things close by which could pose a hazard in
  // future): avoid them with the head (reference also outputs an arm placement target here -
  // the Placement behaviour is not ported).
  if (notOnlyShield && in.headAvoidWeight > 0.0f)
  {
    out.avoidTarget = feedIn.possibleFutureHazard;
    out.avoidTargetImportance = feedIn.possibleFutureHazardImportance * in.headAvoidWeight;
  }
}

} // namespace eph
