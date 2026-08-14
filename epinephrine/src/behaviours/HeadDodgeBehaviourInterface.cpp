// HeadDodgeBehaviourInterface module implementation (ported from
// HeadDodgeBehaviourInterfaceImpl.cpp).

#include "epinephrine/behaviours/HeadDodgeBehaviourInterface.h"

#include "epinephrine/behaviours/MyNetwork.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void HeadDodgeBehaviourInterface::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* HeadDodgeBehaviourInterface::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void HeadDodgeBehaviourInterface::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  // In the reference this output only exists while the game runs a HeadDodge behaviour node;
  // here the interface always runs, so treat a zero-radius hazard (the default params) as "no
  // game-requested dodge" - otherwise the head would dodge a phantom hazard at the origin.
  out.dodgeHazardImportance = 0.0f;
  if (params.hazardRadius <= 0.0f || params.weight <= 0.0f)
    return;

  DodgeHazard dodgeHazard;
  dodgeHazard.position = params.hazardPosition;
  dodgeHazard.velocity = params.hazardVelocity;
  dodgeHazard.radius = params.hazardRadius;
  dodgeHazard.dodgeableAmount = 1.0f; // don't call the behaviour if it isn't dodgeable
  dodgeHazard.rampDownDurationScale = SCALE_TIME(0.5f);
  out.dodgeHazard = dodgeHazard;
  out.dodgeHazardImportance = params.weight;
}

} // namespace eph
