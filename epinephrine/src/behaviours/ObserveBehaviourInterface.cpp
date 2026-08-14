// ObserveBehaviourInterface module implementation (ported from
// ObserveBehaviourInterfaceImpl.cpp). The behaviour parameters are owned by
// the module (Params struct) instead of being read from a runtime behaviour
// node.

#include "epinephrine/behaviours/ObserveBehaviourInterface.h"

#include "epinephrine/behaviours/MyNetwork.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void ObserveBehaviourInterface::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* ObserveBehaviourInterface::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void ObserveBehaviourInterface::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  // There are two looks here, the first is simply to look at objects that are moving quite fast,
  // the second is to focus on the part of an object that is on a collision course with you
  // how do we pick which one to do? Well the 2nd always overwrites the first, so we just output them in order
  data.findObject.speedSquaredCoefficient = 1.0f / sqr(SCALE_VEL(params.minSpeed));
  data.findObject.accelerationSquaredCoefficient = 1.0f / sqr(SCALE_ACCEL(params.minAcceleration));
  data.findObject.distanceSquaredCoefficient = 1.0f / sqr(SCALE_DIST(params.maxDistance));
  data.findObject.maxAverageSize = SCALE_DIST(params.maxSize);
  data.findObject.minMass = SCALE_MASS(params.minMass);
  data.findObject.charactersPosition = m_owner->data.bodyLimbSharedState.m_dynamicState.getPosition();
  data.findObject.charactersVelocity = m_owner->data.bodyLimbSharedState.m_dynamicState.getVelocity();
  data.findObject.shapeAdvantage = params.winnersAdvantage;
  data.findObject.interestReductionRate = SCALE_FREQUENCY(params.interestReductionRate);

  // now set look target for seen object
  const Environment::State& foundObject = feedIn.foundObject;
  float metric = feedIn.foundObjectMetric;
  out.focalCentreImportance = 0.0f;
  if (metric > 1.0f)
  {
    data.findObject.focusShapeID = foundObject.shapeID;
    TargetRequest lookRequest(foundObject.position, SCALING_SOURCE);
    lookRequest.passOnAmount = 0.25f;
    out.focalCentre = lookRequest;
    out.focalCentreImportance = params.observeWeight;
  }
  else
  {
    data.findObject.focusShapeID = -1;
  }
  out.findObject = data.findObject;
}

//----------------------------------------------------------------------------------------------------------------------
void ObserveBehaviourInterface::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  feedOut.observedWeight = feedIn.foundObjectMetric;
}

} // namespace eph
