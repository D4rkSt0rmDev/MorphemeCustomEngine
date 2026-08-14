// HeadAvoidBehaviourInterface module implementation (ported from
// HeadAvoidBehaviourInterfaceImpl.cpp).

#include "epinephrine/behaviours/HeadAvoidBehaviourInterface.h"

#include "epinephrine/behaviours/MyNetwork.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void HeadAvoidBehaviourInterface::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* HeadAvoidBehaviourInterface::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void HeadAvoidBehaviourInterface::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  // In the reference this output only exists while the game runs a HeadAvoid behaviour node;
  // here the interface always runs, so require a nonzero plane normal (the default params have
  // a zero normal, which would otherwise produce a NaN avoid plane).
  out.avoidTargetImportance = 0.0f;
  out.avoidRadiusImportance = 0.0f;
  if (params.avoidPlaneNormal.magnitudeSquared() < 1e-12f || params.weight <= 0.0f)
    return;

  SpatialTarget target;
  target.position = params.avoidPlanePosition;
  target.normal = params.avoidPlaneNormal;
  target.normal.fastNormalise();
  out.avoidTarget = target;
  out.avoidTargetImportance = params.weight;
  // the safe distance is authored in metres for the standard character, so scale it for this one
  out.avoidRadius = SCALE_DIST(params.avoidSafeDistance);
  out.avoidRadiusImportance = 1.0f;
  out.twoSidedTarget = params.twoSidedPlane;
}

} // namespace eph
