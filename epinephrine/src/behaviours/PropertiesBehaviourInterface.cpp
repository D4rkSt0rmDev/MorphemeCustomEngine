// PropertiesBehaviourInterface module implementation (ported from
// PropertiesBehaviourInterfaceImpl.cpp). The properties are owned by the
// module (Params struct) instead of being read from runtime control params.
// The joint projection part is forwarded to the outputs instead of being
// applied to a Morpheme physics rig (not ported).

#include "epinephrine/behaviours/PropertiesBehaviourInterface.h"

#include "epinephrine/behaviours/MyNetwork.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void PropertiesBehaviourInterface::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* PropertiesBehaviourInterface::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void PropertiesBehaviourInterface::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  m_owner->data.collidingSupportTime = SCALE_TIME(params.collidingSupportTime);
  m_owner->data.cosMaxSlopeForGround = cosf(degreesToRadians(params.maxSlopeForGround));
  m_owner->data.awarenessPredictionTime = SCALE_TIME(params.awarenessPredictionTime);

  // For the physics properties, forward them on the outputs for the application to
  // apply to its physics rig (the reference requests them on the Morpheme physics rig).
  out = Outputs();
  if (params.enableJointProjection)
  {
    out.jointProjectionRequested = true;
    out.jointProjectionIterations = params.jointProjectionIterations;
    out.jointProjectionLinearTolerance = params.jointProjectionLinearTolerance;
    out.jointProjectionAngularTolerance = params.jointProjectionAngularTolerance;
  }
}

} // namespace eph
