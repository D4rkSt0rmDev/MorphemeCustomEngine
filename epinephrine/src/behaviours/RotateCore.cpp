// RotateCore module implementation (ported from RotateCoreImpl.cpp).

#include "epinephrine/behaviours/RotateCore.h"

#include "epinephrine/behaviours/BodySection.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void RotateCore::create(BodySection* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* RotateCore::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void RotateCore::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  out.rotationRequest = feedIn.oneWayRotationRequest;
  out.rotationRequestImportance = feedIn.oneWayRotationRequestImportance;

  float useInternal =
    maximum(m_owner->feedIn.controlledAmount, 1.0f - m_owner->feedIn.externallyControlledAmount);
  float useExternal =
    maximum(m_owner->feedIn.externallyControlledAmount, 1.0f - m_owner->feedIn.controlledAmount);
  out.rotationUnsupportedRequest = in.rotationRequest;
  out.rotationUnsupportedRequestImportance = in.rotationRequestImportance * useInternal;
  out.oneWayRotationRequest = in.rotationRequest;
  out.oneWayRotationRequestImportance = in.rotationRequestImportance * useExternal;
}

//----------------------------------------------------------------------------------------------------------------------
void RotateCore::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  feedOut.rotationRequest = feedIn.oneWayRotationRequest;
  feedOut.rotationRequestImportance = feedIn.oneWayRotationRequestImportance;
}

} // namespace eph
