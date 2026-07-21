// PositionCore module implementation (ported from PositionCoreImpl.cpp).

#include "epinephrine/behaviours/PositionCore.h"

#include "epinephrine/behaviours/BodySection.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void PositionCore::create(BodySection* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* PositionCore::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void PositionCore::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  out.translationRequest = feedIn.oneWayTranslationRequest;
  out.translationRequestImportance = feedIn.oneWayTranslationRequestImportance;

  // choosing how to stream requests down based on which is supporting, e.g. if legs are supporting
  // then upper body needn't use the arms to fulfil a request
  float useInternal =
    maximum(m_owner->feedIn.controlledAmount, 1.0f - m_owner->feedIn.externallyControlledAmount);
  float useExternal =
    maximum(m_owner->feedIn.externallyControlledAmount, 1.0f - m_owner->feedIn.controlledAmount);
  out.translationUnsupportedRequest = in.translationRequest;
  out.translationUnsupportedRequestImportance = in.translationRequestImportance * useInternal;
  out.oneWayTranslationRequest = in.translationRequest;
  out.oneWayTranslationRequestImportance = in.translationRequestImportance * useExternal;
}

//----------------------------------------------------------------------------------------------------------------------
void PositionCore::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  feedOut.translationRequest = feedIn.oneWayTranslationRequest;
  feedOut.translationRequestImportance = feedIn.oneWayTranslationRequestImportance;
}

} // namespace eph
