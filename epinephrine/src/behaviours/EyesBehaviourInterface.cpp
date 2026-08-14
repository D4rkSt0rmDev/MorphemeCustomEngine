// EyesBehaviourInterface module implementation (ported from
// EyesBehaviourInterfaceImpl.cpp). Feedback-only module: it forwards the head
// eyes outputs to the application (the reference sets output control params).

#include "epinephrine/behaviours/EyesBehaviourInterface.h"

#include "epinephrine/behaviours/MyNetwork.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void EyesBehaviourInterface::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* EyesBehaviourInterface::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void EyesBehaviourInterface::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  feedOut.lookDirection = feedIn.focalDirection;
  feedOut.focalCentre = feedIn.focalCentre;
  feedOut.focalRadius = feedIn.focalRadius;
}

} // namespace eph
