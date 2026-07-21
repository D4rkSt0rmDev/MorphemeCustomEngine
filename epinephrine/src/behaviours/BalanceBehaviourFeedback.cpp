// BalanceBehaviourFeedback module implementation (ported from
// BalanceBehaviourFeedbackImpl.cpp).

#include "epinephrine/behaviours/BalanceBehaviourFeedback.h"

#include "epinephrine/behaviours/BalanceBehaviourInterface.h"
#include "epinephrine/behaviours/MyNetwork.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void BalanceBehaviourFeedback::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* BalanceBehaviourFeedback::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void BalanceBehaviourFeedback::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  const BalanceBehaviourInterface::Params& params = m_owner->balanceBehaviourInterface.params;

  feedOut.supportWithLegs = params.enableStand;
  feedOut.supportWithArms = params.supportWithArms && params.enableStand;
}

} // namespace eph
