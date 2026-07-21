// BraceChooser module implementation (ported from BraceChooserImpl.cpp).

#include "epinephrine/behaviours/BraceChooser.h"

#include "epinephrine/behaviours/MyNetwork.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void BraceChooser::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* BraceChooser::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void BraceChooser::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  const BraceState* states = feedIn.braceStates;
  const int32_t numStates = feedIn.numBraceStates;

  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumLegs; ++i)
  {
    out.shouldBrace[i] = false;
  }
  if (numStates == 0)
    return;

  // The expected motion of the body (without the limbs) - we want to minimise this.
  Vector3 bodyError{Vector3::InitZero};
  float limbMass = 0.0f;
  for (int32_t i = 0; i < numStates; ++i)
  {
    bodyError += states[i].error * states[i].mass;
    limbMass += states[i].mass;
  }
  float bodyErrorMagnitude = bodyError.magnitude();
  bodyErrorMagnitude /= maximum(m_owner->data.totalMass - limbMass, 1e-5f);

  float highestEfficiency = -1.0f;
  float efficiencies[NetworkConstants::networkMaxNumLegs];
  for (int32_t i = 0; i < numStates; ++i)
  {
    // A large body motion compared to the required limb motion gives a stark advantage to that
    // one leg; conversely a small body motion favours even efficiency (bracing with all legs).
    efficiencies[i] = 1.0f + bodyErrorMagnitude / maximum(states[i].error.magnitude(), 1e-5f);
    if (efficiencies[i] > highestEfficiency)
      highestEfficiency = efficiencies[i];
  }

  const float singularFoot = 0.4f; // 0 = always use all feet to brace, 1 = only the closest foot
  for (int32_t i = 0; i < numStates; ++i)
  {
    out.shouldBrace[i] = efficiencies[i] >= highestEfficiency * singularFoot;
  }
}

} // namespace eph
