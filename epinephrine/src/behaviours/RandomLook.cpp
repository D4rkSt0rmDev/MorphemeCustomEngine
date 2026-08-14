// RandomLook module implementation (ported from RandomLookImpl.cpp).

#include "epinephrine/behaviours/RandomLook.h"

#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void RandomLook::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* RandomLook::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void RandomLook::entry()
{
  data.rng.setSeed(m_owner->getAndBumpNetworkRandomSeed());
  data.lookTargetTimer = SCALE_TIME(-1.0f);
  data.lookTarget.setToZero();
  data.lastLookTarget.setToZero();
  data.lastLookTargetRate.setToZero();
  data.needToInitialise = true;
}

//----------------------------------------------------------------------------------------------------------------------
void RandomLook::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  out.lookTargetImportance = 0.0f;

  if (in.randomLookParametersImportance > 0.0f)
  {
    const Params& rlp = in.randomLookParameters;

    LimbTransform uprightTM;
    uprightTM.createFromUpAlignedByForward(
      m_owner->data.up, m_owner->data.spineLimbSharedStates[0].m_rootTM.frontDirection(), feedIn.headPosition);

    // calculate look target
    data.lookTargetTimer -= timeStep;
    if (data.lookTargetTimer < 0.0f)
    {
      // Vary the times so multiple characters don't all synchronise!
      const float timeScale = 0.5f + data.rng.genFloat();
      data.lookTargetTimer = SCALE_TIME(3.0f) * rlp.lookTimescale * timeScale;
      float ry = data.rng.genFloat();
      float rz = data.rng.genFloat();
      ry = ry * 2.0f - 1.0f;
      rz = rz * 2.0f - 1.0f;

      // The head limb locator is always such that x is forwards, so construct a quaternion based on
      // random rotations within the authored ranges and rotate a forwards vector.
      Quat q;
      q.fromEulerXYZ(Vector3(0.0f, ry * rlp.lookRangeSideways, rz * rlp.lookRangeUpDown));
      q = uprightTM.toQuat() * q;
      data.lookTarget = feedIn.headPosition +
        q.rotateVector(Vector3(rlp.lookFocusDistance, 0.0f, 0.0f)) +
        m_owner->data.up * rlp.lookVerticalOffset;

      if (data.needToInitialise)
      {
        data.needToInitialise = false;
        data.lastLookTarget = data.lookTarget;
      }
    }

    // Smooth the transition between look targets.
    SmoothCD(data.lastLookTarget, data.lastLookTargetRate, timeStep, data.lookTarget, rlp.lookTransitionTime);
    TargetRequest lookRequest(data.lastLookTarget, SCALING_SOURCE);
    lookRequest.passOnAmount = rlp.lookWithWholeBody;
    out.lookTarget = lookRequest;
    out.lookTargetImportance = rlp.lookAmount;
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawPoint(data.lastLookTarget, SCALE_DIST(0.5f), Vector3(1.0f, 0.0f, 0.0f));
    }
  }
  else
  {
    data.needToInitialise = true;
  }
}

} // namespace eph
