// HeadEyes module implementation (ported from HeadEyesImpl.cpp).

#include "epinephrine/behaviours/HeadEyes.h"

#include "epinephrine/behaviours/Head.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void HeadEyes::create(Head* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* HeadEyes::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void HeadEyes::entry()
{
}

//----------------------------------------------------------------------------------------------------------------------
void HeadEyes::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  out.lookTargetImportance = 0.0f;
  out.focalCentreImportance = 0.0f;
  out.focalRadiusImportance = 0.0f;

  const HeadLimbSharedState& headLimbState = m_owner->m_owner->data.headLimbSharedStates[m_owner->data.childIndex];

  // Here we pass down the focal centre; it becomes what the character is actually looking at, not
  // what he wants to look at - blend on a forwards gaze if specific focus isn't specified.
  const float lookImportance = in.targetImportance;
  // weakly pull the eyes back to their centre of vision
  const float defaultGazeDistance = SCALE_DIST(4.0f);
  if (data.eyeVector.magnitudeSquared() == 0.0f)
  {
    data.eyeVector = headLimbState.m_endTM.frontDirection() * defaultGazeDistance;
  }
  else
  {
    data.eyeVector +=
      (headLimbState.m_endTM.frontDirection() * defaultGazeDistance - data.eyeVector) * 0.1f * (1.0f - lookImportance);
  }

  if (lookImportance != 0.0f)
  {
    const float stiffness = m_owner->data.normalStiffness * 1.5f * in.target.stiffnessScale;
    ProcessRequest process;
    const Vector3 target = in.target.target;
    // Rather than using the input importance we hard code importance of 1. This is because the
    // initial request does not have any accumulated urgency already... the eyes should take 100% of
    // this request. In order to adjust the strength of the look, you should change the target
    // imminence. Low will give a lesser response.
    const float importance = process.processRequest(1.0f, in.target.imminence, stiffness);

    const Vector3 dirToTarget = target - headLimbState.m_endTM.translation();
    data.eyeVector += (dirToTarget - data.eyeVector) * importance;
    const Vector3 lookDir = vNormalise(data.eyeVector);
    const Vector3 lookConeDir = headLimbState.m_reachLimit.getReachConeDir();
    const float dot = lookDir.dot(lookConeDir);
    // the intended look target is out of range, so clamp the centre to this value
    if (dot < cosf(headLimbState.m_reachLimit.m_angle))
    {
      Vector3 perp = vCross(lookConeDir, lookDir);
      const float angle = atan2f(perp.normaliseGetLength(), dot); // should be bigger value than lookConeAngle
      perp *= angle - headLimbState.m_reachLimit.m_angle; // this is the wrong angle, we need one for the eyes
      const Quat rotate(-perp, false);
      data.eyeVector = rotate.rotateVector(data.eyeVector);
    }

    // based on lookOutOfRangeWeight, we decide whether or not to look at targets that are behind
    // the character's head
    if (m_owner->canReachPointTarget(target, data.doingPoint, in.target.lookOutOfRangeWeight))
    {
      out.lookTarget = in.target;
      out.lookTargetImportance = process.importance;
    }
  }
  data.focalCentre = data.eyeVector + headLimbState.m_endTM.translation();
  data.focalRadius = data.eyeVector.magnitude() + SCALE_DIST(1.0f); // extra width as a buffer

  // if your behaviour doesn't need to see then just don't enable headEyes, but if you explicitly
  // want the eyes to be shut (and other behaviours are running), then set the shutEyes bool
  if (!(in.shutEyesImportance > 0.0f && in.shutEyes))
  {
    out.focalCentre = data.focalCentre;
    out.focalCentreImportance = 1.0f;
    out.focalRadius = data.focalRadius;
    out.focalRadiusImportance = 1.0f;
  }
}

//----------------------------------------------------------------------------------------------------------------------
void HeadEyes::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  feedOut.focalCentre = data.focalCentre;
  feedOut.focalCentreImportance = 1.0f;
  feedOut.focalDirection = vNormalise(data.eyeVector);
  feedOut.focalDirectionImportance = 1.0f;
}

} // namespace eph
