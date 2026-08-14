// HeadDodge module implementation (ported from HeadDodgeImpl.cpp).

#include "epinephrine/behaviours/HeadDodge.h"

#include "epinephrine/behaviours/Head.h"
#include "epinephrine/behaviours/LimbSharedState.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

namespace
{

//----------------------------------------------------------------------------------------------------------------------
// When there is no hazard, it is better to ramp down the overall importance.
inline void rampDownDodgeable(float& dodgeable, float timeStep, float period)
{
  dodgeable = clampValue(dodgeable - timeStep / period, 0.0f, 1.0f);
}

} // anonymous namespace

//----------------------------------------------------------------------------------------------------------------------
void HeadDodge::create(Head* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* HeadDodge::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void HeadDodge::entry()
{
}

//----------------------------------------------------------------------------------------------------------------------
void HeadDodge::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  out.controlImportance = 0.0f;

  const HeadLimbSharedState& headLimbState = m_owner->m_owner->data.headLimbSharedStates[m_owner->data.childIndex];

  // Note there are two levels of ramping going on:
  // - if a hazard disappears then data.dodgeable will ramp down over rampDownDurationScale
  // - if a hazard is still there but has become unable to be dodged then data.dodgeable will ramp down over
  //   dodgeableRampPeriod
  // dodgeable is unbounded so if the hazard has been dodgeable for x seconds it will still try and dodge it for
  // the next x seconds. Basically it will dodge for dodgeableRampPeriod + amount of time it has been dodgeable,
  // or rampDownDurationScale if the hazard has gone.
  const float rampPeriod = in.dodgeHazard.rampDownDurationScale;
  // if there is no information on this hazard anymore (it has gone!), then ramp down the dodge based on last
  // known data
  if (in.dodgeHazardImportance == 0.0f)
  {
    rampDownDodgeable(data.dodgeable, timeStep, rampPeriod);
    if (data.dodgeable == 0.0f) // if there has been no hazard for rampDownDurationScale then do nothing
    {
      return;
    }
  }
  else // otherwise update the dodge with the latest hazard data
  {
    const DodgeHazard& hazard = in.dodgeHazard;
    // To prevent the dodge flipping on/off suddenly we ramp up and down the dodgeable value
    const float dodgeableRampPeriod = SCALE_TIME(0.5f);
    const float oldDodgeable = data.dodgeable;
    if (hazard.dodgeableAmount > 0.5f) // if it is dodgeable then react quickly
    {
      // this isn't clamped which means that the longer the hazard is dodgeable, the longer before he'll stop
      // trying to dodge when it is signalled as not dodgeable... a form of hysteresis.
      // if the hazard is flagged as dodgeable then ramp up, but from this running start value, as you want to
      // react quite quickly
      const float startAmount = 1.0f;
      data.dodgeable = maximum(startAmount, data.dodgeable + timeStep / dodgeableRampPeriod);
    }
    else // otherwise reduce dodge
    {
      data.dodgeable = maximum(0.0f, data.dodgeable - timeStep / dodgeableRampPeriod);
    }
    if (!data.dodgeable)
    {
      return;
    }
    const float safeRadius = hazard.radius;

    // Calculate the speed towards the head for early out and use in the next block
    const float epsilon = 1e-10f;
    Vector3 headToHazardDir = hazard.position - headLimbState.m_endTM.translation();
    const float distanceToTarget = headToHazardDir.normaliseGetLength() + epsilon;
    // Convert the absolute velocity into a relative velocity using the velocity of the head root.
    const Vector3 hazardSpeedRel = hazard.velocity - headLimbState.m_rootData.velocity;
    const float towardsHeadSpeed = -headToHazardDir.dot(hazardSpeedRel);

    // the hazard isn't actually heading towards the head
    if (towardsHeadSpeed < 0.0f)
    {
      data.dodgeable = oldDodgeable;
      rampDownDodgeable(data.dodgeable, timeStep, rampPeriod);
      return;
    }

    // A heuristic is used here to calculate the imminence to pass into the importance calculation
    const float pain = in.dodgeHazardImportance * towardsHeadSpeed / SCALE_VEL(2.0f);
    const float imminence = pain * towardsHeadSpeed / distanceToTarget;

    // importance calculated based on imminence and stiffness of limb
    data.importance = data.process.processRequest(
      minimum(data.dodgeable, 1.0f),
      imminence,
      m_owner->data.normalStiffness,
      1.0f, // Pass on everything
      m_owner->m_owner->data.minStiffnessForActing,
      m_owner->m_owner->data.maxStiffness);
    if (data.importance == 0.0f)
    {
      data.dodgeable = 0.0f;
      return; // too weak a problem to bother acting
    }

    // The up direction of the chest
    const Vector3 up = headLimbState.m_rootTM.upDirection();
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawVector(
        headLimbState.m_rootTM.translation(), up * SCALE_DIST(1.0f), Vector3(1.0f, 1.0f, 1.0f));
    }

    // here we find the height on the body that the closest point intersects
    const Vector3 dir = vNormalise(hazardSpeedRel);
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawVector(
        headLimbState.m_endTM.translation(), dir * SCALE_DIST(1.0f), Vector3(0.0f, 0.8f, 0.8f));
    }

    const Vector3 midPos = (headLimbState.m_endTM.translation() + headLimbState.m_rootTM.translation()) * 0.5f;
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawPoint(midPos, safeRadius, Vector3(1.0f, 1.0f, 0.0f));
    }
    // 1. find the closest point on the hazard's path to midPos:
    Vector3 closest = hazard.position + dir * (midPos - hazard.position).dot(dir);
    float distance = (headLimbState.m_endTM.translation() - closest).magnitude();
    // 2. if closest is below then remove the component in the up direction
    const float dot = (closest - midPos).dot(up);
    if (dot < 0.0f)
    {
      closest -= dot * up;
    }

    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawVector(hazard.position, closest - hazard.position, Vector3(0.56f, 0.93f, 0.56f));
    }

    // make the head always pull forwards a bit
    closest -= headLimbState.m_endTM.frontDirection() * SCALE_DIST(0.05f);
    data.headShift = midPos - closest;

    // calculate the amount to shift the head in order to dodge the hazard
    data.headShift.normalise();
    distance = safeRadius - distance;
    data.headShift *= distance;
    if (distance <= 0.0f)
    {
      data.dodgeable = oldDodgeable;
      rampDownDodgeable(data.dodgeable, timeStep, rampPeriod);
      return;
    }
  }
  const float dodgeImportance = minimum(data.dodgeable, 1.0f);
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(headLimbState.m_endTM.translation(), data.headShift, Vector3(1.0f, 0.0f, 0.0f));
  }

  // now update the control for the limb
  LimbControl& control = out.control;
  control.reinit(
    m_owner->data.normalStiffness * data.process.stiffnessScale,
    m_owner->data.normalDampingRatio,
    m_owner->data.normalDriveCompensation);
  control.setTargetPos(headLimbState.m_endTM.translation() + data.headShift, 2.0f);
  control.setGravityCompensation(1.0f);
  control.setControlAmount(dodgeControl, 1.0f);
  out.controlImportance = clampValue(data.importance * dodgeImportance, 0.0f, 1.0f);
}

//----------------------------------------------------------------------------------------------------------------------
void HeadDodge::feedback(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  feedOut.rootTranslationRequestImportance = 0.0f;
  feedOut.rootRotationRequestImportance = 0.0f;

  const float importance = data.process.importance * minimum(data.dodgeable, 1.0f);
  if (importance != 0.0f)
  {
    const HeadLimbSharedState& headLimbState = m_owner->m_owner->data.headLimbSharedStates[m_owner->data.childIndex];

    // pass up the head shift as a request to the upper body; the root up direction is probably more
    // stable than the actual current direction
    const Vector3 chestToHeadDir = headLimbState.m_rootTM.upDirection();
    // double the vertical request length to compensate for the lower importance despite the head
    // not being able to achieve motion in this direction
    const Vector3 spineShift = data.headShift + chestToHeadDir * data.headShift.dot(chestToHeadDir) * 0.5f;
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawVector(
        headLimbState.m_rootTM.translation(), spineShift, getDefaultColourForControl(dodgeControl));
    }
    TranslationRequest request(spineShift, SCALING_SOURCE);
    request.imminence = data.process.imminence;
    request.stiffnessScale = 2.0f;
    request.debugControlAmounts.setControlAmount(dodgeControl, 1.0f);
    feedOut.rootTranslationRequest = request;
    feedOut.rootTranslationRequestImportance = importance;

    // offset a head above chest
    const Vector3 upOffset = chestToHeadDir * SCALE_DIST(0.5f);

    // generate a rotation request for the chest, this should be half the rotation needed from the
    // shift value, since some is coming from the translation already
    RotationRequest oRequest(vCross(upOffset, spineShift) / upOffset.dot(upOffset), SCALING_SOURCE);
    oRequest.imminence = data.process.imminence;
    oRequest.stiffnessScale = 2.0f;
    oRequest.debugControlAmounts.setControlAmount(dodgeControl, 1.0f);
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawVector(
        headLimbState.m_rootTM.translation(), oRequest.rotation, getDefaultColourForControl(dodgeControl));
    }
    feedOut.rootRotationRequest = oRequest;
    feedOut.rootRotationRequestImportance = importance;
  }
}

} // namespace eph
