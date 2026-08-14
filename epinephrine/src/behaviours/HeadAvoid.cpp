// HeadAvoid module implementation (ported from HeadAvoidImpl.cpp).

#include "epinephrine/behaviours/HeadAvoid.h"

#include "epinephrine/behaviours/Head.h"
#include "epinephrine/behaviours/LimbSharedState.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void HeadAvoid::create(Head* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* HeadAvoid::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void HeadAvoid::entry()
{
}

//----------------------------------------------------------------------------------------------------------------------
void HeadAvoid::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  out.controlImportance = 0.0f;

  // this module is very simple, it just tries to keep the head away from the target.

  // The importance is a smoothed acceleration, but we want a little more smoothing on top
  // but only in ramping down, we want to be responsive to upward ramping
  const float oldImportance = data.importance;
  data.importance = in.avoidTargetImportance;
  // smoothing down
  if (data.importance <= oldImportance)
  {
    const float rampTime = SCALE_TIME(1.0f); // quite slow
    smoothExponential(data.importance, timeStep, oldImportance, rampTime);
    if (data.importance < 0.05f)
    {
      return;
    }
  }
  const SpatialTarget& hazard = in.avoidTarget;
  const float defaultAvoidRadius = SCALE_DIST(0.5f);
  data.safeRadius = in.avoidRadiusImportance ? in.avoidRadius : defaultAvoidRadius;

  const HeadLimbSharedState& headLimbState = m_owner->m_owner->data.headLimbSharedStates[m_owner->data.childIndex];

  // calculate distance to hazard
  const float hazardHeadSeparation = (headLimbState.m_endTM.translation() - hazard.position).dot(hazard.normal);

  // reduce importance with distance to edge of radius
  const float distanceToEdge = data.safeRadius - hazardHeadSeparation;

  // calculate importance of avoiding based on hazardousness and the distance to the hazard
  const float importanceUnclamped = 4.0f * distanceToEdge * in.avoidTargetImportance / data.safeRadius;
  data.importance = clampValue(importanceUnclamped, 0.0f, 1.0f);
  data.headShift = hazard.normal * distanceToEdge;

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(
      headLimbState.m_endTM.translation(), in.avoidTargetImportance * SCALE_DIST(0.1f), Vector3(0.0f, 1.0f, 0.0f));
    pDebugDrawInst->drawPoint(
      headLimbState.m_endTM.translation(), data.importance * SCALE_DIST(0.1f), Vector3(1.0f, 0.0f, 0.0f));
    pDebugDrawInst->drawVector(headLimbState.m_endTM.translation(), data.headShift, Vector3(0.0f, 1.0f, 0.0f));
  }

  // update the limb control based on the calculated data
  LimbControl& control = out.control;
  control.reinit(m_owner->data.normalStiffness, m_owner->data.normalDampingRatio, m_owner->data.normalDriveCompensation);
  control.setTargetPos(headLimbState.m_endTM.translation() + data.headShift, 1.0f);
  control.setControlAmount(avoidControl, 1.0f);
  control.setGravityCompensation(1.0f);
  if (m_owner->in.upperBodyInContact)
  {
    control.setRootSupportedAmount(1.0f);
  }
  out.controlImportance = data.importance;
}

//----------------------------------------------------------------------------------------------------------------------
void HeadAvoid::feedback(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  feedOut.rootTranslationRequestImportance = 0.0f;
  feedOut.rootRotationRequestImportance = 0.0f;

  if (data.importance == 0.0f)
  {
    return;
  }
  const HeadLimbSharedState& headLimbState = m_owner->m_owner->data.headLimbSharedStates[m_owner->data.childIndex];

  Vector3 headShift = data.headShift;
  if (m_owner->in.chestControlledAmount > 0.0f)
  {
    // This manual damping seems crucial to avoid oscillations when standing due to higher latency
    // in motions going down the whole body, particularly necessary for larger creatures for some
    // reason. This is internal damping, so not related to the velocity of the hazard actually. If
    // balanced then we assume the floor is fixed here; using an absolute velocity would need extra
    // code to make headAvoid work on a reasonably fast moving floor.
    Vector3 relVel = -headLimbState.m_rootData.velocity;
    relVel.clampMagnitude(SCALE_VEL(4.0f)); // don't want to take this damping too far
    // generate a translation request for the chest
    const float dampingAmount = SCALE_FREQUENCY(0.2f); // larger is more damping but will become unstable if too high
    headShift += relVel * dampingAmount;
  }

  TranslationRequest request(headShift, SCALING_SOURCE);
  request.debugControlAmounts.setControlAmount(avoidControl, 1.0f);
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(
      headLimbState.m_rootTM.translation(), request.translation, getDefaultColourForControl(avoidControl));
  }
  feedOut.rootTranslationRequest = request;
  feedOut.rootTranslationRequestImportance = data.importance * 0.5f;

  // offset a head above chest
  const Vector3 upOffset = headLimbState.m_rootTM.upDirection() * SCALE_DIST(0.5f);

  // generate a rotation request for the chest
  RotationRequest oRequest(vCross(upOffset, headShift) / upOffset.dot(upOffset), SCALING_SOURCE);
  oRequest.debugControlAmounts.setControlAmount(avoidControl, 1.0f);
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(
      headLimbState.m_rootTM.translation(), oRequest.rotation, getDefaultColourForControl(avoidControl));
  }
  feedOut.rootRotationRequest = oRequest;
  feedOut.rootRotationRequestImportance = data.importance * 0.5f;
}

} // namespace eph
