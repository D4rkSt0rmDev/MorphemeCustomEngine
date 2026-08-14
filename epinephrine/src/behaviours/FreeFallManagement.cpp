// FreeFallManagement module implementation (ported, in simplified form, from
// FreeFallManagementImpl.cpp - see FreeFallManagement.h for the
// scope-reduction notes).

#include "epinephrine/behaviours/FreeFallManagement.h"

#include <cfloat>

#include "epinephrine/behaviours/HazardManagement.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

namespace
{

// If nothing is detected below the character for this many consecutive frames, the ground is
// considered not-nearby (the character will be in freefall for a while).
const int32_t kNumFramesBetweenProbes = 4;

//----------------------------------------------------------------------------------------------------------------------
bool groundDetected(FreeFallManagement& ffm, bool disableWhenInContact)
{
  const Vector3 comVel = ffm.m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState.getVelocity();
  const bool disabledByContact = ffm.feedIn.isInContact && disableWhenInContact;
  const bool characterGoesUp = comVel.dot(ffm.m_owner->m_owner->data.gravity) < 0.0f;
  const bool dangerDetected = ffm.feedIn.chestHazardImportance > 0.0f;

  if (disabledByContact || dangerDetected || characterGoesUp)
  {
    ffm.data.noHazardDetected = 0;
  }
  else
  {
    ffm.data.noHazardDetected++;
    if (ffm.data.noHazardDetected >= kNumFramesBetweenProbes)
      return false;
  }
  return true;
}

//----------------------------------------------------------------------------------------------------------------------
float computeTimeToImpact(const FreeFallManagement& ffm)
{
  if (ffm.feedIn.chestHazardImportance != 0.0f)
    return ffm.feedIn.chestHazard.impactTime;
  return FLT_MAX;
}

//----------------------------------------------------------------------------------------------------------------------
void updateTimeInFreefall(FreeFallManagement& ffm, float dt, bool disableWhenInContact)
{
  const bool isSupported = ffm.feedIn.supportAmount > 0.01f;
  const bool isTotallySupported = ffm.feedIn.supportAmount > 0.99f;
  const bool detectedGround = groundDetected(ffm, disableWhenInContact);
  const bool disabledByContact = ffm.feedIn.isInContact && disableWhenInContact;

  if (disabledByContact || isTotallySupported || (isSupported && detectedGround && !ffm.data.isInFreefall))
  {
    ffm.data.isInFreefall = false;
    ffm.data.isInFreefallTimer = 0.0f;
  }
  else
  {
    ffm.data.isInFreefall = true;
    ffm.data.isInFreefallTimer += dt;
  }
}

//----------------------------------------------------------------------------------------------------------------------
bool shouldDriveOrientation(const FreeFallManagement& ffm)
{
  if (!ffm.data.isInFreefall)
    return false;

  const float timeInFreefall = ffm.data.isInFreefallTimer;
  const float timeToImpact = computeTimeToImpact(ffm);

  const float timeAfterStart = ffm.params.startOrientationAtTimeBeforeImpact
    ? (ffm.params.startOrientationTime - timeToImpact)
    : (timeInFreefall - ffm.params.startOrientationTime);
  const float timeBeforeStop = ffm.params.stopOrientationAtTimeBeforeImpact
    ? (timeToImpact - ffm.params.stopOrientationTime)
    : (ffm.params.stopOrientationTime - timeInFreefall);

  return (timeAfterStart > 0.0f) && (timeBeforeStop > 0.0f);
}

//----------------------------------------------------------------------------------------------------------------------
// The best landing attitude cushions the predicted impact velocity as if it were an inverted
// pendulum being knocked upright - this isn't the same as simply facing the velocity vector.
Vector3 computeLandingUpAxis(const FreeFallManagement& ffm)
{
  const DynamicState& dsBody = ffm.m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState;
  const DimensionalScaling& scaling = ffm.m_owner->m_owner->data.dimensionalScaling;

  const float nextImpactTime = minimum(computeTimeToImpact(ffm), scaling.scaleTime(1.0f));
  const Vector3 velocityAtImpact = dsBody.getVelocity() + ffm.m_owner->m_owner->data.gravity * nextImpactTime;
  const float downwardsSpeed = velocityAtImpact.dot(ffm.m_owner->m_owner->data.down);
  Vector3 levelledVelocity = velocityAtImpact - ffm.m_owner->m_owner->data.down * downwardsSpeed;
  levelledVelocity *= ffm.params.angleLandingAmount;
  Vector3 targetUp = -(levelledVelocity + ffm.m_owner->m_owner->data.down * downwardsSpeed);
  targetUp.normalise();
  return targetUp;
}

//----------------------------------------------------------------------------------------------------------------------
// Look in the direction of travel, biased slightly forward of the chest so it isn't disorienting
// at low speeds.
Vector3 getLookTarget(const FreeFallManagement& ffm)
{
  const DimensionalScaling& scaling = ffm.m_owner->m_owner->data.dimensionalScaling;
  const float predictionTime = minimum(ffm.feedIn.chestHazard.impactTime, scaling.scaleTime(1.0f));
  const LimbTransform& chestTM = ffm.m_owner->m_owner->data.spineLimbSharedStates[0].m_endTM;
  const Vector3 position = chestTM.translation() + chestTM.frontDirection() * scaling.scaleDist(1.0f);
  const Vector3 velocity = ffm.m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState.getVelocity();
  const Vector3 acceleration = ffm.m_owner->m_owner->data.gravity;
  return position + velocity * predictionTime + acceleration * (0.5f * sqr(predictionTime));
}

} // anonymous namespace

//----------------------------------------------------------------------------------------------------------------------
void FreeFallManagement::create(HazardManagement* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* FreeFallManagement::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void FreeFallManagement::entry()
{
  data.noHazardDetected = 0;
  data.isInFreefallTimer = 0.0f;
  data.isInFreefall = false;
  data.orientationError = 0.0f;
}

//----------------------------------------------------------------------------------------------------------------------
void FreeFallManagement::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  out.spineRotationRequestImportance = 0.0f;
  out.armsSpinRotationRequestImportance = 0.0f;
  out.legsSpinRotationRequestImportance = 0.0f;
  out.focalCentreImportance = 0.0f;
  out.isInFreefallImportance = 0.0f;

  updateTimeInFreefall(*this, timeStep, params.disableWhenInContact);

  if (!shouldDriveOrientation(*this))
    return;

  const LimbTransform& rootSpine = m_owner->m_owner->data.spineLimbSharedStates[0].m_rootTM;
  const Vector3 landingUp = computeLandingUpAxis(*this);

  Quat rotToTarget;
  rotToTarget.forRotation(rootSpine.upDirection(), landingUp);
  const Vector3 rotRequired = rotToTarget.toRotationVector();

  const float rotationTime = maximum(params.rotationTime, SCALE_TIME(0.0001f));
  const float imminence = 1.0f / rotationTime;
  const float importance = clampValue(params.weight, 0.0f, 1.0f);

  RotationRequest spineRequest(rotRequired, SCALING_SOURCE);
  spineRequest.imminence = imminence;
  out.spineRotationRequest = spineRequest;
  out.spineRotationRequestImportance = importance;

  // Windmill/pedal requests for the spin modules: same reorientation, scaled by the authored
  // per-limb-type amounts (0 by default, so the requests carry zero rotation unless a game
  // turns them up - matches the reference, which also emits them unconditionally).
  RotationRequest armsRequest(rotRequired * params.armsAmount, SCALING_SOURCE);
  armsRequest.imminence = imminence;
  out.armsSpinRotationRequest = armsRequest;
  out.armsSpinRotationRequestImportance = importance;

  RotationRequest legsRequest(rotRequired * params.legsAmount, SCALING_SOURCE);
  legsRequest.imminence = imminence;
  out.legsSpinRotationRequest = legsRequest;
  out.legsSpinRotationRequestImportance = importance;

  const Vector3 lookTarget = getLookTarget(*this);
  TargetRequest lookRequest(lookTarget, SCALING_SOURCE);
  lookRequest.passOnAmount = 0.0f; // look with only the eyes and head
  lookRequest.lookOutOfRangeWeight = 0.5f; // don't try as hard to look out of range while falling
  out.focalCentre = lookRequest;
  out.focalCentreImportance = importance;

  data.orientationError = rotRequired.magnitude();
  out.orientationError = data.orientationError;

  if (data.isInFreefall)
  {
    out.isInFreefall = true;
    out.isInFreefallImportance = importance;
  }

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(rootSpine.translation(), rotRequired, Vector3(0.0f, 0.6f, 0.0f));
    pDebugDrawInst->drawPoint(lookTarget, SCALE_DIST(0.2f), Vector3(0.0f, 0.6f, 0.6f));
  }
}

} // namespace eph
