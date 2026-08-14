// ImpactPredictor module implementation (ported, in simplified form, from
// ImpactPredictorImpl.cpp - see Environment.h and ImpactPredictor.h for the
// scope-reduction notes).

#include "epinephrine/behaviours/ImpactPredictor.h"

#include "epinephrine/behaviours/HazardManagement.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void ImpactPredictor::create(HazardManagement* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* ImpactPredictor::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void ImpactPredictor::entry()
{
  // needs to initialise above 0 so it doesn't immediately try to look at a stale hazard
  data.lookTime = 1.0f;
}

//----------------------------------------------------------------------------------------------------------------------
void ImpactPredictor::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  out.focalCentreImportance = 0.0f;

  const float lookTimeLimit = fabsf(in.protectParameters.hazardLookTime);
  out.sphereProjection = data.protectSphere;
  if (in.protectParameters.headLookAmount == 0.0f) // early-out if told not to look
    return;

  // if we're not seeing a hazard then ramp down the look target over hazardLookTime, either
  // looking in the direction the hazard went, or staying at the position it was first seen
  if (data.hazardUrgency == 0.0f)
  {
    if (in.protectParameters.hazardLookTime >= 0.0f)
      data.hazard.impactPosition += data.hazard.object.state.velocity * timeStep;
    else
      data.hazard.impactPosition = data.firstSeenPos;
    data.lookTime += timeStep;
    if (data.lookTime >= lookTimeLimit)
      return; // don't look if the timer has run out
  }
  else
  {
    data.lookTime = 0.0f;
  }

  // a safer way to get the imminence than 1/time
  const float imminence = 4.0f * in.protectParameters.headLookAmount * data.hazard.impactSpeed /
    (data.hazard.impactSpeed * data.hazard.impactTime + data.protectSphere.radius);
  if (imminence > 1.0f)
  {
    // a fudge to not look down so much
    const Vector3 offset = vNormalise(feedIn.leanVector) * SCALE_DIST(0.15f);
    TargetRequest lookRequest(data.hazard.impactPosition + offset, SCALING_SOURCE);
    lookRequest.imminence = imminence;
    lookRequest.stiffnessScale = 2.0f;
    lookRequest.passOnAmount = 0.25f;

    // don't look out of range if falling
    lookRequest.lookOutOfRangeWeight = feedIn.supportAmount > 0.0f ? 1.0f : 0.5f;

    // if falling, don't look when the object is too close - it's a distraction
    const float distance = (data.hazard.impactPosition - data.protectSphere.position).magnitude();
    if (feedIn.supportAmount > 0.0f || distance > data.hazard.protectPath.radius)
    {
      out.focalCentre = lookRequest;
      out.focalCentreImportance = 1.0f;
    }

    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawPoint(data.hazard.impactPosition + offset, SCALE_DIST(1.0f) * imminence, Vector3(0.6f, 0.0f, 0.6f));
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void ImpactPredictor::feedback(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  feedOut.hazardImportance = 0.0f;
  feedOut.hazardsNotBraceable = false;
  feedOut.possibleFutureHazardImportance = 0.0f;

  const BodyState& chest = feedIn.chestState;
  data.protectSphere.position = chest.position + in.protectParameters.offset;
  data.protectSphere.velocity = chest.velocity;
  data.protectSphere.acceleration = chest.acceleration;

  if (in.ignoreVerticalPredictionAmount != 0.0f)
  {
    data.protectSphere.velocity -= m_owner->m_owner->data.up *
      (m_owner->m_owner->data.up.dot(data.protectSphere.velocity) * in.ignoreVerticalPredictionAmount);
    data.protectSphere.acceleration -= m_owner->m_owner->data.up *
      (m_owner->m_owner->data.up.dot(data.protectSphere.acceleration) * in.ignoreVerticalPredictionAmount);
  }
  data.protectSphere.extraSearchRadius = in.protectParameters.objectTrackingRadius;

  const Vector3 leanDir = vNormalise(feedIn.leanVector);

  // Ignore the component of the chest acceleration opposing the lean direction (avoids "being
  // scared of the ground" when the balancer accelerates the chest to arrest a fall).
  if (feedIn.leanVectorImportance != 0.0f)
  {
    data.protectSphere.acceleration = data.protectSphere.acceleration.getComponentOrthogonalToDir(feedIn.leanVector);
  }

  const float sphereRadius = in.probeRadiusImportance > 0.0f ? in.probeRadius : SCALE_DIST(0.5f);
  const float smallSphereRadius = 0.5f * sphereRadius;

  data.protectSphere.radius = smallSphereRadius;
  data.protectSphere.maxTime = m_owner->m_owner->data.awarenessPredictionTime;

  const Environment::PatchSet& hazardPatchSet = feedIn.potentialEnvironmentHazards;

  Environment::CollideResult bestResult;
  data.hazardUrgency = 0.0f;
  float bestScaledUrgency = 0.0f;
  int32_t bestI = -1;
  const float preferredMinNormalCosAngle = 0.2f;
  float velInDirectionNormal = 0.0f;
  const float epsilon = 1e-10f;

  // Two-pass search: a small ("thin") probe first, then a fatter one if nothing connects - this
  // prefers head-on hits over glancing ones when both are available.
  for (int32_t size = 0; size < 2; ++size)
  {
    for (int32_t i = 0; i < hazardPatchSet.numPatches; ++i)
    {
      const Environment::Patch& patch = hazardPatchSet.patches[i];

      Environment::CollideResult result;
      if (patch.sphereTrajectoryCollides(data.protectSphere, result))
      {
        const float timeMetric = result.time *
          patch.getReliabilityOfPosition(result.impactPosition, data.protectSphere.position, result.clippedToBoundingBox);

        const float urgency = data.protectSphere.maxTime / (epsilon + result.time);
        float urgencyScale = 1.0f;

        // When balancing, reduce urgency for hazards very close to, or below, the support point,
        // since these are the ones counting as "the floor".
        if (feedIn.supportTMImportance != 0.0f)
        {
          Vector3 supportToHazardDelta = result.impactPosition - feedIn.supportTM.translation();
          const float dot = supportToHazardDelta.dot(feedIn.supportTM.upDirection());
          if (dot < 0.0f)
          {
            supportToHazardDelta -= feedIn.supportTM.upDirection() * dot;
          }
          const float supportToHazardDist = supportToHazardDelta.magnitude();
          const float ignoreDistance = in.protectParameters.supportIgnoreRadius;
          const float leanUrgencyScale =
            ignoreDistance > 0.0f ? clampValue((supportToHazardDist - ignoreDistance) / ignoreDistance, 0.0f, 1.0f) : 1.0f;
          urgencyScale *= leanUrgencyScale;
        }

        // effectiveMass: how much force is needed to push the hazard so it accelerates relative to
        // us by 1 m/s^2.
        const float effectiveMass =
          patch.state.mass / (m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState.mass + patch.state.mass);
        const float scaledUrgency = urgencyScale * effectiveMass / (epsilon + timeMetric);
        if (scaledUrgency >= bestScaledUrgency)
        {
          bestResult = result;
          data.hazardUrgency = clampValue(urgency, 0.0f, 1.0f) * urgencyScale;
          bestScaledUrgency = scaledUrgency;
          bestI = i;
        }
      }
    }

    if (size == 0)
    {
      velInDirectionNormal = bestResult.normal.dot(vNormalise(bestResult.impactVel));
      if (data.hazardUrgency != 0.0f && velInDirectionNormal < -preferredMinNormalCosAngle)
        break; // good head-on hit found with the thin probe, no need for the fat one
      data.protectSphere.radius = sphereRadius;
    }
  }

  if (data.hazardUrgency != 0.0f)
  {
    data.hazard.impactSpeed = bestResult.impactSpeed;
    data.hazard.objectDistance = bestResult.distance;
    data.hazard.contactNormal = bestResult.normal;
    data.hazard.impactPosition = bestResult.impactPosition;
    data.hazard.impactTime = bestResult.time;
    data.hazard.object = hazardPatchSet.patches[bestI];
    if (data.lookTime > 0.0f)
    {
      data.firstSeenPos = data.hazard.object.state.position;
    }
    data.hazard.protectPath = data.protectSphere;

    const float cosDodgeGlanceAngle = 0.6f; // glancing angles > ~53 degrees can be dodged
    // if protectSphere.radius==sphereRadius, the thin probe already failed to connect and only
    // the fat probe did - meaning there's a possible free path (the hazard is dodgeable).
    data.hazard.isDodgeable = (data.protectSphere.radius == sphereRadius) || velInDirectionNormal > -cosDodgeGlanceAngle;
    data.hazard.protectPath.radius = sphereRadius;
    data.hazard.protectMass = chest.mass;

    feedOut.hazard = data.hazard;
    feedOut.hazardImportance = data.hazardUrgency;

    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawPoint(data.hazard.impactPosition, data.protectSphere.radius, Vector3(1.0f, 0.0f, 0.0f));
    }
  }

  // restore for use in update()/next frame
  data.protectSphere.radius = sphereRadius;

  // Now, completely separately, signal patches that are potential future hazards: nearby
  // objects (within tracking radius) that have had recent movement (detected by their
  // acceleration). Consumed by HazardResponse for the head avoid target.
  const Vector3& chestAcc = data.protectSphere.acceleration;
  float maxAccSqr = 0.0f;
  float maxAccScale = 1.0f;
  Vector3 minPos{Vector3::InitZero};
  int32_t maxI = -1;
  const float keepTrackRadiusSqr = sqr(in.protectParameters.objectTrackingRadius);
  for (int32_t i = 0; i < hazardPatchSet.numPatches; ++i)
  {
    const Environment::Patch& patch = hazardPatchSet.patches[i];
    Vector3 nearestPoint;
    const bool onSurface = patch.nearestPoint(data.protectSphere.position, nearestPoint);
    const float distSqr = 1e-10f + (nearestPoint - data.protectSphere.position).magnitudeSquared();
    if (distSqr < keepTrackRadiusSqr)
    {
      // Larger distance for less reliable situations (reference: not-on-surface or contact-plane
      // patches get a 3x error scale - this port has sphere-only patches).
      const float errorScale = onSurface ? 1.0f : 3.0f;
      const float accScale = errorScale * (nearestPoint - data.protectSphere.position).magnitudeSquared();

      // Ignore any components of the patch acceleration in the lean direction (coming from the
      // support direction) when calculating the protect acceleration.
      Vector3 patchAcc = patch.state.acceleration;
      float patchAccDotLean = patchAcc.dot(leanDir);
      patchAccDotLean = maximum(patchAccDotLean, 0.0f);
      patchAcc -= patchAccDotLean * leanDir;
      const float minProtectAccSqr = sqr(SCALE_ACCEL(0.5f));
      const float protectAccSqr =
        patchAcc.magnitudeSquared() + maximum(chestAcc.magnitudeSquared() - minProtectAccSqr, 0.0f);

      if (protectAccSqr / accScale > maxAccSqr / maxAccScale)
      {
        maxAccSqr = protectAccSqr;
        maxAccScale = accScale;
        maxI = i;
        minPos = nearestPoint;
      }
    }
  }

  // If we've found a nearby object that has a large acceleration, send it up as a possible
  // future hazard.
  if (maxI != -1)
  {
    SpatialTarget vec(minPos, hazardPatchSet.patches[maxI].state.getVelocityAtPoint(minPos));
    vec.normal = vNormalise(data.protectSphere.position - minPos);
    // Convert the acceleration from world space *back* to standard character units (as a
    // fraction of a reference value), so it can be used as a 0 to 1 value, equal importance for
    // all character sizes.
    const float accScale = sqrtf(maxAccSqr) *
      sqr(SCALE_TIME(in.protectParameters.sensitivityToCloseMovements)) / SCALE_DIST(1.0f);

    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawPoint(0.5f * (data.protectSphere.position + minPos),
        accScale * SCALE_DIST(1.0f), Vector3(1.0f, 0.0f, 0.0f));
    }
    feedOut.possibleFutureHazard = vec;
    feedOut.possibleFutureHazardImportance = minimum(accScale, 1.0f);
  }
}

} // namespace eph
