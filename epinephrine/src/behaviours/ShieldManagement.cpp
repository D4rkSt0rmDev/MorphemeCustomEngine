// ShieldManagement module implementation (ported, in simplified form, from
// ShieldManagementImpl.cpp; the shield decision logic is ported from
// shieldHazardResponse in the reference HazardResponseImpl.cpp - see
// ShieldManagement.h for why it lives here in this engine).

#include "epinephrine/behaviours/ShieldManagement.h"

#include "epinephrine/behaviours/HazardManagement.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

namespace
{

//----------------------------------------------------------------------------------------------------------------------
// The shield decision logic (ported from shieldHazardResponse in the reference
// HazardResponseImpl.cpp): returns 1.0f and sets shieldDirToHazard when the danger is extreme
// enough that bracing is pointless - fast spins, heavy impacts, multiple simultaneous hazards
// or imminent unavoidable impacts.
float shieldHazardResponse(ShieldManagement& sm, Vector3& shieldDirToHazard)
{
  if (sm.in.shieldParametersImportance == 0.0f)
    return 0.0f;

  const Hazard& hazard = sm.feedIn.hazard;
  const Environment::State& state = hazard.object.state;
  const MyNetworkData& networkData = sm.m_owner->m_owner->data;
  const DimensionalScaling& scaling = networkData.dimensionalScaling;
  const DynamicState& dsBody = networkData.bodyLimbSharedState.m_dynamicState;
  const float timeToImpact = hazard.impactTime;
  // Deviation: the reference uses getAveragedPointVel (velocity averaged over the time to
  // impact); this engine's Environment::State only has getVelocityAtPoint (the same
  // substitution the ported HazardResponse makes).
  const Vector3 objectVel = state.getVelocityAtPoint(hazard.impactPosition);

  // Non rig independent parameters which can have an impact on the efficiency of the shield.
  const float maxPrepTimeForShield = scaling.scaleTime(1.0f);        ///< latest time before impact to start a shield
  const float maxTimeToImpactShieldUrgency = scaling.scaleTime(0.15f); ///< latest time to impact to shield in urgency
  const float minSpeedChangeDueToImpactForShieldSq = sqr(scaling.scaleVel(0.5f)); ///< min speed change to shield in urgency
  const float maxSpeedHazardIsStatic = scaling.scaleVel(0.5f);       ///< max hazard speed to consider it static
  const float maxSpeedDifHazards = scaling.scaleVel(0.5f);           ///< max speed difference between current and last hazard
  const float minDifImpactPosition = scaling.scaleDist(1.0f);        ///< min impact position difference for a "new direction"

  // Default values for shield if there is no hazard.
  float shieldImportance = 0.0f;
  shieldDirToHazard.setToZero();

  // Work out if the character will shield because his angular speed is too high and there is
  // any danger.
  const float maxAngSpeed = sm.in.shieldParameters.angularSpeedForShield;
  const bool tooHighAngularSpeed = (maxAngSpeed * maxAngSpeed) < dsBody.getAngularVelocity().magnitudeSquared();
  if (tooHighAngularSpeed)
  {
    shieldImportance = 1.0f;
    // As you can't see anything, assume the hazard comes from above so the character takes a
    // foetal pose.
    shieldDirToHazard = networkData.spineLimbSharedStates[0].m_endTM.upDirection();
  }
  else
  {
    // Work out if the character will shield because he will be hit with a big momentum, because
    // he didn't have the time for other strategies, or because there are different hazards
    // coming at the same time. Can only shield if the predicted impact is soon, otherwise
    // another strategy will be chosen.
    if (timeToImpact < maxPrepTimeForShield)
    {
      const bool hazardIsStatic = state.velocity.magnitudeSquared() < (maxSpeedHazardIsStatic * maxSpeedHazardIsStatic);
      if (hazardIsStatic)
      {
        // For static objects, use the predicted impact position as it's sufficiently accurate.
        shieldDirToHazard = hazard.impactPosition - networkData.spineLimbSharedStates[0].m_endTM.translation();
      }
      else
      {
        // If there is any danger from a dynamic object, base the hazard direction on its centre
        // (deviation: the reference uses the AABB centre; this engine's Environment::State has
        // no AABB, so use the sphere patch centre).
        shieldDirToHazard = hazard.object.corner - networkData.spineLimbSharedStates[0].m_endTM.translation();
      }
      shieldDirToHazard.normalise();

      // Speed change due to the impact.
      const Vector3 deltaVelDueToImpact = (objectVel - hazard.protectPath.velocity) * state.mass /
        (networkData.totalMass + state.mass);
      const float deltaVelDueToImpactMagnitudeSq = deltaVelDueToImpact.magnitudeSquared();
      const float impactResponseSpeedForShieldSq = sqr(sm.in.shieldParameters.impactResponseSpeedForShield);

      if (deltaVelDueToImpactMagnitudeSq > impactResponseSpeedForShieldSq)
      {
        shieldImportance = 1.0f;
      }
      else
      {
        // Check if the next impact is worth a shield.
        const bool impactIsNoticeable = deltaVelDueToImpactMagnitudeSq > minSpeedChangeDueToImpactForShieldSq;

        // If multiple hazards, shield as he can't brace all of them.
        if (sm.feedIn.hazardsNotBraceable && impactIsNoticeable)
        {
          shieldImportance = 1.0f;
        }
        else
        {
          // Work out if we have to shield in urgency. Will continue to shield in urgency until
          // he is hit by the object. These 3 conditions ensure that the main hazard is still the
          // same one as during the last frame.
          const bool newHazardID = sm.data.lastHazardID != state.shapeID;
          const bool continueShieldInUrgency = !newHazardID && sm.data.wasDoingShieldInUrgency
            && (timeToImpact < sm.data.lastTimeToImpact);

          if (continueShieldInUrgency)
          {
            shieldImportance = 1.0f;
          }
          else
          {
            // Check if the next impact comes from a new direction.
            const bool wasNotInDanger = sm.data.lastHazardDanger == 0.0f;
            const Vector3 distWithLastImpactPos = hazard.impactPosition - sm.data.lastImpactPos;
            const bool impactInNewDirection =
              wasNotInDanger || distWithLastImpactPos.magnitudeSquared() > minDifImpactPosition * minDifImpactPosition;

            // Check if the next impact comes with a different velocity.
            const Vector3 difVelLastHazards = sm.data.lastHazardVel - state.velocity;
            const bool hazardWithDifferentVel =
              difVelLastHazards.magnitudeSquared() > maxSpeedDifHazards * maxSpeedDifHazards;

            // Check if the next impact is really urgent.
            const bool impactIsUrgent = timeToImpact < maxTimeToImpactShieldUrgency;

            // Finally use all these conditions to decide if we need to shield in urgency.
            const bool doShieldInUrgency =
              hazardWithDifferentVel && ((newHazardID && impactIsUrgent && impactIsNoticeable && impactInNewDirection));
            sm.data.wasDoingShieldInUrgency = doShieldInUrgency;

            if (doShieldInUrgency)
            {
              shieldImportance = 1.0f;
            }
          }
        }
      }
    }
  }

  // If the hazard is significant (heavier than the character), work out if the character will
  // shield because his tangential speed along the bigger object is too high.
  if (state.mass > dsBody.mass)
  {
    const float speedAlongObject = dsBody.getVelocity().getComponentOrthogonalToDir(hazard.contactNormal).magnitude();
    const bool isTangentialSpeedTooHigh = sm.in.shieldParameters.tangentialSpeedForShield < speedAlongObject;
    if (isTangentialSpeedTooHigh)
    {
      shieldImportance = 1.0f;
      shieldDirToHazard = hazard.impactPosition - networkData.spineLimbSharedStates[0].m_endTM.translation();
      shieldDirToHazard.normalise();
    }
  }

  sm.data.lastTimeToImpact = timeToImpact;

  return shieldImportance;
}

} // anonymous namespace

//----------------------------------------------------------------------------------------------------------------------
void ShieldManagement::create(HazardManagement* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* ShieldManagement::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void ShieldManagement::entry()
{
  // Note: the reference only ever resets lastHazardVel here (in entry) and never writes the
  // current hazard velocity to it - ported as-is.
  data.lastHazardVel.setToZero();
}

//----------------------------------------------------------------------------------------------------------------------
void ShieldManagement::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumSpines; ++i)
  {
    out.spineRotationRequestImportance[i] = 0.0f;
  }

  const Hazard& hazard = feedIn.hazard;
  const Environment::State& state = hazard.object.state;
  MyNetworkData& networkData = m_owner->m_owner->data;

  // Decide whether the danger is extreme enough to shield (in the reference this happens in
  // HazardResponse, and only when there is an active hazard - same gating here).
  Vector3 decidedDirToHazard{Vector3::InitZero};
  float decidedImportance = 0.0f;
  if (feedIn.hazardImportance > 0.0f)
  {
    decidedImportance = shieldHazardResponse(*this, decidedDirToHazard);
  }

  // Winner-takes-all between the internally decided direction and the externally forced one
  // (the ShieldAction path) - the reference does this with a junction on the input pin.
  if (decidedImportance >= in.directionToHazardImportance)
  {
    data.directionToHazard = decidedDirToHazard;
    data.directionToHazardImportance = decidedImportance;
  }
  else
  {
    data.directionToHazard = in.directionToHazard;
    data.directionToHazardImportance = in.directionToHazardImportance;
  }

  // Store the hazard-tracking data (ported from the end of the reference HazardResponse update).
  if (data.lastHazardID != state.shapeID) // only the ID changed, not that there is a new hazard
  {
    data.lastImpactPos = hazard.impactPosition;
  }
  data.lastHazardID = state.shapeID; // -1 can be no hazard or any static object
  data.lastHazardDanger = feedIn.hazardImportance;

  const float smoothReturnTP = in.smoothReturnTP;

  // Not against 1.0f as the importance is clamped to 0.999f when coming from ShieldAction.
  const bool dangerIsMax = data.directionToHazardImportance > 0.99f;
  // Work out if the character has to continue shielding even if there is no more hazard, as a
  // shield is kept for at least smoothReturnTP seconds.
  const bool wasDoingShield = data.shieldTimer != 0.0f;
  const bool continueShield = wasDoingShield && data.shieldTimer < smoothReturnTP;
  if (dangerIsMax || continueShield)
  {
    // Max angle to consider a hazard comes from mostly vertical so the character won't yaw to
    // turn away from the hazard.
    const float angleVerticalHazard = SCALE_ANG(PI / 9.0f);

    const Vector3 directionToHazardWS = data.directionToHazard;
    const LimbTransform& rootSpineOri = networkData.spineLimbSharedStates[0].m_rootTM; // current orientation
    const bool isSupported = feedIn.supportAmount != 0.0f;
    const LimbTransform& referentOri = isSupported && feedIn.supportTMImportance > 0.0f ?
      feedIn.supportTM : networkData.spineLimbSharedStates[0].m_endTM; // current referent orientation

    if (dangerIsMax)
    {
      // Make sure that from now the shield will be done for at least smoothReturnTP seconds.
      data.shieldTimer = 0.0f;
    }
    data.shieldTimer += timeStep;

    const float lastYawAngle = data.yawAngle;
    data.yawAngle = 0.0f;
    if (dangerIsMax)
    {
      // Work out the best orientation to consider in order to define how to turn away from the
      // hazard. By default the orientation is based on the end of the spine.
      LimbTransform rootSpineAdvOri = rootSpineOri;
      // Align up with the referent orientation so if he is supported it will be with
      // supportTM.upDirection.
      rootSpineAdvOri.alignUpDirectionWith(referentOri.upDirection());

      Vector3 directionToHazardLocal;
      referentOri.inverseRotateVector(directionToHazardWS, directionToHazardLocal);
      LimbTransform targetOrientation = rootSpineAdvOri;

      const float hazardUpDir = -directionToHazardLocal.y;
      const float verticalityHazard = clampValue(fabsf(hazardUpDir), -1.0f, 1.0f);
      const bool mostlyVertical = acosf(verticalityHazard) < angleVerticalHazard;
      // If the hazard is mostly vertical, don't yaw to turn away from it.
      if (!mostlyVertical)
      {
        // Level targetDir because we only want to compute the yaw angle.
        Vector3 targetDir = -directionToHazardWS.getComponentOrthogonalToDir(referentOri.upDirection());
        targetDir.fastNormalise();

        // Work out the yaw rotation for the spine to turn away from the hazard.
        const Vector3 currentDir = referentOri.frontDirection();
        Quat yaw;
        yaw.forRotation(currentDir, targetDir);

        // Add some hysteresis to avoid switching between the side he chooses to yaw.
        Vector3 yawRotationVector = yaw.toRotationVector();
        data.yawAngle = yawRotationVector.dot(targetOrientation.upDirection());
        if ((lastYawAngle > 0.0f) != (data.yawAngle > 0.0f))
        {
          const float hysteresisAngle = degreesToRadians(10.0f);
          if (fabsf(data.yawAngle) > (PI - hysteresisAngle))
          {
            // Invert the chosen side to keep the side of the precedent frames.
            data.yawAngle = -data.yawAngle;
            yawRotationVector = -yawRotationVector;
          }
        }

        // Clamp rotation: need to "drive" IK otherwise could pitch backward.
        yawRotationVector.clampMagnitude(PI_OVER_TWO);
        yaw.fromRotationVector(yawRotationVector, false);
        yaw.rotateVector(currentDir, targetDir);
        targetOrientation.alignFrontDirectionWith(targetDir);
      }

      // Set the values used to turn away from the hazard. Time to impact defaults to 1 second as
      // imminence can't always be trusted, especially if the shield is forced (ShieldAction).
      float imminence = 1.0f / SCALE_TIME(1.0f);
      const float turnAwayScale = in.turnAwayScale;
      const Quat toTarget = targetOrientation.toQuat() * ~rootSpineOri.toQuat();
      if (data.directionToHazardImportance == 1.0f && isSupported)
      {
        // Increase imminence to allow a fast rotation when he is supported. Time to impact of
        // 0.1 seconds, the maximal value to have the fastest rotation.
        imminence = SCALE_IMMINENCE(10.0f) * turnAwayScale;
      }
      Vector3 turnAwayRotation = toTarget.toRotationVector(false);
      // Remove the pitch as it's now configured directly through the balancer (ported verbatim -
      // the reference subtracts it along the spine up direction).
      const float pitch = turnAwayRotation.dot(referentOri.rightDirection());
      turnAwayRotation -= pitch * rootSpineOri.upDirection();
      if (pDebugDrawInst)
      {
        pDebugDrawInst->drawVector(rootSpineOri.translation(), turnAwayRotation, Vector3(0.0f, 0.0f, 1.0f));
      }
      RotationRequest turnAwayRotationRequest(turnAwayRotation, SCALING_SOURCE);
      turnAwayRotationRequest.imminence = imminence;
      turnAwayRotationRequest.stiffnessScale = 2.0f;
      turnAwayRotationRequest.passOnAmount = turnAwayScale; // by default, use half of the lower body
      out.spineRotationRequest[0] = turnAwayRotationRequest;
      out.spineRotationRequestImportance[0] = 1.0f;
    }
    else
    {
      // The character is still shielding but there is no more hazard: smooth return to the
      // default pose for the spine (assumes the character has only one real spine).
      const Matrix34 targetOrientation =
        networkData.defaultPoseEndsRelativeToRoot[MyNetworkData::firstSpineNetworkIndex] * rootSpineOri;
      const Quat toDefault = targetOrientation.toQuat() * ~rootSpineOri.toQuat();
      const float imminence = 1.0f / smoothReturnTP;
      RotationRequest returnToDefault(toDefault.toRotationVector(), SCALING_SOURCE);
      returnToDefault.imminence = imminence;
      returnToDefault.passOnAmount = 0.0f; // do not use the lower body at all
      const float imp = clampValue(1.0f - data.shieldTimer / smoothReturnTP, 0.0f, 1.0f);
      out.spineRotationRequest[0] = returnToDefault;
      out.spineRotationRequestImportance[0] = imp;
    }
  }
  else
  {
    // The character isn't shielding, so reset the timer.
    data.shieldTimer = 0.0f;
  }
}

//----------------------------------------------------------------------------------------------------------------------
void ShieldManagement::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  feedOut = FeedbackOutputs();

  // If the timer is greater than 0, the character has to shield.
  if (data.shieldTimer > 0.0f)
  {
    const float smoothReturnTP = in.smoothReturnTP;
    const bool dangerIsMax = data.directionToHazardImportance >= 0.99f;
    // Ramp the importance down proportionally to the time after the impact increase.
    const float imp = dangerIsMax ? 1.0f : clampValue(1.0f - data.shieldTimer / smoothReturnTP, 0.0f, 1.0f);
    feedOut.doShieldWithUpperBody = imp;
    feedOut.doShieldWithUpperBodyImportance = 1.0f;

    float normalDriveCompensation = 1.0f;
    if (feedIn.supportAmount == 0.0f) // if not supported, shield with the lower body too
    {
      feedOut.doShieldWithLowerBody = imp;
      feedOut.doShieldWithLowerBodyImportance = 1.0f;
      // Set the drive compensation to 0 to make the character looser to impacts.
      normalDriveCompensation = 0.0f;
    }
    feedOut.driveCompensationScale = normalDriveCompensation;
    feedOut.driveCompensationScaleImportance = 1.0f;

    if (data.directionToHazardImportance > 0.0f)
    {
      // Use the support TM if standing, or the pelvis otherwise.
      LimbTransform supportTM = m_owner->m_owner->data.spineLimbSharedStates[0].m_rootTM;
      if (feedIn.supportTMImportance > 0.0f)
      {
        supportTM = feedIn.supportTM;
      }
      const Vector3& directionToHazard = data.directionToHazard;
      const float fwd = supportTM.frontDirection().dot(directionToHazard);
      const float right = supportTM.rightDirection().dot(directionToHazard);
      feedOut.hazardAngle = atan2f(right, fwd);
      feedOut.hazardAngleImportance = 1.0f;
    }

    feedOut.shieldSpineYawAngle = data.yawAngle;
    feedOut.shieldSpineYawAngleImportance = 1.0f;
  }
}

} // namespace eph
