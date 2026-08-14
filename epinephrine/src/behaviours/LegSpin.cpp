// LegSpin module implementation (ported from LegSpinImpl.cpp).

#include "epinephrine/behaviours/LegSpin.h"

#include "epinephrine/behaviours/Leg.h"
#include "epinephrine/behaviours/LimbSharedState.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/math/MathUtils.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void LegSpin::create(Leg* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* LegSpin::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void LegSpin::entry()
{
}

//----------------------------------------------------------------------------------------------------------------------
void LegSpin::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  out.controlImportance = 0.0f;

  float importance = in.rotationRequestImportance;
  // scale down to make sure swing wins when using the same rotation request
  float spinAmount = 1.0f;
  if (in.spinAmountImportance > 0.0f)
  {
    spinAmount = in.spinAmount;
  }
  importance *= clampValue(spinAmount, 0.0f, 0.99f);

  const ArmAndLegLimbSharedState& limbState = m_owner->m_owner->data.legLimbSharedStates[m_owner->data.childIndex];

  bool shouldSpin = true;
  if (limbState.m_isConstrained)
  {
    shouldSpin = false;
  }
  // don't swing when in contact unless specifically required to
  // (the reference reads this from the Leg's isBodyBarFeetContacting input; this port reads it
  // straight from the bodyFrame feedback input as Leg doesn't carry that input yet)
  if (!in.ignoreContacts && m_owner->m_owner->bodyFrame.feedIn.isBodyBarFeetContacting)
  {
    shouldSpin = false;
  }
  if (importance == 0.0f || limbState.m_isConstrained)
  {
    shouldSpin = false;
  }
  // Don't spin if spin amount is zero.
  if (spinAmount == 0.0f)
  {
    shouldSpin = false;
  }

  if (shouldSpin == false) // use this as key input
  {
    // Reset state data
    data.targetDirection.setToZero();
    data.targetTorque.setToZero();
    return;
  }
  const LimbTransform& rootTM = limbState.m_rootTM;
  bool useParams = in.spinParamsImportance > 0.0f;
  bool swap = false;
  Vector3 toHip = limbState.m_basePosition - rootTM.translation();
  bool isRight = toHip.dot(rootTM.rightDirection()) > 0.0f;
  // This coordinates the control between the limbs
  if (!useParams || in.spinParams.synchronised) // Default to synchronised
  {
    if (in.combinedTargetDirectionImportance)
      data.targetDirection = in.combinedTargetDirection;
    bool antiphase = true;
    if (antiphase && isRight)
    {
      swap = true;
      data.targetDirection = -data.targetDirection;
    }
  }

  // Get max parameters that limb is capable of achieving
  float radius = SCALE_DIST(0.35f);
  if (useParams)
  {
    radius = in.spinParams.maxRadius;
  }
  float angSpeed = SCALE_ANGVEL(9.0f);
  if (useParams)
  {
    angSpeed = in.spinParams.maxAngSpeed;
  }
  float stiffness = m_owner->m_owner->data.maxStiffness * in.rotationRequest.stiffnessScale * spinAmount;
  float maxNormalTorque = radius * radius * angSpeed * stiffness; // Notice the correct units here, torque/mass

  // 1. Calculate torque required to get to requested rotation within requested time
  float spinWeightLateral = useParams ? in.spinParams.spinWeightLateral : 1.0f;
  float spinWeightUp      = useParams ? in.spinParams.spinWeightUp      : 0.5f;
  float spinWeightForward = useParams ? in.spinParams.spinWeightForward : 0.5f;
  Vector3 targetNormalisedTorque = getRequiredNormalisedTorque(
    data.targetTorque, m_owner->m_owner, in.rotationRequest,
    spinWeightLateral, spinWeightUp, spinWeightForward, in.spinAmount,
    limbState, m_owner->data.dimensionalScaling, timeStep, maxNormalTorque, pDebugDrawInst);

  Vector3 torqueDir = targetNormalisedTorque;
  float normalisedTorqueMag = torqueDir.normaliseGetLength();

  // Get blended radius
  float sidewaysTorque = fabsf(torqueDir.dot(rootTM.rightDirection()));
  // Radius is a parameter, but the drop in radius is hard coded here
  const float minorRadiusScale = 0.57f;
  radius *= (sidewaysTorque + minorRadiusScale * (1.0f - sidewaysTorque)); // lesser radius when pedalling in non-sideways axis

  // 2. Use totalTorqueMag to scale speed radius and stiffness down from their maximums
  scaleParametersProportionallyFromTorque(
    angSpeed, radius, stiffness, normalisedTorqueMag,
    m_owner->data.normalStiffness, m_owner->data.dimensionalScaling);

  float radiusCutoff = SCALE_DIST(0.05f);
  if (radius < radiusCutoff)
    stiffness *= radius / radiusCutoff;

  // so set the target angular velocity
  Vector3 targetAngularVelocity = torqueDir * angSpeed;

  // 3. Now we have to move the internal target
  Vector3 oldTarget = data.targetDirection * radius;

  data.targetDirection += vCross(targetAngularVelocity * timeStep, data.targetDirection);
  data.targetDirection -= torqueDir * torqueDir.dot(data.targetDirection); // flatten in direction of delta
  data.targetDirection.fastNormalise();

  Vector3 target = data.targetDirection * radius;

  // And get blended spin centre
  float fwd = vCross(torqueDir, rootTM.rightDirection()).magnitude();
  float up = vCross(torqueDir, rootTM.upDirection()).magnitude();
  Vector3 centreLocal = Vector3(0.0f, up * radius - m_owner->data.length, fwd * (isRight ? radius : -radius));
  Vector3 spinCentre;
  // Convert it to a world space offset (from basePosition)
  rootTM.rotateVector(centreLocal, spinCentre);

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(limbState.m_basePosition, spinCentre, Vector3(1, 0, 1));
    pDebugDrawInst->drawPoint(limbState.m_basePosition, SCALE_DIST(0.1f), Vector3(1, 0, 0));
    pDebugDrawInst->drawVector(limbState.m_basePosition + spinCentre, oldTarget, Vector3(1, 1, 1));
    pDebugDrawInst->drawVector(
      limbState.m_basePosition + spinCentre + oldTarget, target - oldTarget, Vector3(1, 1, 0));
  }

  Vector3 worldTarget = limbState.m_basePosition + spinCentre + target;

  // 4. Work out control struct.
  LimbControl& control = out.control;
  control.reinit(stiffness, 0.5f * m_owner->data.normalDampingRatio, m_owner->data.normalDriveCompensation * 2.0f);
  control.setTargetPos(worldTarget, 1.0f);
  control.setControlAmount(spinControl, 1.0f);
  out.controlImportance = importance;

  if (swap)
  {
    data.targetDirection = -data.targetDirection;
  }
}

//----------------------------------------------------------------------------------------------------------------------
void LegSpin::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  feedOut.targetDirection = data.targetDirection;
  feedOut.targetDirectionImportance = in.rotationRequestImportance;
}

} // namespace eph
