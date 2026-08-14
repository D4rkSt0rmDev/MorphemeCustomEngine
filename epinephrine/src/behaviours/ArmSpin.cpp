// ArmSpin module implementation (ported from ArmSpinImpl.cpp and Helpers/Spin.h).

#include "epinephrine/behaviours/ArmSpin.h"

#include "epinephrine/behaviours/Arm.h"
#include "epinephrine/behaviours/LimbSharedState.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/math/MathUtils.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// Calculate torque required to get to requested rotation within requested time.
Vector3 getRequiredNormalisedTorque(
  Vector3& torque,
  const MyNetwork* network,
  const RotationRequest& rotationRequest,
  float spinWeightLateral,
  float spinWeightUp,
  float spinWeightForward,
  float spinAmount,
  const ArmAndLegLimbSharedState& limbState,
  const DimensionalScaling& scaling,
  float timeStep,
  float maxNormalTorque,
  DebugInterface* pDebugDrawInst)
{
  const LimbTransform& root = limbState.m_rootTM;
  Vector3 targetRootAngularVel = rotationRequest.rotation * rotationRequest.imminence;
  Vector3 spineAngVel = network->data.spineLimbSharedStates[0].m_dynamicState.getAngularVelocity();
  // This value below is close to correct, so shouldn't be used to adjust the spin characteristics
  float bodyInertia = scaling.scaleInertia(12.0f);

  Vector3 requiredTorque = -(targetRootAngularVel - spineAngVel) * bodyInertia * rotationRequest.imminence;
  // 0.3 below is 4/12 which is the coefficient for inertia for a rod spinning around its centre,
  // an approximation of a rotating arm, e.g. if inertia is 0.3 * radius^2 * mass then scaledLimbMass
  // is 0.1*mass.
  float scaledLimbMass = 0.3f * limbState.m_dynamicState.mass;
  Vector3 targetTotalTorque = requiredTorque + torque;

  // Convert to local space, scale by local space weights, convert back to world space
  Vector3 adjustedTotalTorque(0.0f, 0.0f, 0.0f);
  adjustedTotalTorque += root.rightDirection() * root.rightDirection().dot(targetTotalTorque) * spinWeightLateral;
  adjustedTotalTorque += root.upDirection() * root.upDirection().dot(targetTotalTorque) * spinWeightUp;
  adjustedTotalTorque += root.frontDirection() * root.frontDirection().dot(targetTotalTorque) * spinWeightForward;
  targetTotalTorque = adjustedTotalTorque;

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(limbState.m_basePosition, targetRootAngularVel, Vector3(1, 0, 0));
    pDebugDrawInst->drawVector(
      limbState.m_basePosition, torque / (bodyInertia * rotationRequest.imminence), Vector3(1, 1, 0));
  }

  // This smoothing is akin to the strength of the windmill, this is the parameter to tweak
  float smoothTime = 1.0f / scaling.scaleFrequency(12.0f); // Default value
  if (spinAmount > 0.0f)
    smoothTime = 1.0f / spinAmount;
  smoothExponential(torque, timeStep, targetTotalTorque, smoothTime);
  // Damp the energy of the system, this (and clamping) stops the speeds from going higher and higher
  float spinDamping = scaling.scaleDamping(1.0f);
  torque /= 1.0f + spinDamping * timeStep;
  // Stop torque from getting higher than the limb is able to achieve
  torque.clampMagnitude(maxNormalTorque * scaledLimbMass);

  // We return unsmoothed torque here, as the smoothing represents what is done in the soft joints,
  // so we don't want to smooth twice
  return targetTotalTorque / scaledLimbMass;
}

//----------------------------------------------------------------------------------------------------------------------
// Convert torque to a radius, stiffness and an angular speed:
void scaleParametersProportionallyFromTorque(
  float& angSpeed,
  float& radius,
  float& stiffness,
  float normalisedTorque,
  float normalStiffness,
  const DimensionalScaling& scaling)
{
  // the maximums are what is passed in. Clamp to avoid div by zero
  float maxAngSpeed = maximum(angSpeed, scaling.scaleAngVel(0.01f));
  float maxRadius = radius;
  float maxStiffness = maximum(stiffness, scaling.scaleStiffness(0.01f));

  // This is the formula: radius*radius * angSpeed * stiffness = normalisedTorque;
  // But we need angSpeed and stiffness to coincide, so angspeed never gets too fast for stiffness
  // therefore angspeed*stiffness must hit a max at maxangspeed * maxstiffness
  float maxAngSpeedTimesStiffness = maxAngSpeed * maxStiffness;
  // and equivalently for radius*radius
  float maxRadiusSqr = maxRadius * maxRadius;

  // Now it should be clear that we need to square root normalised torque in order to get a
  // speedTimesStrength and a radius*radius. Here are the formulas:
  float angSpeedTimesStiffness = fastSqrt(normalisedTorque * maxAngSpeedTimesStiffness / maxRadiusSqr);
  float radiusSqr              = fastSqrt(normalisedTorque * maxRadiusSqr / maxAngSpeedTimesStiffness);

  // so set the clamped radius
  radius = minimum(sqrtf(radiusSqr), maxRadius);

  // and get the clamped target angular velocity and strength
  // How do we do this? Well, same technique again, to give the max strength when at the max angular velocity
  angSpeed  = fastSqrt(angSpeedTimesStiffness * maxAngSpeed  / maxStiffness);
  stiffness = fastSqrt(angSpeedTimesStiffness * maxStiffness / maxAngSpeed);

  // now clamp. Since they have been scaled in proportion they should both clamp in the same circumstances
  angSpeed  = minimum(angSpeed, maxAngSpeed);
  stiffness = minimum(stiffness, maxStiffness);

  // 3. Convert the strength into a stiffness and importance:
  // use importance up until normalStiffness, as done elsewhere, gives a nice balance between
  // relinquishing control and taking full control
  if (stiffness < normalStiffness)
  {
    // This sqr accounts for the fact that importance blends the strength, which is the square of the stiffness
    float radiusScale = sqr(stiffness / normalStiffness);
    stiffness = normalStiffness;

    // artificially reduce radius to avoid wobble problems, there should be a small reduction anyway
    // due to importance being kept high
    radius *= maximum(0.0f, (2.0f * radiusScale) - 1.0f);
  }
}

//----------------------------------------------------------------------------------------------------------------------
void ArmSpin::create(Arm* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* ArmSpin::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void ArmSpin::entry()
{
}

//----------------------------------------------------------------------------------------------------------------------
void ArmSpin::update(float timeStep, DebugInterface* pDebugDrawInst)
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

  const ArmAndLegLimbSharedState& limbState = m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex];

  bool shouldSpin = true;
  if (limbState.m_isConstrained)
  {
    shouldSpin = false;
  }
  // don't swing when in contact unless specifically required to
  // (the reference reads this from the Arm's isBodyBarFeetContacting input; this port reads it
  // straight from the bodyFrame feedback input as Arm doesn't carry that input yet)
  if (!in.ignoreContacts && m_owner->m_owner->bodyFrame.feedIn.isBodyBarFeetContacting)
  {
    shouldSpin = false;
  }
  if (importance == 0.0f || limbState.m_isConstrained)
  {
    shouldSpin = false;
  }
  // don't spin if spin amount is zero.
  if (spinAmount == 0.0f)
  {
     shouldSpin = false;
  }

  // don't try and spin if hand is constrained
  if (shouldSpin == false)
  {
    // Reset state data
    data.targetDirection.setToZero();
    data.targetTorque.setToZero();
    return;
  }
  const LimbTransform& rootTM = limbState.m_rootTM;
  Vector3 shoulderPos = limbState.m_reachLimit.m_transform.translation();
  bool useParams = in.spinParamsImportance > 0.0f;
  bool swap = false;
  bool isRight = (shoulderPos - rootTM.translation()).dot(rootTM.rightDirection()) > 0.0f;
  // This coordinates the control between the limbs
  if (!useParams || in.spinParams.synchronised) // Default to synchronised
  {
    if (in.combinedTargetDirectionImportance)
    {
      data.targetDirection = in.combinedTargetDirection;
      bool spinInPhase = in.armsSpinInPhase;
      if (!spinInPhase && isRight)
      {
        swap = true;
        data.targetDirection = -data.targetDirection;
      }
    }
  }

  // These will be spin attributes:
  float lateralOffset = SCALE_DIST(0.3f);
  float upOffset = SCALE_DIST(0.0f);
  float forwardOffset = SCALE_DIST(0.2f);
  float radius = SCALE_DIST(0.6f);
  float angSpeed = SCALE_ANGVEL(14.0f);
  float spinOutwardsDistanceWhenBehind = SCALE_DIST(0.3f);
  float compensationScale = 1.0f;
  float strengthReductionTowardsEnd = 0.5f;

  if (useParams)
  {
    const SpinParameters& spinParams = in.spinParams;
    lateralOffset = spinParams.spinCentreLateral;
    upOffset      = spinParams.spinCentreUp;
    forwardOffset = spinParams.spinCentreForward;
    radius = spinParams.maxRadius;
    angSpeed = spinParams.maxAngSpeed;
    spinOutwardsDistanceWhenBehind = spinParams.spinOutwardsDistanceWhenBehind;
    compensationScale = spinParams.spinArmControlCompensationScale;
    strengthReductionTowardsEnd = spinParams.strengthReductionTowardsEnd;
  }
  // This is then used to position the centre of the spin
  Vector3 spinCentre = rootTM.rightDirection() * lateralOffset * (isRight ? 1.0f : -1.0f);
  spinCentre += rootTM.upDirection() * upOffset + rootTM.frontDirection() * forwardOffset;

  // Need to initialise the state data. TODO: not sure if this is necessary, it might fall out more naturally
  if (data.targetDirection.magnitudeSquared() == 0.0f)
  {
    data.targetDirection =
      vNormalise(limbState.m_endTM.translation() - (shoulderPos + spinCentre));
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
  // This is just a unitless constant which extends the arms outwards when doing large spins
  // it is about right, so doesn't really need to be adjusted
  const float outwardScaleWithRadius = 0.3f;
  Vector3 reachDir = vNormalise(spinCentre);
  Vector3 offset = torqueDir * torqueDir.dot(reachDir) * radius * outwardScaleWithRadius;

  // Push hands out when they go back
  float backward = 0.5f * (1.0f - rootTM.frontDirection().dot(data.targetDirection));
  target += rootTM.rightDirection() * (backward * spinOutwardsDistanceWhenBehind) * (isRight ? 1.0f : -1.0f);

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(shoulderPos, spinCentre, Vector3(0.7f, 0.5f, 0.0f));
    pDebugDrawInst->drawPoint(shoulderPos, SCALE_DIST(0.1f), Vector3(1, 0, 0));
    pDebugDrawInst->drawVector(shoulderPos + spinCentre + offset, oldTarget, Vector3(1, 1, 1));
    pDebugDrawInst->drawVector(shoulderPos + spinCentre + offset + oldTarget, target - oldTarget, Vector3(1, 1, 0));
  }

  Vector3 worldTarget = shoulderPos + spinCentre + offset + target;

  // 4. Work out control struct.
  LimbControl& control = out.control;
  control.reinit(
    stiffness,
    0.5f * m_owner->data.normalDampingRatio,
    m_owner->data.normalDriveCompensation * compensationScale);

  control.setExpectedRootForTarget(
    rootTM, 1,
    Vector3(0.0f, 0.0f, 0.0f),
    limbState.m_rootData.angularVelocity);

  control.setTargetPos(worldTarget, 1.0f);
  control.setControlAmount(spinControl, 1.0f);
  control.setStrengthReductionTowardsEnd(strengthReductionTowardsEnd);
  out.controlImportance = importance;

  if (swap)
  {
    data.targetDirection = -data.targetDirection;
  }
}

//----------------------------------------------------------------------------------------------------------------------
void ArmSpin::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  feedOut.targetDirectionImportance = 0.0f;

  // don't try and spin if hand is constrained
  if (m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex].m_isConstrained)
  {
    return;
  }
  feedOut.targetDirection = data.targetDirection;
  feedOut.targetDirectionImportance = in.rotationRequestImportance;
}

} // namespace eph
