// LimbControl: control packet produced by behaviour modules to drive a limb.

#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{
static const float minWeighting = 1e-8f;

//----------------------------------------------------------------------------------------------------------------------
LimbControl::LimbControl()
{
  reinit(0.0f, 0.0f, 0.0f);
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::reinit(float stiffness, float dampingRatio, float driveCompensation)
{
  EPH_ASSERT(stiffness >= 0.0f);
  EPH_ASSERT(dampingRatio >= 0.0f);
  EPH_ASSERT(driveCompensation >= 0.0f);
  // Relationship between strength and stiffness, and between damping and damping ratio, come from
  // standard results on damped harmonic oscillators (e.g. look up critically damped spring). Note
  // that stiffness is the (undamped) natural frequency of the spring (often called w0).
  m_strength = sqr(stiffness);
  m_damping = 2.0f * dampingRatio * stiffness;

  m_driveCompensation = driveCompensation;
  m_weightedPositionWeight = 0.0f;
  m_weightedOrientationWeight = 0.0f;
  m_weightedTargetPosition.setToZero();
  m_weightedTargetOrientation.identity();
  m_weightedTargetNormal.setToZero();
  m_weightedNormalWeight = 0.0f;
  m_endSupportAmount = 0.0f;
  m_rootSupportedAmount = 0.0f;
  m_endFrictionScale = 1.0f;
  m_implicitStiffness = 0.0f;
  m_skinWidthIncrease = 0.0f;
  m_weightedGravityCompensation = 0.0f;
  m_weightedSupportForceMultipler = m_strength;
  m_softLimitStiffnessScale = 1.0f;
  m_weightedRootPositionWeight = 0.0f;
  m_weightedRootOrientationWeight = 0.0f;
  m_weightedRootTargetPosition.setToZero();
  m_weightedRootTargetOrientation.identity();
  m_weightedLocalNormal.set(m_strength, 0, 0);

  m_weightedRootTargetVelocity.setToZero();
  m_weightedRootTargetAngularVelocity.setToZero();
  m_weightedTargetVelocity.setToZero();
  m_weightedTargetAngularVelocity.setToZero();

  m_collisionGroupIndex = -1.0f;
  m_debugControlAmounts.setToZero();
  m_targetDeltaStep = 1.0f;
  m_useIncrementalIK = 1.0f;
  m_swivelAmount = 0.0f;
  m_strengthReductionTowardsEnd = 0.0f;
}

//----------------------------------------------------------------------------------------------------------------------
LimbControl::LimbControl(float stiffness, float dampingRatio, float driveCompensation)
{
  reinit(stiffness, dampingRatio, driveCompensation);
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setDamping(float damping)
{
  m_damping = damping;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setControlAmount(uint32_t controlType, float amount)
{
  m_debugControlAmounts.setControlAmount(controlType, amount);
}

//----------------------------------------------------------------------------------------------------------------------
const LimbControlAmounts* LimbControl::getControlAmounts() const
{
  return &m_debugControlAmounts;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setTargetPos(
  const Vector3& targetPos,
  float positionWeight,
  const Vector3& velocityOfTargetPos)
{
  EPH_ASSERT(targetPos.isValid());
  EPH_ASSERT(velocityOfTargetPos.isValid());
  EPH_ASSERT(m_strength >= 0.0f);
  m_weightedPositionWeight = positionWeight * m_strength;
  m_weightedTargetPosition = targetPos * m_weightedPositionWeight;
  m_weightedTargetVelocity = velocityOfTargetPos * positionWeight * m_damping;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setTargetNormal(
  const Vector3& targetNormal,
  float normalWeight,
  const Vector3& angularVelocityOfTargetNormal,
  const Vector3& localNormalVector)
{
  EPH_ASSERT(normalWeight == 0.0f || targetNormal.isValid());
  EPH_ASSERT(normalWeight == 0.0f || angularVelocityOfTargetNormal.isValid());
  EPH_ASSERT(m_strength >= 0.0f);
  m_weightedNormalWeight = normalWeight * m_strength;
  m_weightedTargetNormal = targetNormal * m_weightedNormalWeight;
  m_weightedTargetAngularVelocity = angularVelocityOfTargetNormal * normalWeight * m_damping;
  m_weightedLocalNormal = localNormalVector * m_weightedNormalWeight;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setTargetOrientation(
  const Matrix34& targetOrientation,
  float orientWeight,
  const Vector3& angularVelocityOfTargetOrientation)
{
  EPH_ASSERT(orientWeight == 0.0f || targetOrientation.isValidTM(0.05f));
  EPH_ASSERT(orientWeight == 0.0f || angularVelocityOfTargetOrientation.isValid());
  EPH_ASSERT(m_strength >= 0.0f);
  m_weightedOrientationWeight = orientWeight * m_strength;
  m_weightedTargetOrientation = targetOrientation.toQuat() * m_weightedOrientationWeight;
  m_weightedTargetAngularVelocity = angularVelocityOfTargetOrientation * orientWeight * m_damping;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setTargetOrientation(
  const Quat& targetOrientation, float orientWeight,
  const Vector3& angularVelocityOfTargetOrientation)
{
  EPH_ASSERT(orientWeight == 0.0f || targetOrientation.isNormal());
  EPH_ASSERT(orientWeight == 0.0f || angularVelocityOfTargetOrientation.isValid());
  EPH_ASSERT(m_strength >= 0.0f);
  m_weightedOrientationWeight = orientWeight * m_strength;
  m_weightedTargetOrientation = targetOrientation * m_weightedOrientationWeight;
  m_weightedTargetAngularVelocity = angularVelocityOfTargetOrientation * orientWeight * m_damping;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setExpectedRootPosForTarget(
  const Vector3& rootTargetPos,
  float rootPositionWeight,
  const Vector3& velocityOfRootTarget)
{
  EPH_ASSERT(rootPositionWeight == 0.0f || velocityOfRootTarget.isValid());
  EPH_ASSERT(m_strength >= 0.0f);
  m_weightedRootPositionWeight = rootPositionWeight * m_strength;
  m_weightedRootTargetPosition = rootTargetPos * m_weightedRootPositionWeight;
  float rootTargetVelWeight = rootPositionWeight * m_damping;
  m_weightedRootTargetVelocity = velocityOfRootTarget * rootTargetVelWeight;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setExpectedRootOrientationForTarget(
  const Quat& rootTargetOrientation,
  float rootOrientationWeight,
  const Vector3& angularVelocityOfRootTarget)
{
  EPH_ASSERT(rootOrientationWeight == 0.0f || angularVelocityOfRootTarget.isValid());
  EPH_ASSERT(m_strength >= 0.0f);
  m_weightedRootOrientationWeight = rootOrientationWeight * m_strength;
  m_weightedRootTargetOrientation = rootTargetOrientation * m_weightedRootOrientationWeight;
  float rootTargetVelWeight = rootOrientationWeight * m_damping;
  m_weightedRootTargetAngularVelocity = angularVelocityOfRootTarget * rootTargetVelWeight;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setExpectedRootForTarget(
  const Matrix34& rootTarget,
  float rootTargetWeight,
  const Vector3& velocityOfRootTarget,
  const Vector3& angularVelocityOfRootTarget)
{
  setExpectedRootPosForTarget(rootTarget.translation(), rootTargetWeight, velocityOfRootTarget);
  setExpectedRootOrientationForTarget(rootTarget.toQuat(), rootTargetWeight, angularVelocityOfRootTarget);
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 LimbControl::getExpectedRootPosForTarget() const
{
  return m_weightedRootTargetPosition / (m_weightedRootPositionWeight + 1e-10f);
}

//----------------------------------------------------------------------------------------------------------------------
Quat LimbControl::getExpectedRootOrientationForTarget() const
{
  Quat rootTargetOrient;
  if (m_weightedRootOrientationWeight)
    rootTargetOrient.normalise(m_weightedRootTargetOrientation);
  else
    rootTargetOrient.setXYZW(0, 0, 0, 1);
  return rootTargetOrient;
}

//----------------------------------------------------------------------------------------------------------------------
Matrix34 LimbControl::getExpectedRootForTarget() const
{
  return Matrix34(getExpectedRootOrientationForTarget(), getExpectedRootPosForTarget());
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setTargetDeltaStep(float w)
{
  m_targetDeltaStep = w;
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getTargetDeltaStep() const
{
  return m_targetDeltaStep;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setStrengthReductionTowardsEnd(float reduction)
{
  m_strengthReductionTowardsEnd = reduction;
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getStrengthReductionTowardsEnd() const
{
  return m_strengthReductionTowardsEnd;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setCollisionGroupIndex(float index)
{
  m_collisionGroupIndex = index;
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getCollisionGroupIndex() const
{
  return m_collisionGroupIndex;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setEndSupportAmount(float endSupportAmount)
{
  m_endSupportAmount = endSupportAmount;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setRootSupportedAmount(float rootSupportedAmount)
{
  m_rootSupportedAmount = rootSupportedAmount;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setEndFrictionScale(float endFrictionScale)
{
  m_endFrictionScale = endFrictionScale;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setImplicitStiffness(float implicitStiffness)
{
  m_implicitStiffness = implicitStiffness;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setSkinWidthIncrease(float skinWidthIncrease)
{
  m_skinWidthIncrease = skinWidthIncrease;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setGravityCompensation(float gravityCompensation)
{
  // allow GC > 1 as it's just a clamp
  EPH_ASSERT(gravityCompensation >= 0.0f);
  EPH_ASSERT(m_strength >= 0.0f);
  m_weightedGravityCompensation = gravityCompensation * m_strength;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setSupportForceMultiplier(float supportForceMultipler)
{
  EPH_ASSERT(m_strength >= 0.0f);
  m_weightedSupportForceMultipler = supportForceMultipler * m_strength;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setSoftLimitStiffnessScale(float softLimitStiffnessScale)
{
  m_softLimitStiffnessScale = softLimitStiffnessScale;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setSwivelAmount(float swivelAmount)
{
  EPH_ASSERT(-1.0f <= swivelAmount && swivelAmount <= 1.0f);
  m_swivelAmount = swivelAmount;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbControl::setUseIncrementalIK(bool useIncrementalIK)
{
  m_useIncrementalIK = (useIncrementalIK) ? 1.0f : 0.0f;
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 LimbControl::getTargetPos() const
{
  return m_weightedTargetPosition / (m_weightedPositionWeight + minWeighting);
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 LimbControl::getTargetNormal() const
{
  return m_weightedNormalWeight ? vNormalise(m_weightedTargetNormal) : Vector3(1, 0, 0);
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 LimbControl::getLocalNormalVector() const
{
  return m_weightedNormalWeight ? vNormalise(m_weightedLocalNormal) : Vector3(1, 0, 0);
}

//----------------------------------------------------------------------------------------------------------------------
Quat LimbControl::getTargetOrientation() const
{
  Quat quat;
  if (m_weightedOrientationWeight)
    quat.normalise(m_weightedTargetOrientation);
  else
    quat.setXYZW(0, 0, 0, 1);
  return quat;
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 LimbControl::getTargetsVelocity() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_weightedTargetVelocity * m_strength / (m_weightedPositionWeight * m_damping + minWeighting);
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 LimbControl::getTargetsAngularVelocity() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_weightedTargetAngularVelocity * m_strength / (m_weightedOrientationWeight * m_damping + minWeighting);
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 LimbControl::getRootsVelocity() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_weightedRootTargetVelocity * m_strength / (m_weightedRootPositionWeight * m_damping + minWeighting);
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 LimbControl::getRootsAngularVelocity() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_weightedRootTargetAngularVelocity * m_strength /
    (m_weightedRootOrientationWeight * m_damping + minWeighting);
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getPositionWeight() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_weightedPositionWeight / (m_strength + minWeighting);
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getRootPositionWeight() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_weightedRootPositionWeight / (m_strength + minWeighting);
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getRootOrientationWeight() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_weightedRootOrientationWeight / (m_strength + minWeighting);
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getNormalWeight() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_weightedNormalWeight / (m_strength + minWeighting);
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getOrientationWeight() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_weightedOrientationWeight / (m_strength + minWeighting);
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getStrength() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_strength;
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getDamping() const
{
  return m_damping;
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getStiffness() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return sqrtf(m_strength);
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getDampingRatio() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_damping / (2.0f * sqrtf(m_strength));
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getDriveCompensation() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_driveCompensation; // this is so the compensation adds/blends just like the stiffness does
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getEndSupportAmount() const
{
  return m_endSupportAmount;
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getRootSupportedAmount() const
{
  return m_rootSupportedAmount;
}

//----------------------------------------------------------------------------------------------------------------------
bool LimbControl::getStrongFrictionDisabled() const
{
  return false;
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getEndFrictionScale() const
{
  return m_endFrictionScale;
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getImplicitStiffness() const
{
  return m_implicitStiffness;
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getSkinWidthIncrease() const
{
  return m_skinWidthIncrease;
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getGravityCompensation() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_weightedGravityCompensation / (m_strength + minWeighting);
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getSupportForceMultiplier() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_weightedSupportForceMultipler / (m_strength + minWeighting);
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getSoftLimitStiffnessScale() const
{
  EPH_ASSERT(m_strength >= 0.0f);
  return m_softLimitStiffnessScale;
}

//----------------------------------------------------------------------------------------------------------------------
float LimbControl::getSwivelAmount() const
{
  return m_swivelAmount;
}

//----------------------------------------------------------------------------------------------------------------------
bool LimbControl::getUseIncrementalIK() const
{
  return m_useIncrementalIK > 0.0f;
}

} // namespace eph
