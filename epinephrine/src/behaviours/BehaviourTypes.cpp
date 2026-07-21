// Shared behaviour-network POD types: out-of-line method implementations.

#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// DynamicState
//----------------------------------------------------------------------------------------------------------------------
DynamicState::DynamicState(float m)
{
  EPH_ASSERT(m > 0.0f);
  mass = m;
  positionTimesMass.setToZero();
  momentum.setToZero();
  angularMomentum.setToZero();
}

//----------------------------------------------------------------------------------------------------------------------
void DynamicState::setPosition(const Vector3& position)
{
  positionTimesMass = position * mass;
}

//----------------------------------------------------------------------------------------------------------------------
void DynamicState::setVelocity(const Vector3& velocity)
{
  momentum = velocity * mass;
}

//----------------------------------------------------------------------------------------------------------------------
void DynamicState::setAngularVelocity(const Vector3& angularVelocity)
{
  angularMomentum = angularVelocity * mass;
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 DynamicState::getPosition() const
{
  return mass ? positionTimesMass / mass : Vector3(Vector3::InitZero);
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 DynamicState::getVelocity() const
{
  return mass ? momentum / mass : Vector3(Vector3::InitZero);
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 DynamicState::getAngularVelocity() const
{
  return mass ? angularMomentum / mass : Vector3(Vector3::InitZero);
}

//----------------------------------------------------------------------------------------------------------------------
// PoseData
//----------------------------------------------------------------------------------------------------------------------
PoseData::PoseData()
{
  poseEndRelativeToRoot.identity();
  poseEndRelativeToRootVelocity.setToZero();
  poseEndRelativeToRootAngularVelocity.setToZero();
  stiffnessScale = driveCompensationScale = 0.0f;
  dampingRatioScale = 1.0f;
  gravityCompensation = 1.0f;           // Assume that we really want to reach the pose
  strengthReductionTowardsEnd = 0.0f;
}

//----------------------------------------------------------------------------------------------------------------------
// RotationRequest
//----------------------------------------------------------------------------------------------------------------------
RotationRequest::RotationRequest()
{
  debugControlAmounts.setToZero();
  imminence = -1.0f; // ensure that this gets set (e.g. use scaleFrequency(5.0f)) as it needs to be dimensionally scaled
  stiffnessScale = 1.0f;
  passOnAmount = 1.0f;
}

//----------------------------------------------------------------------------------------------------------------------
RotationRequest::RotationRequest(
  const Vector3& rot,
  const DimensionalScaling dimensionalScaling)
{
  rotation = rot;
  debugControlAmounts.setToZero();
  imminence = dimensionalScaling.scaleFrequency(5.0f);
  stiffnessScale = 1.0f;
  passOnAmount = 1.0f;
}

//----------------------------------------------------------------------------------------------------------------------
// TranslationRequest
//----------------------------------------------------------------------------------------------------------------------
TranslationRequest::TranslationRequest()
{
  debugControlAmounts.setToZero();
  imminence = -1.0f; // ensure that this gets set (e.g. use scaleFrequency(5.0f)) as it needs to be dimensionally scaled
  stiffnessScale = 1.0f;
  passOnAmount = 1.0f;
}

//----------------------------------------------------------------------------------------------------------------------
TranslationRequest::TranslationRequest(
  const Vector3& trans,
  const DimensionalScaling dimensionalScaling)
{
  translation = trans;
  debugControlAmounts.setToZero();
  imminence = dimensionalScaling.scaleFrequency(5.0f);
  stiffnessScale = 1.0f;
  passOnAmount = 1.0f;
}

//----------------------------------------------------------------------------------------------------------------------
// ProcessRequest
//----------------------------------------------------------------------------------------------------------------------
// This value is calculated to be the optimal value for an interception with a target
// it should not need to change
static const float interceptUrgencyScale = sqrtf(6.0f);

float ProcessRequest::processRequest(
  float imp,
  float imm,
  float controlStiffness,
  float passOnAmount,
  float minStiffness,
  float maxStiffness)
{
  EPH_ASSERT(imm >= 0.0f);
  const float epsilon = 1e-10f;
  imminence = imm;
  // to be overridden later in most cases
  importance = imp;

  // by accruing the urgency at each stage, we know how much left of the motion
  // we need to apply to the next stage down
  float accruedUrgency = (1.0f - imp) / (imp + epsilon);
  // The specified stiffness is never really reached in the physics engine, due to lack of coordinated motion
  // so, from tests, a scale value below works better than using a value of 1.
  const float controlStiffnessScale = 0.5f;
  float stiffness = controlStiffness * controlStiffnessScale;
  float urgencyUnclamped = interceptUrgencyScale * imm / (epsilon + stiffness);

  // if an object can't reach the target in time, it is given full urgency...
  // but we also provide a stiffnessScale here that you can use to increase the
  // parts stiffness, so it will get there in time the motion of all connected
  // objects does not need to change, regardless of if this stiffness scale is
  // applied or not, since it doesn't affect localUrgency value
  stiffnessScale = minimum(maximum(1.0f, urgencyUnclamped), maxStiffness / controlStiffness);
  if (urgencyUnclamped * stiffness <= minStiffness)
  {
    return 0.0f;
  }

  // weigh the urgency against the urgency already 'used up' higher up this pipeline
  float localUrgency = minimum(urgencyUnclamped, 1.0f);
  float importanceResult = localUrgency * localUrgency / (accruedUrgency + localUrgency + epsilon);

  // since accruedUrgency increases at each stage down, the importance reduces
  // below is same as imp = 1/(acr + 1) where acr = accruedUrgency + localUrgency/passOnAmount
  importance = passOnAmount / (epsilon + localUrgency + passOnAmount * (1.0f + accruedUrgency));

  return importanceResult;
}

//----------------------------------------------------------------------------------------------------------------------
// TargetRequest
//----------------------------------------------------------------------------------------------------------------------
TargetRequest::TargetRequest()
{
  debugControlAmounts.setToZero();
  passOnAmount = 1.0f;
  imminence = -1.0f; // ensure that this gets set (e.g. use scaleFrequency(5.0f)) as it needs to be dimensionally scaled
  stiffnessScale = 1.0f;
  lookOutOfRangeWeight = 1.0f; // by default you can look the entire range
}

//----------------------------------------------------------------------------------------------------------------------
TargetRequest::TargetRequest(
  const Vector3& t,
  const DimensionalScaling dimensionalScaling)
{
  target = t;
  debugControlAmounts.setToZero();
  passOnAmount = 1.0f;
  imminence = dimensionalScaling.scaleFrequency(5.0f);
  stiffnessScale = 1.0f;
  lookOutOfRangeWeight = 1.0f; // by default you can look the entire range
}

//----------------------------------------------------------------------------------------------------------------------
// DirectionRequest
//----------------------------------------------------------------------------------------------------------------------
DirectionRequest::DirectionRequest()
{
  debugControlAmounts.setToZero();
  imminence = -1.0f; // ensure that this gets set (e.g. use scaleFrequency(5.0f)) as it needs to be dimensionally scaled
  stiffnessScale = 1.0f;
  passOnAmount = 1.0f;
}

//----------------------------------------------------------------------------------------------------------------------
DirectionRequest::DirectionRequest(
  const Vector3& controlLocal,
  const Vector3& referenceWorld,
  const DimensionalScaling dimensionalScaling)
{
  this->controlDirLocal = controlLocal;
  this->referenceDirWorld = referenceWorld;
  debugControlAmounts.setToZero();
  imminence = dimensionalScaling.scaleFrequency(5.0f);
  stiffnessScale = 1.0f;
  passOnAmount = 1.0f;
}

//----------------------------------------------------------------------------------------------------------------------
// EndConstraintControl
//----------------------------------------------------------------------------------------------------------------------
EndConstraintControl::EndConstraintControl()
{
  initialise(DimensionalScaling());
}

//----------------------------------------------------------------------------------------------------------------------
void EndConstraintControl::initialise(const DimensionalScaling& scaling)
{
  // defaults
  targetShapeID = -1;       // if no actor has been selected (-1), then any actor close enough will be grabbed
  // first Bit is xAxis (normal), 2nd is yAxis (hand forward direction), and 3rd Bit the zAxis (hand left)
  lockedLinearDofs = (1 << 0) | (1 << 1) | (1 << 2); // all linear dofs are locked
  lockedAngularDofs = (1 << 0) | (1 << 1) | (1 << 2); // all angular dofs are locked
  createDistance = scaling.scaleDist(0.1f); // metres
  destroyDistance = scaling.scaleDist(0.2f); // metres
  startOrientationAngle = degreesToRadians(120.0f);
  stopOrientationAngle = degreesToRadians(150.0f);
  desiredTM = Matrix34Identity(); // not meaningful really until a grab is actually activated
  disableCollisions = true; // disable collisions between connected parts
  constrainOnContact = false;
  useCheatForces = false;
  disableAngularDofsUntilHanging = true;
}

//----------------------------------------------------------------------------------------------------------------------
void EndConstraintControl::setDesiredOrientation(Matrix34& desTM)
{
  desiredTM = desTM;
}

//----------------------------------------------------------------------------------------------------------------------
void EndConstraintControl::setTargetShapeID(int64_t actorID)
{
  targetShapeID = actorID;
}

//----------------------------------------------------------------------------------------------------------------------
void EndConstraintControl::setDisableCollisions(bool disable)
{
  disableCollisions = disable;
}

} // namespace eph
