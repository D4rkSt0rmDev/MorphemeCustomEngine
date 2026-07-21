// LookBehaviourInterface module implementation (ported from
// LookBehaviourInterfaceImpl.cpp).

#include "epinephrine/behaviours/LookBehaviourInterface.h"

#include "epinephrine/behaviours/MyNetwork.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

namespace
{

//----------------------------------------------------------------------------------------------------------------------
bool shouldLook(const LookBehaviourInterface::Params& params, const MyNetwork& network)
{
  if (!params.ignoreDirectionWhenOutOfRange)
    return true;

  // Calculate pitch and yaw from pelvis position and front direction to look target.
  Vector3 targetPositionInCharacterSpace = params.lookPosition;
  network.data.spineLimbSharedStates[0].m_rootTM.inverseTransformVector(targetPositionInCharacterSpace);
  Quat rotationFromForwardToTarget;
  rotationFromForwardToTarget.forRotation(Vector3XAxis(), targetPositionInCharacterSpace);
  const Vector3 eulerXYZ = rotationFromForwardToTarget.toEulerXYZ();

  const float targetPitch = eulerXYZ.z;
  const float targetYaw = eulerXYZ.y;

  const float yawMin = degreesToRadians(params.targetYawRight);
  const float yawMax = degreesToRadians(params.targetYawLeft);
  const float pitchMin = degreesToRadians(params.targetPitchDown);
  const float pitchMax = degreesToRadians(params.targetPitchUp);

  return valueInRange(targetYaw, yawMin, yawMax) && valueInRange(targetPitch, pitchMin, pitchMax);
}

} // anonymous namespace

//----------------------------------------------------------------------------------------------------------------------
void LookBehaviourInterface::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* LookBehaviourInterface::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void LookBehaviourInterface::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  out.targetImportance = 0.0f;

  if (shouldLook(params, *m_owner))
  {
    // optimal is head's stiffness / interceptUrgencyScale, see ProcessRequest::processRequest
    TargetRequest request(params.lookPosition, SCALING_SOURCE);
    request.passOnAmount = params.wholeBodyLook;
    request.stiffnessScale = 1.0f;
    out.target = request;
    out.targetImportance = params.lookWeight;
  }
}

} // namespace eph
