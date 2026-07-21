// HeadPoint module implementation (ported from HeadPointImpl.cpp).

#include "epinephrine/behaviours/HeadPoint.h"

#include "epinephrine/behaviours/Head.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void HeadPoint::create(Head* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* HeadPoint::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void HeadPoint::entry()
{
}

//----------------------------------------------------------------------------------------------------------------------
void HeadPoint::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  data.process.importance = 0.0f;
  out.controlImportance = 0.0f;
  if (in.targetImportance == 0.0f)
  {
    data.headTM.translation().setToZero();
    return; // nothing to do
  }

  // by default use the target that came in; this input is fed (via the head's eyes module) by the
  // Look behaviour and, eventually, environment awareness.
  const Vector3 pointTarget = in.target.target;
  // we want the chest to rotate so the comfy head pose will face the target; the false at the end
  // means point doesn't give up control
  float pointTargetImportance = data.process.processRequest(
    in.targetImportance, in.target.imminence, m_owner->data.normalStiffness,
    in.target.passOnAmount, 0.0f, m_owner->m_owner->data.normalStiffness * in.target.stiffnessScale);

  if (pointTargetImportance)
  {
    // What to do with the roll of the head? well if its near vertical then try and keep it so,
    // otherwise blend towards matching the roll of the chest.
    const LimbTransform& chestTM = m_owner->m_owner->data.headLimbSharedStates[m_owner->data.childIndex].m_rootTM;
    const Vector3 chestUp = chestTM.upDirection();
    const float toChestUpBlend = minimum(1.0f - chestUp.dot(m_owner->m_owner->data.up), 1.0f);

    const LimbTransform& end = m_owner->m_owner->data.headLimbSharedStates[m_owner->data.childIndex].m_endTM;
    Matrix34 comfyHeadWorldSpace;
    comfyHeadWorldSpace.multiply(m_owner->m_owner->data.defaultPoseEndsRelativeToRoot[m_owner->data.limbNetworkIndex],
      m_owner->m_owner->data.headLimbSharedStates[m_owner->data.childIndex].m_rootTM);
    const float stiffness = data.process.stiffnessScale * m_owner->data.normalStiffness;

    // using this (rather than currentHeadPos) reduces feedback effects when target near to head
    Vector3 pointDir = pointTarget - comfyHeadWorldSpace.translation();
    const float distanceToSingularity = pointDir.normaliseGetLength();
    const float dontPointRadius = SCALE_DIST(0.1f);
    if (distanceToSingularity > dontPointRadius) // only move the head if the target is outside this radius
    {
      Quat quat;
      quat.forRotation(data.headTM.frontDirection(), pointDir);
      data.headTM.multiply3x3(Matrix34(quat));
      Vector3 mildSingularity = chestUp * toChestUpBlend + m_owner->m_owner->data.up * (1.0f - toChestUpBlend);
      mildSingularity += chestTM.frontDirection() * 0.2f;
      mildSingularity.normalise();

      // now decide how much to use the quaternion version, based on how close we are to the
      // singularity where mildSingularity and pointDir are parallel
      float blend = 1.0f - fabsf(mildSingularity.dot(pointDir)); // i.e. 0 to 1
      const float headAlertnessScale = 2.0f; // higher moves faster when target is up/down, looks weird if too fast (feedback cycle)
      blend = minimum(blend * headAlertnessScale, 1.0f);
      Vector3 headUp = data.headTM.upDirection() * (1.0f - blend) + mildSingularity * blend;
      headUp.fastNormalise();

      data.headTM.createFromForwardAlignedByUp(pointDir, headUp, end.translation());
    }

    LimbControl& control = out.control;
    control.reinit(
      stiffness,
      m_owner->data.normalDampingRatio,
      m_owner->data.normalDriveCompensation);

    // Don't set a target position because it tends to conflict with the target orientation, and if
    // it's not high enough it pulls the head down and makes it tilt. Also don't set it as other
    // modules want to set the position at the same time, e.g. the cushion/avoid modules (not ported).
    control.setTargetOrientation(data.headTM, 2.0f);
    control.setGravityCompensation(1.0f);
    control.setControlAmount(pointControl, 1.0f);
    out.controlImportance = pointTargetImportance;

    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawMatrix(end, SCALE_DIST(0.5f));
      pDebugDrawInst->drawMatrix(data.headTM, SCALE_DIST(1.5f));
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void HeadPoint::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  feedOut.rootRotationRequestImportance = 0.0f;

  if (data.headTM.translation().magnitudeSquared() == 0.0f)
  {
    data.headTM = m_owner->m_owner->data.headLimbSharedStates[m_owner->data.childIndex].m_endTM;
  }

  if (data.process.importance)
  {
    // get comfortable head transform
    Matrix34 comfyHeadWorldSpace;
    comfyHeadWorldSpace.multiply3x3(
      m_owner->m_owner->data.defaultPoseEndsRelativeToRoot[m_owner->data.limbNetworkIndex],
      m_owner->m_owner->data.headLimbSharedStates[m_owner->data.childIndex].m_rootTM);

    // create relative rotation from comfy pose to desired pose
    const Quat toTarget = data.headTM.toQuat() * ~comfyHeadWorldSpace.toQuat();

    // request this rotation
    RotationRequest request(toTarget.toRotationVector(), SCALING_SOURCE);
    request.imminence = in.target.imminence;
    request.stiffnessScale = in.target.stiffnessScale;
    request.passOnAmount = in.target.passOnAmount; // this makes the pelvis move less

    feedOut.rootRotationRequest = request;
    feedOut.rootRotationRequestImportance = data.process.importance;
  }
}

} // namespace eph
