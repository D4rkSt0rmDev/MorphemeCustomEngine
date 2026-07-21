// HeadSupport module implementation (ported from HeadSupportImpl.cpp).

#include "epinephrine/behaviours/HeadSupport.h"

#include "epinephrine/behaviours/Head.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void HeadSupport::create(Head* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* HeadSupport::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void HeadSupport::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  // Outputs are recomputed every frame.
  out = Outputs();

  if (m_owner->in.chestControlledAmount > 0.0f)
  {
    const float supportImportance = 1.0f;
    LimbControl& control = out.control;
    control.reinit(m_owner->data.normalStiffness, m_owner->data.normalDampingRatio, m_owner->data.normalDriveCompensation);
    // Use the default pose as a basic support pose, but allow other things to request other orientations
    Quat rootQuat = m_owner->m_owner->data.headLimbSharedStates[m_owner->data.childIndex].m_rootTM.toQuat();
    Quat targetEndQ =
      rootQuat * m_owner->m_owner->data.defaultPoseEndsRelativeToRoot[m_owner->data.limbNetworkIndex].toQuat();
    float desiredImportance = in.desiredHeadRelChestOrientationImportance;
    if (desiredImportance > 0.0f)
    {
      Quat desiredQ = rootQuat * in.desiredHeadRelChestOrientation;
      targetEndQ.slerp(desiredQ, desiredImportance);
    }
    control.setTargetOrientation(targetEndQ, supportImportance);
    // We don't actually care where the head is, so long as the direction is right, but set the
    // position with a low weight so that debugging is less confusing.
    control.setTargetPos(m_owner->m_owner->data.headLimbSharedStates[m_owner->data.childIndex].m_endTM.translation(),
      supportImportance * 0.001f);
    control.setGravityCompensation(1.0f);
    control.setImplicitStiffness(0.5f);
    control.setControlAmount(supportControl, 1.0f);
    // Note, we don't set control.setInSupport because that makes it support the root with the end
    out.controlImportance = supportImportance;
  }
}

} // namespace eph
