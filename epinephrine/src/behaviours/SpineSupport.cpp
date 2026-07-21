// SpineSupport module implementation (ported from SpineSupportImpl.cpp).

#include "epinephrine/behaviours/SpineSupport.h"

#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/behaviours/Spine.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void SpineSupport::create(Spine* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* SpineSupport::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void SpineSupport::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  // Outputs are recomputed every frame.
  out = Outputs();

  Matrix34 rootTM = m_owner->m_owner->data.spineLimbSharedStates[m_owner->data.childIndex].m_rootTM;

  // When balancing use the desired pelvis orientation as a basic on which to calculate the target
  // chest orientation, since the actual pelvis will wobble around a fair bit during stepping, and
  // we don't want the upper body to just follow that.
  if (feedIn.targetPelvisTMImportance > 0.0f)
    rootTM.set3x3(feedIn.targetPelvisTM);

  Vector3 upperPositionWorld = in.desiredEndTranslationRelRoot;
  rootTM.transformVector(upperPositionWorld);
  Quat targetOrientation = rootTM.toQuat() * in.desiredEndRotationRelRoot;
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawMatrix(Matrix34(targetOrientation, upperPositionWorld), SCALE_DIST(0.5f));
  }

  // convert the world space orientation into a rotation delta from the current end pos
  Quat end = m_owner->m_owner->data.spineLimbSharedStates[m_owner->data.childIndex].m_endTM.toQuat();
  targetOrientation *= ~end;
  float rotImp = in.desiredEndRotationRelRootImportance;
  float transImp = in.desiredEndTranslationRelRootImportance;

  // Set the requests based on the input local space targets
  out.upperRotationRequestLocal =
    RotationRequest(targetOrientation.toRotationVector(), m_owner->data.dimensionalScaling);
  out.upperRotationRequestLocalImportance = rotImp;
  out.lowerRotationRequestLocal =
    RotationRequest(Vector3(0, 0, 0), m_owner->data.dimensionalScaling);
  out.lowerRotationRequestLocalImportance = rotImp;
  out.upperTranslationRequestLocal = TranslationRequest(
    upperPositionWorld
    - m_owner->m_owner->data.spineLimbSharedStates[m_owner->data.childIndex].m_endTM.translation(),
    m_owner->data.dimensionalScaling);
  out.upperTranslationRequestLocalImportance = transImp;
  out.lowerTranslationRequestLocal =
    TranslationRequest(Vector3(0, 0, 0), m_owner->data.dimensionalScaling);
  out.lowerTranslationRequestLocalImportance = transImp;

  // Also output the world space requests that have come to the spine, so that they can be combined in the
  // destination module, which is spineControl.
  out.upperRotationRequestWorld = m_owner->data.upperRotationRequest;
  out.upperRotationRequestWorldImportance = m_owner->data.upperRotationRequestImp;
  out.lowerRotationRequestWorld = m_owner->data.lowerRotationRequest;
  out.lowerRotationRequestWorldImportance = m_owner->data.lowerRotationRequestImp;
  out.upperTranslationRequestWorld = m_owner->data.upperTranslationRequest;
  out.upperTranslationRequestWorldImportance = m_owner->data.upperTranslationRequestImp;
  out.lowerTranslationRequestWorld = m_owner->data.lowerTranslationRequest;
  out.lowerTranslationRequestWorldImportance = m_owner->data.lowerTranslationRequestImp;
}

//----------------------------------------------------------------------------------------------------------------------
void SpineSupport::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  feedOut.rootSupportPoint =
    m_owner->m_owner->data.spineLimbSharedStates[m_owner->data.childIndex].m_rootTM.translation();
  feedOut.rootSupportPointImportance = 1.0f;
}

} // namespace eph
