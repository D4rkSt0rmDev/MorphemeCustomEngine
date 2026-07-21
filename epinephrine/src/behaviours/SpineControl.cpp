// SpineControl module implementation (ported from SpineControlImpl.cpp).

#include "epinephrine/behaviours/SpineControl.h"

#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/behaviours/Spine.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void SpineControl::create(Spine* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* SpineControl::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void SpineControl::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  // Outputs are recomputed every frame.
  out = Outputs();

  // we have to take the maximum importance in applying end and root control
  float maxRotStiffnessScale =
    maximum(in.endRotationRequest.stiffnessScale, in.rootRotationRequest.stiffnessScale);
  float maxTransStiffnessScale =
    maximum(in.endTranslationRequest.stiffnessScale, in.rootTranslationRequest.stiffnessScale);
  float maxStiffnessScale = maximum(maxRotStiffnessScale, maxTransStiffnessScale);

  float maxOrientImp = maximum(in.endRotationRequestImportance, in.rootRotationRequestImportance);
  float maxPosImp   = maximum(in.endTranslationRequestImportance, in.rootTranslationRequestImportance);
  float maxImp = maximum(maxOrientImp, maxPosImp);
  if (maxImp == 0.0f)
    return; // early out
  float posWeight = maxPosImp / maxImp;
  float orientWeight = maxOrientImp / maxImp;

  // calculate vector from root to end of spine
  const Matrix34& end = m_owner->m_owner->data.spineLimbSharedStates[m_owner->data.childIndex].m_endTM;
  const Matrix34& root = m_owner->m_owner->data.spineLimbSharedStates[m_owner->data.childIndex].m_rootTM;
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(end.translation(), in.endRotationRequest.rotation,
      convertControlAmountsToDefaultColour(in.endRotationRequest.debugControlAmounts));
    pDebugDrawInst->drawVector(root.translation(), in.rootRotationRequest.rotation,
      convertControlAmountsToDefaultColour(in.rootRotationRequest.debugControlAmounts));
    pDebugDrawInst->drawVector(end.translation(), in.endTranslationRequest.translation,
      convertControlAmountsToDefaultColour(in.endTranslationRequest.debugControlAmounts));
    pDebugDrawInst->drawVector(root.translation(), in.rootTranslationRequest.translation,
      convertControlAmountsToDefaultColour(in.rootTranslationRequest.debugControlAmounts));
  }
  Vector3 toEnd = vNormalise(end.translation() - root.translation());

  // calculate target orientation and derivative
  Quat orient = Quat(in.endRotationRequest.rotation, false) * end.toQuat();

  // calculate target translation and derivative
  Vector3 endTranslation = in.endTranslationRequest.translation;
  // remove component that it can't do
  Vector3 endOffset = endTranslation - toEnd * toEnd.dot(endTranslation);

  // initialise limb control
  LimbControl& control = out.control;
  float dampingRatio = m_owner->data.normalDampingRatio + in.dampingIncreaseImportance * in.dampingIncrease;
  control.reinit(m_owner->data.normalStiffness * maxStiffnessScale, dampingRatio, m_owner->data.normalDriveCompensation);

  // apply gravity compensation if spine is supported
  float rootWeight = 1.0f;
  if (m_owner->in.pelvisControlledAmount > 0.0f)
  {
    control.setGravityCompensation(1.0f);
    rootWeight = 0.0f; // don't try and rotate pelvis if in support (balancing)
  }
  // Use implicit stiffness if we're supported
  if (m_owner->in.pelvisControlledAmount > 0.0f || m_owner->in.chestControlledAmount > 0.0f)
  {
    control.setImplicitStiffness(1.0f);
  }

  // calculate root (pelvis) orientation and derivative
  Quat rootOrient = Quat(in.rootRotationRequest.rotation, false) * root.toQuat();
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawMatrix(root, SCALE_DIST(1.0f));
    pDebugDrawInst->drawMatrix(
      Matrix34(rootOrient, root.translation() + Vector3(0, 0.01f, 0)), SCALE_DIST(1.0f));
  }
  // calculate root translation and derivative
  Vector3 rootTranslation = in.rootTranslationRequest.translation;
  Vector3 rootOffset = rootTranslation - toEnd * toEnd.dot(rootTranslation); // remove component that it can't do

  // now apply the limb control
  control.setTargetOrientation(orient, orientWeight);
  control.setTargetPos(end.translation() + endOffset, posWeight);
  control.setExpectedRootOrientationForTarget(rootOrient, rootWeight * orientWeight);
  control.setExpectedRootPosForTarget(root.translation() + rootOffset, rootWeight * posWeight);
  if (::getenv("CE_DEBUG_EPH"))
  {
    static int s_dbgScCount = 0;
    if (s_dbgScCount++ % 6 == 0 && s_dbgScCount < 200)
    {
      Vector3 endE = end.toQuat().toEulerXYZ();
      Vector3 orientE = orient.toEulerXYZ();
      std::printf("[ScDbg] endE=(%.2f %.2f %.2f) targetE=(%.2f %.2f %.2f) rotReq=(%.2f %.2f %.2f) endOff=(%.2f %.2f %.2f) str=%.0f\n",
        (double)endE.x, (double)endE.y, (double)endE.z,
        (double)orientE.x, (double)orientE.y, (double)orientE.z,
        (double)in.endRotationRequest.rotation.x, (double)in.endRotationRequest.rotation.y,
        (double)in.endRotationRequest.rotation.z,
        (double)endOffset.x, (double)endOffset.y, (double)endOffset.z,
        (double)(m_owner->data.normalStiffness * maxStiffnessScale));
    }
  }
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawMatrix(Matrix34(orient, end.r[3] + endOffset), SCALE_DIST(1.0f));
  }
  control.setControlAmount(supportControl, 1.0f);
  out.controlImportance = maxImp;
}

} // namespace eph
