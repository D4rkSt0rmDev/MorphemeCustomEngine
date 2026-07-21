// StaticBalance module implementation (ported from StaticBalanceImpl.cpp).

#include "epinephrine/behaviours/StaticBalance.h"

#include "epinephrine/behaviours/BalanceManagement.h"
#include "epinephrine/behaviours/Helpers.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void StaticBalance::create(BalanceManagement* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* StaticBalance::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
static void applyEndDirectionRequest(
  const Matrix34& rootTM,
  const Matrix34& endRelRootOrientation,
  const DirectionRequest& endDirectionRequest,
  const float requestWeight,
  Matrix34& resultEndRelRootRotation,
  DebugInterface* pDebugDrawInst,
  const DimensionalScaling& dimensionalScaling)
{
  Matrix34 desiredEndTM = endRelRootOrientation * rootTM;

  // get the difference between the control dir ("desired") and reference dir in terms of pitch and
  // yaw (we are trying to preserve roll)
  //
  // control direction wrt world (on the desired end tm)
  Vector3 controlW;
  desiredEndTM.rotateVector(endDirectionRequest.controlDirLocal, controlW);
  // reference direction
  Vector3 referenceW = endDirectionRequest.referenceDirWorld;

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(desiredEndTM.translation(), controlW * dimensionalScaling.scaleDist(10.0f), Vector3(1.0f, 1.0f, 1.0f));
    pDebugDrawInst->drawVector(desiredEndTM.translation(), referenceW * dimensionalScaling.scaleDist(10.0f), Vector3(1.0f, 0.0f, 0.0f));
  }

  // reference direction with up component removed
  Vector3 endTMUp = desiredEndTM.yAxis();
  Vector3 referenceInPlane = referenceW - endTMUp * endTMUp.dot(referenceW);

  // yaw (difference between reference in plane and controlW)
  Quat q;
  q.forRotation(controlW, referenceInPlane);

  // apply the difference to the desired tm and recompute controlW
  Quat desiredEndQuat = desiredEndTM.toQuat();
  Quat targetQ = desiredEndQuat;
  targetQ.multiply(q, targetQ);
  targetQ.rotateVector(endDirectionRequest.controlDirLocal, controlW);

  // pitch (difference between the yaw adjusted control and the reference)
  q.forRotation(controlW, referenceW);

  targetQ.multiply(q, targetQ);

  // slerp towards the new target
  Quat desiredQ = desiredEndQuat;
  desiredQ.slerp(targetQ, requestWeight);
  desiredEndTM.fromQuat(desiredQ);

  Matrix34 rootTMInv(rootTM);
  rootTMInv.invertFast();
  resultEndRelRootRotation = desiredEndTM * rootTMInv;

  // adding this after a number of asserts fired (on the headrelchest case) that proved to be seeing
  // a result just outside the ortho test threshold
  resultEndRelRootRotation.orthonormalise();
}

//----------------------------------------------------------------------------------------------------------------------
void StaticBalance::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  // Outputs are recomputed every frame.
  out = Outputs();
  // NOTE: the arm average pin is never driven by the reference network either (no junction feeds
  // it) - keep it explicitly zeroed like the generated packaging would.
  out.averageArmPoseEndRelSupport.zero();

  if (m_owner->m_owner->data.numLegs == 0)
    return;

  if (in.legPoseEndRelativeToRootImportance[0] == 0.0f) // can happen if the BI is disabled
    return;

  Matrix34 targetPelvisRelSupport =
    getSupportTransformRelRoot(
    &in.legPoseEndRelativeToRoot[0],
    m_owner->m_owner->data.numLegs,
    Vector3YAxis());
  targetPelvisRelSupport.invertFast();

  Matrix34 targetChestRelPelvis = in.spinePoseEndRelativeToRoot[0];

  float crouchDistance = 0.0f;

  // Only do the following modifications and calculations for the spine etc if
  // there's actually some kind of balance going on.
  if (feedIn.supportTMImportance > 0.0f)
  {
    const LimbTransform& supportTM = feedIn.supportTM;

    // Crouch a bit when something would make us unstable
    if (m_owner->feedIn.impendingInstabilityImportance)
    {
      // The impendingInstability value is a strategy for dealing with an approaching impact or
      // knock. The strategy is to crouch the character down as the instability approaches, then
      // lessen the crouch in the last fraction of a second. The point of this lessening is twofold,
      // firstly it prevents the character trying to crouch suddenly if it suddenly receives an
      // instability due in a fraction of a second; secondly the lessening acts to push the feet
      // against the ground and so increase the ground friction as the impact hits.
      // * The instability value is a measure of how unstable this instability will be... currently
      //  in momentum or impulse units but take your pick
      // * the instability importance is 1/(1+ time until instability occurs)
      // Need to expose these params - see MORPH-11239
      const float maxInstability = 5.0f;
      // Calculate a sensible maximum crouch distance
      float length = targetPelvisRelSupport.translation().y;
      float crouchAmount = m_owner->feedIn.impendingInstabilityImportance;
      // Make the crouch amount 0 when in threat is far away, and 0 when it comes very close
      crouchAmount *= 4.0f * (1.0f - crouchAmount);
      crouchAmount *= minimum(m_owner->feedIn.impendingInstability, maxInstability) / maxInstability;
      crouchDistance = crouchAmount * length * in.stabilisingCrouchDownAmount;

      if (pDebugDrawInst)
      {
        pDebugDrawInst->drawVector(
          supportTM.translation() + m_owner->m_owner->data.up * SCALE_DIST(3.0f),
          m_owner->m_owner->data.up * crouchDistance, Vector3(1.0f, 1.0f, 1.0f));
      }

      // When you crouch downward you should also bend forwards a little
      Matrix34 crouchForwards;
      crouchForwards.set3x3ToZRotation(crouchAmount * in.stabilisingCrouchPitchAmount);
      targetPelvisRelSupport.multiply3x3(crouchForwards);
    }

    // Need to expose these params - MORPH-11240

    // should be legs support stiffness / 2.25... we'll need to pass this up. The division is
    // because feet are touching ground, so isn't as strong as it thinks
    float stiffness = SCALE_STIFFNESS(16.0f / 2.25f);
    float hipsBendWeight = 0.5f; // need this to be data driven somehow

    ProcessRequest processRotation;
    float rotationWeight = processRotation.processRequest(
      m_owner->feedIn.pelvisRotationRequestImportance,
      m_owner->feedIn.pelvisRotationRequest.imminence,
      stiffness,
      hipsBendWeight);

    ProcessRequest processDirection;
    float directionWeight = processDirection.processRequest(
      m_owner->feedIn.pelvisDirectionRequestImportance,
      m_owner->feedIn.pelvisDirectionRequest.imminence,
      stiffness,
      hipsBendWeight);

    // Can't shift weight much, need this to be data driven - MORPH-11240
    float hipMovementWeight = 0.5f;
    ProcessRequest processTranslation;
    float translationWeight = processTranslation.processRequest(
      m_owner->feedIn.pelvisTranslationRequestImportance,
      m_owner->feedIn.pelvisTranslationRequest.imminence,
      stiffness,
      hipMovementWeight);

    translationWeight = clampValue(translationWeight, 0.0f, 1.0f);
    rotationWeight = clampValue(rotationWeight, 0.0f, 1.0f);

    LimbTransform desiredPelvisTM = targetPelvisRelSupport * supportTM;
    LimbTransform targetPelvisTM = m_owner->m_owner->data.spineLimbSharedStates[0].m_rootTM;
    if (translationWeight > 0.0f)
    {
      targetPelvisTM.translation() += m_owner->feedIn.pelvisTranslationRequest.translation;
      desiredPelvisTM.translation() = targetPelvisTM.translation() * translationWeight +
        desiredPelvisTM.translation() * (1.0f - translationWeight);
    }

    // Apply the pelvis rotation request
    if (rotationWeight > 0.0f)
    {
      Quat targetQ = targetPelvisTM.toQuat();
      Quat q; q.fromRotationVector(m_owner->feedIn.pelvisRotationRequest.rotation);
      targetQ.multiply(q, targetQ);
      Quat desiredQ = desiredPelvisTM.toQuat();
      desiredQ.slerp(targetQ, rotationWeight);
      desiredPelvisTM.fromQuat(desiredQ);
    }

    // Slerp from the regular orientation to the orientation requested
    float targetPelvisOrientationWeight = in.targetPelvisOrientationImportance;
    if (targetPelvisOrientationWeight > 0.0f)
    {
      Quat result;
      result.slerp(desiredPelvisTM.toQuat(), in.targetPelvisOrientation, targetPelvisOrientationWeight);
      desiredPelvisTM.fromQuat(result);
    }

    // Slerp from the regular orientation to the orientation requested
    float targetPelvisDirectionWeight = in.targetPelvisDirectionImportance;
    if (targetPelvisDirectionWeight > 0.0f)
    {
      LimbTransform targetedPelvisTM = desiredPelvisTM;
      targetedPelvisTM.alignFrontDirectionWith(in.targetPelvisDirection);

      Quat aRot = desiredPelvisTM.toQuat();
      Quat bRot = targetedPelvisTM.toQuat();
      Quat result;
      result.slerp(aRot, bRot, targetPelvisDirectionWeight);
      desiredPelvisTM.fromQuat(result);
    }

    Matrix34 supportTMInv(supportTM);
    supportTMInv.invertFast();
    targetPelvisRelSupport = desiredPelvisTM * supportTMInv;

    // Apply the crouch
    targetPelvisRelSupport.translation().y -= crouchDistance;

    if (directionWeight > 0.0f)
    {
      applyEndDirectionRequest(
        supportTM, targetPelvisRelSupport,
        feedIn.pelvisDirectionRequest, directionWeight, targetPelvisRelSupport, pDebugDrawInst,
        m_owner->m_owner->data.dimensionalScaling);
    }

    // Chest relative to pelvis
    // Also apply lean etc rotations to the spine to make it bend naturally
    Matrix34 desiredChestRotation = in.spinePoseEndRelativeToRoot[0];

    // Apply any chest requests
    // Need to expose these params - MORPH-11240
    float chestStiffness = SCALE_STIFFNESS(16.0f / 2.25f);
    float chestFlexibility = 0.5f;
    ProcessRequest processChestDirection;
    float chestDirectionWeight = processChestDirection.processRequest(
      m_owner->feedIn.chestDirectionRequestImportance,
      m_owner->feedIn.chestDirectionRequest.imminence,
      chestStiffness,
      chestFlexibility);
    if (chestDirectionWeight > 0.0f)
    {
      Matrix34 basicDesiredPelvisTM = targetPelvisRelSupport * supportTM;
      applyEndDirectionRequest(
        basicDesiredPelvisTM,
        desiredChestRotation,
        m_owner->feedIn.chestDirectionRequest,
        chestDirectionWeight,
        desiredChestRotation,
        pDebugDrawInst,
        m_owner->m_owner->data.dimensionalScaling);
    }

    // Calculate and output the spine etc transforms
    Vector3 desiredChestTranslation = in.spinePoseEndRelativeToRoot[0].translation();
    Quat desiredChestQ = desiredChestRotation.toQuat();

    // Note that there is only ever one spine
    out.chestRelPelvisOrientation[0] = desiredChestQ;
    out.chestRelPelvisOrientationImportance[0] =
      m_owner->feedIn.supportAmount * in.spinePoseEndRelativeToRootImportance[0];
    out.chestRelPelvisTranslation[0] = desiredChestTranslation;
    out.chestRelPelvisTranslationImportance[0] =
      m_owner->feedIn.supportAmount * in.spinePoseEndRelativeToRootImportance[0];

    // heads relative to spine
    Quat desiredHeadEndQ;
    for (uint32_t iHead = 0; iHead < m_owner->m_owner->data.numHeads; ++iHead)
    {
      desiredHeadEndQ = in.headPoseEndRelativeToRoot[iHead].toQuat();
      out.headRelChestOrientation[iHead] = desiredHeadEndQ;
      out.headRelChestOrientationImportance[iHead] =
        m_owner->feedIn.supportAmount * in.headPoseEndRelativeToRootImportance[iHead];
    }

    // When balancing use the CoM (rather than the balance pose), remove horizontal components. from
    // targetPelvisRelSupport. targetPelvisRelSupport up is defined as along y, and the support
    // transform is defined so that y up, x fwd, z right
    float balanceUsingAnimationHorizontalPelvisOffsetAmount = in.balanceUsingAnimationHorizontalPelvisOffsetAmount;
    targetPelvisRelSupport.translation().x *= balanceUsingAnimationHorizontalPelvisOffsetAmount;
    targetPelvisRelSupport.translation().z *= balanceUsingAnimationHorizontalPelvisOffsetAmount;
    // And add the balance offset
    targetPelvisRelSupport.translation().x += in.balanceOffsetFwd;
    targetPelvisRelSupport.translation().z += in.balanceOffsetRight;

    targetChestRelPelvis = desiredChestRotation;
    targetChestRelPelvis.translation() = desiredChestTranslation;

    if (pDebugDrawInst)
    {
      Matrix34 desiredPelvis = targetPelvisRelSupport * supportTM;
      Matrix34 desiredChest =
        Matrix34(desiredChestRotation.toQuat(), desiredChestTranslation) * desiredPelvis;
      Matrix34 desiredHead = Matrix34(desiredHeadEndQ, Vector3(0, 0, 0)) * desiredChest;
      desiredHead.translation() = feedIn.currHeadEndPositions[0];

      pDebugDrawInst->drawMatrix(supportTM, SCALE_DIST(1.0f));
      pDebugDrawInst->drawMatrix(desiredPelvis, SCALE_DIST(2.0f));
      pDebugDrawInst->drawMatrix(m_owner->m_owner->data.spineLimbSharedStates[0].m_rootTM, SCALE_DIST(0.5f));
      pDebugDrawInst->drawMatrix(desiredChest, SCALE_DIST(1.0f));
      pDebugDrawInst->drawMatrix(desiredHead, SCALE_DIST(1.0f));
    }
  }

  // Always output the desired pelvis transform, since even when we're not balancing that needs to
  // be there ready for when we start
  out.pelvisRelSupport = targetPelvisRelSupport;
  out.pelvisRelSupportImportance = 1.0f;

  /// Output the supporting hands and feet positions relative to the support. They're needed for
  /// stepping, which can be running even when not balanced, so always need to be output.
  Matrix34 poseEndRelSupport;
  for (uint32_t i = 0; i < m_owner->m_owner->data.numArms; ++i)
  {
    float imp = in.armPoseEndRelativeToRootImportance[i];
    poseEndRelSupport = in.armPoseEndRelativeToRoot[i] * targetChestRelPelvis * targetPelvisRelSupport;
    out.armPoseEndRelSupport[i] = poseEndRelSupport;
    out.armPoseEndRelSupportImportance[i] = imp;
  }
  for (uint32_t i = 0; i < m_owner->m_owner->data.numLegs; ++i)
  {
    float imp = in.legPoseEndRelativeToRootImportance[i];
    poseEndRelSupport = in.legPoseEndRelativeToRoot[i] * targetPelvisRelSupport;
    out.legPoseEndRelSupport[i] = poseEndRelSupport;
    out.legPoseEndRelSupportImportance[i] = imp;
  }

  // out.averageLegPoseEndRelSupport = average(out.legPoseEndRelSupport[*])
  {
    float totalImp = 0.0f;
    Matrix34 averageLegPoseEndRelSupport;
    averageLegPoseEndRelSupport.zero();
    for (uint32_t i = 0; i < m_owner->m_owner->data.numLegs; ++i)
    {
      averageLegPoseEndRelSupport += out.legPoseEndRelSupport[i] * out.legPoseEndRelSupportImportance[i];
      totalImp += out.legPoseEndRelSupportImportance[i];
    }
    if (totalImp > 0.0f)
    {
      averageLegPoseEndRelSupport *= 1.0f / totalImp;
      averageLegPoseEndRelSupport.orthonormalise();
      out.averageLegPoseEndRelSupport = averageLegPoseEndRelSupport;
      out.averageLegPoseEndRelSupportImportance = 1.0f;
    }
  }
}

} // namespace eph
