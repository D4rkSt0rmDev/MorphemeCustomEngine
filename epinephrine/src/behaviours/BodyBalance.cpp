// BodyBalance module implementation (ported from BodyBalanceImpl.cpp).

#include "epinephrine/behaviours/BodyBalance.h"

#include "epinephrine/behaviours/BodyFrame.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/Junction.h"

#define SCALING_SOURCE bb.m_owner->m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

//----------------------------------------------------------------------------------------------------------------------
float eph::g_armsRotateScale = 10.0f;
float eph::g_bodyBalanceSupportDirSmoothTime = 0.25f;
float eph::g_bodyBalancePelvisStabilisationDuringStepping = 1.0f;

//----------------------------------------------------------------------------------------------------------------------
namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
static EPH_INLINE Vector3 rotateAroundDirection(const Vector3& v, const Vector3& dir, float angle)
{
  EPH_ASSERT(fabsf(dir.magnitudeSquared() - 1.0f) < 0.01f);
  Quat q(dir, angle);
  return q.rotateVector(v);
}

// These things can be calculated at the start of the update, and are needed only during the update
// (i.e. don't need to be stored for the next update, or for feedback).
struct BalanceUpdateData
{
  LimbTransform pelvisMatrix;
  Vector3 balancePoint; ///< This is the point (in world space) to move over the support - normally CoM
  float supportForwardsDistance;
  float supportSidewaysDistance;
};

//----------------------------------------------------------------------------------------------------------------------
void BodyBalance::create(BodyFrame* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* BodyBalance::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
// This gets array of limb end contact info from my network's limb states ({legs}, {arms})
static void getLimbEndContacts(const BodyBalance& bb, const ContactInfo** endContacts)
{
  const uint32_t maxLimbIndex = bb.m_owner->m_owner->data.numLegs + bb.m_owner->m_owner->data.numArms;

  // Build the array: ({legs}, {arms})
  uint32_t i = 0;
  for (; i < bb.m_owner->m_owner->data.numLegs; ++i)
  {
    endContacts[i] = &bb.m_owner->m_owner->data.legLimbSharedStates[i].m_endContact;
  }
  for (; i < maxLimbIndex; ++i)
  {
    endContacts[i] = &bb.m_owner->m_owner->data.armLimbSharedStates[i].m_endContact;
  }
}

//----------------------------------------------------------------------------------------------------------------------
// This gets array of limb end transforms from my network's limb states ({legs}, {arms})
static void getLimbEndTMs(const BodyBalance& bb, const HandFootTransform** endTMs)
{
  const uint32_t maxLimbIndex = bb.m_owner->m_owner->data.numLegs + bb.m_owner->m_owner->data.numArms;

  // Build the array of: ({legs}, {arms})
  uint32_t i = 0;
  for (; i < bb.m_owner->m_owner->data.numLegs; ++i)
  {
    endTMs[i] = &bb.m_owner->m_owner->data.legLimbSharedStates[i].m_endTM;
  }
  for (; i < maxLimbIndex; ++i)
  {
    endTMs[i] = &bb.m_owner->m_owner->data.armLimbSharedStates[i].m_endTM;
  }
}

//----------------------------------------------------------------------------------------------------------------------
// This calculates various pieces of data, most of which are used in multiple places in the
// subsequent balance code. This moves the complexity of analysing the current state into one place,
// to separate it from the complexity of deciding how to use that information. Note that some
// similar things are also calculated in feedback, and then the results stored in data.
static void calculateBalanceUpdateData(
  BodyBalance& bb,
  DebugInterface* pDebugDrawInst,
  const BalanceParameters& balanceParameters,
  BalanceUpdateData& balanceUpdateData)
{
  // Get the support extents.
  const Environment::SupportPoly& poly = bb.in.supportPolygon;
  balanceUpdateData.supportForwardsDistance = poly.getExtentsInDirection(bb.data.horizontalSupportTM.frontDirection());
  balanceUpdateData.supportSidewaysDistance = poly.getExtentsInDirection(bb.data.horizontalSupportTM.rightDirection());

  balanceUpdateData.supportForwardsDistance += balanceParameters.footLength * 0.5f;
  balanceUpdateData.supportSidewaysDistance += balanceParameters.footLength * 0.25f; // Rather arbitrary here...

  balanceUpdateData.pelvisMatrix = bb.m_owner->m_owner->data.spineLimbSharedStates[0].m_rootTM;
  EPH_ASSERT(balanceUpdateData.pelvisMatrix.isValidTM(0.05f));

  // For the balance point (the balancer tries to place this over the CoS) use a weighted average of
  // the point above the CoS in the animation, and the CoM.
  float balanceUsingAnimationHorizontalPelvisOffsetAmount = bb.in.balanceUsingAnimationHorizontalPelvisOffsetAmount;
  Vector3 pelvisOffsetInBalancePose(Vector3::InitZero);
  if (bb.in.pelvisRelSupportImportance > 0.0f)
  {
    pelvisOffsetInBalancePose = bb.data.horizontalSupportTM.getRotatedVector(bb.in.pelvisRelSupport.translation());
    pelvisOffsetInBalancePose = pelvisOffsetInBalancePose.getComponentOrthogonalToDir(bb.m_owner->m_owner->data.up);
  }
  Vector3 animationBalancePoint = balanceUpdateData.pelvisMatrix.translation() - pelvisOffsetInBalancePose;
  balanceUpdateData.balancePoint =
    animationBalancePoint * balanceUsingAnimationHorizontalPelvisOffsetAmount +
    (1.0f - balanceUsingAnimationHorizontalPelvisOffsetAmount)
      * bb.m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState.getPosition();

  // Draw useful things here
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(balanceUpdateData.balancePoint, SCALE_DIST(0.25f), Vector3(1.0f, 1.0f, 0.0f));
    pDebugDrawInst->drawMatrix(balanceUpdateData.pelvisMatrix, SCALE_DIST(0.5f));
  }
}

//----------------------------------------------------------------------------------------------------------------------
// This calculates the world space pelvis transform required to balance and pose the character
static Matrix34 getBalanceDesiredPelvisTransform(
  BodyBalance& bb,
  DebugInterface* pDebugDrawInst,
  const BalanceParameters& balanceParameters,
  const BalanceUpdateData& balanceUpdateData)
{
  // make the pelvis so that it will place the COM over the COS
  LimbTransform desiredPelvisTransform;

  Vector3 horCOMOffsetFromPelvis = (balanceUpdateData.balancePoint - balanceUpdateData.pelvisMatrix.translation()).
    getComponentOrthogonalToDir(bb.data.effectiveGravityDir);
  Vector3 desiredPelvisPositionAtFeet = bb.data.supportTM.translation() - horCOMOffsetFromPelvis;

  // only use the input if the importance is > 0, otherwise it will likely be zero!
  float verticalPelvisOffset =
    (bb.in.pelvisRelSupportImportance > 0.0f) ?
      bb.data.targetPelvisRelSupport.translation().y :
      -bb.m_owner->m_owner->data.averageLegDefaultPoseEndRelativeToRoot.translation().y;

  desiredPelvisTransform.translation() = desiredPelvisPositionAtFeet - verticalPelvisOffset * bb.data.effectiveGravityDir;

  // Lower the pelvis when the stepping (for example) asks for it
  desiredPelvisTransform.translation() -= bb.m_owner->m_owner->data.up * bb.feedIn.lowerPelvisDistance;

  EPH_ASSERT(desiredPelvisTransform.isValidTM(0.05f));

  // Start by aiming for the pelvis to be upright - aligned up the effective gravity direction when
  // not stepping, or just vertical when stepping
  desiredPelvisTransform.set3x3(bb.data.supportTM);

  // rotate the pelvis according to the input pose
  if (bb.in.pelvisRelSupportImportance > 0.0f)
    desiredPelvisTransform.multiply3x3(bb.data.targetPelvisRelSupport, desiredPelvisTransform);
  EPH_ASSERT(desiredPelvisTransform.isValidTM(0.05f));

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(bb.data.supportTM.translation(), SCALE_DIST(0.2f), Vector3(1.0f, 0.0f, 0.0f));
    Vector3 COMFPos = bb.data.supportTM.translation() +
      (balanceUpdateData.balancePoint - bb.data.supportTM.translation()).getComponentOrthogonalToDir(bb.data.effectiveGravityDir);
    pDebugDrawInst->drawPoint(COMFPos, SCALE_DIST(0.2f), Vector3(1.0f, 1.0f, 0.0f));
  }

  // Now do Proportional control (the D term comes from the effective gravity dir, and the I term
  // isn't needed so long as gravity compensation works properly) on desiredPelvisTransform by
  // rotating it around the COSPos, depending on the COM offset from the COS position
  Vector3 COMError = balanceUpdateData.balancePoint - bb.data.supportTM.translation();

  float COMErrorSideways = vDot(COMError, bb.data.supportTM.rightDirection());
  float COMErrorForwards = vDot(COMError, bb.data.supportTM.frontDirection());

  // use normalised position/velocity errors
  bb.data.sidewaysPosErrorFrac = COMErrorSideways / balanceUpdateData.supportSidewaysDistance;
  bb.data.forwardsPosErrorFrac = COMErrorForwards / balanceUpdateData.supportForwardsDistance;

  // square the error so that small deviations result in small corrections etc. Also scale it.
  bb.data.sidewaysPosErrorFrac = bb.data.sidewaysPosErrorFrac * fabsf(bb.data.sidewaysPosErrorFrac);
  bb.data.forwardsPosErrorFrac = bb.data.forwardsPosErrorFrac * fabsf(bb.data.forwardsPosErrorFrac);

  // convert horizontal distances into foot rotation angles (degrees)
  float pSideways = bb.data.sidewaysPosErrorFrac * balanceParameters.footBalanceAmount;
  float pForwards = bb.data.forwardsPosErrorFrac * balanceParameters.footBalanceAmount;

  // rotation vector - note that the sideways term rotates around the forwards direction
  Vector3 rot =
    bb.data.horizontalSupportTM.frontDirection() * -pSideways + bb.data.horizontalSupportTM.rightDirection() * pForwards;

  // Prevent large rotation targets as they can wrap around
  const float maxAngle = degreesToRadians(balanceParameters.maxAngle);
  rot.clampMagnitude(maxAngle);

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawMatrix(desiredPelvisTransform, SCALE_DIST(1.0f));
  }

  // want to rotate desiredPelvisTransform around the COS position - this equates to rotating the
  // foot support plane around where they are.
  Quat quat(rot, false);
  Matrix34 mat(quat);
  mat.translation().setToZero();
  // When stepping, it seems to help to rotate around the planted foot to avoid that leg bending -
  // especially on slopes.
  Vector3 rotationPoint = bb.data.groundContactPoint;
  desiredPelvisTransform.translation() -= rotationPoint;
  // balancing with arms works better if the CoM is translated without rotation
  if (bb.in.enableSupportOnArms)
  {
    desiredPelvisTransform.translation() = mat.getRotatedVector(desiredPelvisTransform.translation());
  }
  else
  {
    desiredPelvisTransform.multiply(mat);
  }
  desiredPelvisTransform.translation() += rotationPoint;

  EPH_ASSERT(desiredPelvisTransform.isValidTM(0.05f));

  return desiredPelvisTransform;
}

//----------------------------------------------------------------------------------------------------------------------
// Use the arms to try to rotate the body
static void useArmsToBalance(
  BodyBalance& bb,
  float timeStep)
{
  const BalanceParameters& balanceParameters = bb.in.balanceParameters;

  const float continueArmsTime = SCALE_TIME(0.3f);

  Vector3 desiredPelvisRotationRelSupport(-bb.data.sidewaysPosErrorFrac, 0.0f, bb.data.forwardsPosErrorFrac);

  if (desiredPelvisRotationRelSupport.magnitude() > balanceParameters.spinThreshold)
  {
    bb.data.continueArmsTimer = continueArmsTime;
  }
  else
  {
    bb.data.continueArmsTimer -= timeStep;
  }

  if (bb.data.continueArmsTimer > 0.0f)
  {
    Vector3 desiredPelvisRotation =
      bb.data.horizontalSupportTM.getRotatedVector(desiredPelvisRotationRelSupport);
    desiredPelvisRotation *=
      balanceParameters.spinAmount * g_armsRotateScale * bb.data.continueArmsTimer / continueArmsTime;
    static float imminence = SCALE_IMMINENCE(1.0f);
    static float stiffnessScale = 1.0f;
    // The request is for an rotation change in the pelvis, since the legs are supporting, this
    // will feed into swinging of the arms
    RotationRequest request(desiredPelvisRotation, bb.m_owner->m_owner->data.dimensionalScaling);
    request.imminence = imminence;
    request.stiffnessScale = stiffnessScale;
    request.debugControlAmounts.setControlAmount(supportControl, 1.0f);
    bb.out.pelvisRotationRequest = request;
    bb.out.pelvisRotationRequestImportance = 1.0f;
    bb.out.armsSwingOutwardsOnly = true;
    bb.out.armsSpinInPhase = true;
  }
  else
  {
    bb.data.continueArmsTimer = 0.0f;
  }
}

//----------------------------------------------------------------------------------------------------------------------
// returns a value less than 1 when unstable (0 means we don't expect to be able to recover), and
// between 1 and 2 when stable.
static float getBalanceAmount(
  BodyBalance& bb,
  DebugInterface* pDebugDrawInst,
  const BalanceParameters& balanceParameters,
  const Vector3& COMPos,
  const Vector3& upDir)
{
  // A support polygon object is used to decide when we're fallen (i.e. statically unstable).
  // Dynamic balance techniques (waving arms etc) can bring you back even when COM is outside this
  Vector3 tempPos;
  float radius = balanceParameters.footLength * 0.5f;
  Vector3 COMPosAtFeet = bb.data.supportTM.translation() +
    (COMPos - bb.data.supportTM.translation()).getComponentOrthogonalToDir(upDir);
  // This is +ve when outside the polygon, -ve inside
  float distanceToSupport = bb.in.supportPolygon.getDistanceToPoint(
    COMPosAtFeet, upDir, radius, &tempPos);
  if (pDebugDrawInst)
  {
    bb.in.supportPolygon.debugDraw(
      COMPosAtFeet,
      upDir,
      radius,
      tempPos,
      Vector3(1.0f, 0.0f, 0.0f),
      pDebugDrawInst);
  }

  if (distanceToSupport > 0.0f)
  {
    // The COM is outside the support polygon. Report a balance amount that decreases with distance,
    // and also according to the slope of the line joining the COM and the support poly. This is
    // used to detect when we're fallen over on the ground, and should prevent balance kicking in if
    // the feet get close to the COM (which can happen if the support polygon has quite a large
    // radius).
    float fadeDistance = balanceParameters.footLength;
    float balanceAmount = 1.0f - distanceToSupport / fadeDistance;

    // Height of the COM above the support poly
    float h = (COMPos - bb.data.supportTM.translation()).dot(upDir);
    // The clamp just needs to avoid div by zero, and pull the result below zero.
    float invSlope = h > 0.0f ? distanceToSupport / h : 999.0f;

    balanceAmount -= invSlope;
    return balanceAmount;
  }
  else
  {
    // COM is inside the support polygon
    return 1.0f - distanceToSupport / radius;
  }
}

//----------------------------------------------------------------------------------------------------------------------
// This decides if we need to step, or if we need force stopping the step
static void handleSteppingLogic(
  BodyBalance& bb,
  const uint32_t maxLimbIndex,
  BalanceParameters& balanceParameters,
  DebugInterface* pDebugDrawInst)
{
  uint32_t numLimbs = bb.m_owner->m_owner->data.numLegs + bb.m_owner->m_owner->data.numArms;
  if (numLimbs <= 1)
    return;

  uint32_t iSteppingLimb = maxLimbIndex;
  for (uint32_t iLimb = 0; iLimb < maxLimbIndex; ++iLimb)
  {
    if (bb.feedIn.isStepping[iLimb])
    {
      iSteppingLimb = iLimb;
      break;
    }
  }

  // See if we should prompt a step to recover the balance pose. BI ensures this is disabled if
  // stepping is disabled.
  if (
    bb.in.stepRecoveryParameters.stepToRecoverPose &&
    !bb.data.needToStep &&
    iSteppingLimb == maxLimbIndex &&
    !bb.feedIn.isSteppingBeingSuppressed &&
    bb.m_owner->m_owner->data.numLegs > 1)
  {
    bool allFeetOnGround = true;
    for (uint32_t iLeg = 0; iLeg < bb.m_owner->m_owner->data.numLegs; ++iLeg)
    {
      if (
        bb.feedIn.limbEndOnGroundAmounts[iLeg] < 1.0f ||
        bb.feedIn.limbSupportAmounts[iLeg] < 1.0f
        )
      {
        allFeetOnGround = false;
        break;
      }
    }
    if (allFeetOnGround)
    {
      const HandFootTransform* endTMs[NetworkConstants::networkMaxNumLegs + NetworkConstants::networkMaxNumArms];
      getLimbEndTMs(bb, &endTMs[0]);
      // We need a fixed reference point for deciding whether to make a recovery step. Choose the
      // foot that's furthest back, which will also be a foot that definitely doesn't step.
      uint32_t iBackFootIndex = 0;
      float minForward = FLT_MAX;
      // Also calculate the minimum strength, as we want to avoid doing a recovery step with weak legs.
      float minLegStrength = FLT_MAX;
      for (uint32_t iLeg = 0; iLeg < bb.m_owner->m_owner->data.numLegs; ++iLeg)
      {
        if (bb.data.smoothedLegStrength[iLeg] < minLegStrength)
        {
          minLegStrength = bb.data.smoothedLegStrength[iLeg];
        }

        float forward = endTMs[iLeg]->translation().dot(bb.data.horizontalSupportTM.frontDirection());
        if (forward < minForward)
        {
          iBackFootIndex = iLeg;
          minForward = forward;
        }
      }

      // We will calculate the desired foot positions, anchored to the back foot, and compare these
      // with the actual foot positions. The deviation of each foot will be measured, scaled
      // according to the allowed forward/side distances, and then if we need to step, we'll choose
      // the foot with the largest deviation.
      const Matrix34 backFootTM = *endTMs[iBackFootIndex];
      Matrix34 backFootRelRootInv = bb.in.legEndRelativeToRoot[iBackFootIndex];
      backFootRelRootInv.invertFast();
      // This is the desired pelvisTM in world space, based on the the back foot being where it is.
      const Matrix34 desiredPelvisTM = backFootRelRootInv * backFootTM;
      uint32_t iLegToStep = 0;
      float maxNormalisedDistanceSq = -FLT_MAX;
      Matrix34 targetStepTM(Matrix34::kIdentity);

      for (uint32_t iLeg = 0; iLeg < bb.m_owner->m_owner->data.numLegs; ++iLeg)
      {
        if (iLeg == iBackFootIndex)
          continue;

        Matrix34 desiredFootTM = bb.in.legEndRelativeToRoot[iLeg] * desiredPelvisTM;
        Matrix34 actualFootTM = *endTMs[iLeg];
        if (pDebugDrawInst)
        {
          pDebugDrawInst->drawMatrix(desiredFootTM, SCALE_DIST(1.0f));
        }

        const Vector3 delta = actualFootTM.translation() - desiredFootTM.translation();
        float fwd = delta.dot(bb.data.horizontalSupportTM.frontDirection());
        float side = delta.dot(bb.data.horizontalSupportTM.rightDirection());
        fwd /= bb.in.stepRecoveryParameters.fwdDistanceToTriggerStep;
        side /= bb.in.stepRecoveryParameters.sidewaysDistanceToTriggerStep;
        float normalisedDistanceSq = sqr(fwd) + sqr(side);

        // avoid recovery steps when legs are being made weaker
        normalisedDistanceSq *= minLegStrength;
        if (normalisedDistanceSq > maxNormalisedDistanceSq)
        {
          maxNormalisedDistanceSq = normalisedDistanceSq;
          iLegToStep = iLeg;
          targetStepTM = desiredFootTM;
        }
      }

      if (maxNormalisedDistanceSq > 1.0f)
      {
        // Try to get the feet back to the balance.
        float timeBeforeShiftingWeight = bb.in.stepRecoveryParameters.timeBeforeShiftingWeight;
        float weightShiftingTime = bb.in.stepRecoveryParameters.weightShiftingTime;
        float standingness = clampValue((bb.data.timeSinceLastStep - timeBeforeShiftingWeight) / weightShiftingTime, 0.0f, 1.0f);
        float supportWeighting = 1.0f - standingness;
        balanceParameters.supportPointWeightingPerLeg[iLegToStep] = clampValue(supportWeighting, 0.0f, 1.0f);
        if (standingness > 0.99f)
        {
          bb.data.needToStep = false; // prevent a normal step
          bb.out.recoveryLegStepTarget[iLegToStep] = targetStepTM;
          bb.out.recoveryLegStepTargetImportance[iLegToStep] = 1.0f;
        }
      }
    }
  }

  // Default to not stepping, and evaluate only if we need to step
  bool allowLimbStep[BodyBalance::rigMaxNumSupports];
  for (uint32_t i = 0; i < maxLimbIndex; ++i)
  {
    allowLimbStep[i] = false;
  }

  if (iSteppingLimb == maxLimbIndex)
  {
    // Decide which leg to step with, and set an output that allows stepping with that leg - the
    // connections will make it so the step overrides the balance. Each leg will be working out
    // where it would step to if it stepped, so we want to pick the most appropriate one.
    bool oneFootUp = false;
    for (uint32_t iLimb = 0; iLimb < maxLimbIndex; ++iLimb)
    {
      if (bb.data.enableStepOnLimbs[iLimb] > 0.0f && bb.feedIn.limbEndOnGroundAmounts[iLimb] < 0.5f)
      {
        oneFootUp = true;
        bb.data.needToStep = true;
        break;
      }
    }

    // Not already stepping
    if (bb.data.needToStep)
    {
      bb.out.evaluateStep = true;
    }

    // At the moment, if a foot is in the air (but not stepping) we'll try to step, but then only
    // with a foot if all the other feet are on the ground. This might be a little restrictive when
    // there are more than two legs.
    if (bb.data.needToStep || oneFootUp)
    {
      uint32_t iLimbToStep = maxLimbIndex;
      float longestStepLength = SCALE_DIST(0.1f);
      for (uint32_t iLimb = 0; iLimb < maxLimbIndex; ++iLimb)
      {
        if (!bb.data.enableStepOnLimbs[iLimb])
          continue;
        float stepLength = bb.feedIn.stepLengths[iLimb];
        // Evaluate this leg for stepping by checking what all the others are doing
        for (uint32_t iLimbOther = 0; iLimbOther < maxLimbIndex; ++iLimbOther)
        {
          if (!bb.data.enableStepOnLimbs[iLimbOther])
            continue;
          if (iLimbOther == iLimb)
            continue;
          // Don't step with a foot if the other is in the air
          if (bb.feedIn.limbEndOnGroundAmounts[iLimbOther] < 1.0f)
          {
            stepLength = 0.0f;
            break;
          }
        }
        if (stepLength > longestStepLength)
        {
          longestStepLength = stepLength;
          iLimbToStep = iLimb;
        }
      }
      if (iLimbToStep != maxLimbIndex)
      {
        allowLimbStep[iLimbToStep] = true;
        ++bb.data.numStepsTaken;
      }
      else
      {
        // default of no step is set above
      }
    }
  }
  else
  {
    // Already stepping - note we don't need to set evaluateStep because stepping will continue once started
    bb.data.timeSinceLastStep = 0.0f;
    // see if we need to abort a step due to none of the other legs being properly on the ground
    bool abortStep = true;
    for (uint32_t iLimb = 0; iLimb < maxLimbIndex; ++iLimb)
    {
      if (iLimb == iSteppingLimb)
        continue;
      if (!bb.data.enableStepOnLimbs[iLimb])
        continue;
      // stop stepping if the supporting limb is significantly off the ground
      if (bb.feedIn.limbEndOnGroundAmounts[iLimb] > 0.9f)
      {
        abortStep = false;
        break;
      }
    }
    if (!abortStep)
    {
      // continue step
      allowLimbStep[iSteppingLimb] = true;
    }
    else
    {
      // stop all stepping - it may start again next update
    }
    if (!abortStep)
    {
      bb.out.stabilisePelvisAmount = g_bodyBalancePelvisStabilisationDuringStepping;
    }
  }

  // copy the limb output into leg/arm outputs
  for (uint32_t i = 0; i < bb.m_owner->m_owner->data.numLegs; ++i)
  {
    bb.out.allowLegStep[i] = allowLimbStep[i];
    bb.out.allowLegStepImportance[i] = bb.data.balanceAmount;
  }
  for (uint32_t i = 0; i < bb.m_owner->m_owner->data.numArms; ++i)
  {
    bb.out.allowArmStep[i] = allowLimbStep[i + NetworkConstants::networkMaxNumLegs];
    bb.out.allowArmStepImportance[i] = 1.0f;
  }
}

//----------------------------------------------------------------------------------------------------------------------
static void smoothLimitedAcceleration(Vector3& pos,
                               Vector3& vel,
                               float dt,
                               const Vector3& targetPos,
                               const Vector3& targetVel,
                               float maxAccel)
{
  Vector3 newVel = (targetPos - pos) / dt;

  // prevent overshoot by calculating the max speed we can have in the direction towards
  // the target given that we cannot decelerate faster than maxAccel
  Vector3 deltaVel = newVel - vel;

  Vector3 translationDir = targetPos - pos;
  float distToTarget = translationDir.normaliseGetLength();
  float curVelAlongTranslation = vel.dot(translationDir);
  float targetVelAlongTranslation = targetVel.dot(translationDir);

  if (curVelAlongTranslation > targetVelAlongTranslation)
  {
    float timeToCatchUp = distToTarget / (curVelAlongTranslation - targetVelAlongTranslation);
    float maxCurVelAlongTranslation = targetVelAlongTranslation + timeToCatchUp * maxAccel;
    if (curVelAlongTranslation > maxCurVelAlongTranslation)
    {
      // replace the old component along the translation with the new max value
      newVel += translationDir * (maxCurVelAlongTranslation - newVel.dot(translationDir));
      deltaVel = newVel - vel;
    }
  }

  // clamp the acceleration
  float deltaVelMag = deltaVel.magnitude();
  if (deltaVelMag > maxAccel * dt)
    deltaVel *= maxAccel * dt / deltaVelMag;

  vel += deltaVel;
  pos += vel * dt;
}

//----------------------------------------------------------------------------------------------------------------------
// Note that the support frame is defined as the same as the spine and head - i.e. x fwd, y up, z right.
static void clampPelvisRelSupport(
  BodyBalance& bb,
  DebugInterface* pDebugDrawInst,
  const float timeStep)
{
  // Smooth the inputs
  // Now have targetPelvisRelSupport. However, it may be rather "extreme", or have changed very
  // suddenly, so limit the changes.
  if (bb.in.pelvisRelSupportImportance > 0.0f)
  {
    const BalancePoseClamping& balancePoseClamping = bb.in.balancePoseClamping;

    if (!balancePoseClamping.enablePoseClamping)
    {
      // If there's no clamping we still need to make sure we'll be ready if clamping does get
      // enabled.
      bb.data.targetPelvisRelSupport = bb.in.pelvisRelSupport;
      bb.data.targetPelvisRelSupportPosition = bb.data.targetPelvisRelSupport.translation();
      bb.data.targetPelvisRelSupportPositionRate.setToZero();
      bb.data.targetPelvisRelSupportOrientation = bb.data.targetPelvisRelSupport.toRotationVector();
      bb.data.targetPelvisRelSupportOrientationRate.setToZero();
      bb.data.initialisedTargetPelvisRelSupport = true;
      return;
    }

    if (!bb.data.initialisedTargetPelvisRelSupport)
    {
      // Initialise with the current pelvis relative to support, taken from physics
      bb.data.initialisedTargetPelvisRelSupport = true;
      Matrix34 invSupportTM = bb.data.supportTM;
      invSupportTM.invertFast();
      Matrix34 currentPelvisRelSupportTM = bb.m_owner->m_owner->data.spineLimbSharedStates[0].m_rootTM * invSupportTM;
      bb.data.targetPelvisRelSupportPosition = currentPelvisRelSupportTM.translation();
      bb.data.targetPelvisRelSupportOrientation = currentPelvisRelSupportTM.toRotationVector();
      bb.data.targetPelvisRelSupportPositionRate.setToZero();
      bb.data.targetPelvisRelSupportOrientationRate.setToZero();
      bb.data.lastTargetPelvisRelSupportPosition = bb.data.targetPelvisRelSupportPosition;
    }

    EPH_ASSERT(balancePoseClamping.pelvisPositionChangeTimescale >= 0.0f);
    EPH_ASSERT(balancePoseClamping.pelvisOrientationChangeTimescale >= 0.0f);

    // Smooth the position change by clamping the acceleration to a (rather arbitrary) fraction of
    // gravity
    smoothLimitedAcceleration(
      bb.data.targetPelvisRelSupportPosition,
      bb.data.targetPelvisRelSupportPositionRate,
      timeStep,
      bb.in.pelvisRelSupport.translation(),
      Vector3(Vector3::InitZero),
      0.5f * bb.m_owner->m_owner->data.gravityMagnitude);

    SmoothCD(
      bb.data.targetPelvisRelSupportOrientation,
      bb.data.targetPelvisRelSupportOrientationRate,
      timeStep,
      bb.in.pelvisRelSupport.toRotationVector(),
      balancePoseClamping.pelvisOrientationChangeTimescale);
    bb.data.targetPelvisRelSupport.fromRotationVector(bb.data.targetPelvisRelSupportOrientation);
    bb.data.targetPelvisRelSupport.translation() = bb.data.targetPelvisRelSupportPosition;

    // Clamp in roll/pitch/yaw space. Note that:
    // +ve pitch leans backwards
    // +ve roll leans to the right
    // +ve yaw turns to the left

    // Note that conversion from/to Euler is not terribly quick
    Vector3 rollYawPitch = bb.data.targetPelvisRelSupport.toEulerXYZ();
    float height = bb.data.targetPelvisRelSupport.translation().y;

    bb.data.targetPelvisRelSupport.translation().y -= height;

    // Rather than just clamping to the "box" of allowed perturbations, which results in a lot of
    // destabilisation when more than one parameter is near the limits, clamp to a 4D sphere so that
    // the allowed pitch range reduces when crouching, etc.

    // Normalise the deviations relative to the relevant limit
    float rollAmount = rollYawPitch.x > 0.0f ?
      rollYawPitch.x / balancePoseClamping.maxPelvisRoll : -rollYawPitch.x / balancePoseClamping.minPelvisRoll;
    float yawAmount  = rollYawPitch.y > 0.0f ?
      rollYawPitch.y / balancePoseClamping.maxPelvisYaw : -rollYawPitch.y / balancePoseClamping.minPelvisYaw;
    float pitchAmount = rollYawPitch.z > 0.0f ?
      rollYawPitch.z / balancePoseClamping.maxPelvisPitch : -rollYawPitch.z / balancePoseClamping.minPelvisPitch;
    float heightAmount = (balancePoseClamping.maxPelvisHeight - height) /
      (balancePoseClamping.maxPelvisHeight - balancePoseClamping.minPelvisHeight);

    float deviation = fastSqrt(
      sqr(rollAmount) + sqr(yawAmount) + sqr(pitchAmount) + sqr(heightAmount));

    if (balancePoseClamping.dynamicClamping)
    {
      // Also reduce the allowed range according to how stable we are - this helps when leaning back
      // whilst crouching, for example.
      float legIKOrientationError = bb.m_owner->m_owner->data.bodyLimbSharedState.m_averageOfLegsIKOrientationError
          / degreesToRadians(10.0f);
      SmoothCD(
        bb.data.smoothedLegIKOrientationError,
        bb.data.smoothedLegIKOrientationErrorRate,
        timeStep,
        legIKOrientationError,
        SCALE_TIME(2.0f));
      deviation += bb.data.smoothedLegIKOrientationError;
    }

    if (deviation > 1.0f)
    {
      rollAmount /= deviation;
      yawAmount /= deviation;
      pitchAmount /= deviation;
      heightAmount /= deviation;
    }

    rollYawPitch.x = rollAmount > 0.0f ?
      rollAmount * balancePoseClamping.maxPelvisRoll : -rollAmount * balancePoseClamping.minPelvisRoll;
    rollYawPitch.y = yawAmount > 0.0f ?
      yawAmount * balancePoseClamping.maxPelvisYaw : -yawAmount * balancePoseClamping.minPelvisYaw;
    rollYawPitch.z = pitchAmount > 0.0f ?
      pitchAmount * balancePoseClamping.maxPelvisPitch : -pitchAmount * balancePoseClamping.minPelvisPitch;
    height = balancePoseClamping.maxPelvisHeight -
      heightAmount * (balancePoseClamping.maxPelvisHeight - balancePoseClamping.minPelvisHeight);

    bb.data.targetPelvisRelSupport.fromEulerXYZ(rollYawPitch);
    bb.data.targetPelvisRelSupport.translation().y += height;

    Matrix34 desiredPelvisTM = bb.data.targetPelvisRelSupport * bb.data.supportTM;
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawMatrix(desiredPelvisTM, SCALE_DIST(2.0f));
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
// This also returns the maximum limb index that is used for support/stepping - this will normally
// be much smaller than the max number of limbs.
static uint32_t setSupportAndStepEnabledOnLimbs(BodyBalance& bb)
{
  float enableSupportOnLegs = bb.in.enableSupportOnLegs;
  float enableStepOnLegs = bb.in.enableStepOnLegs;
  float enableSupportOnArms = bb.in.enableSupportOnArms;
  float enableStepOnArms = bb.in.enableStepOnArms;
  for (size_t iLeg = 0; iLeg < bb.m_owner->m_owner->data.numLegs; ++iLeg)
  {
    bb.data.enableSupportOnLimbs[iLeg] = enableSupportOnLegs;
    bb.data.enableStepOnLimbs[iLeg] = enableStepOnLegs;
  }
  for (size_t iArm = 0; iArm < bb.m_owner->m_owner->data.numArms; ++iArm)
  {
    bb.data.enableSupportOnLimbs[iArm + NetworkConstants::networkMaxNumLegs] = enableSupportOnArms;
    bb.data.enableStepOnLimbs[iArm + NetworkConstants::networkMaxNumLegs] = enableStepOnArms;
  }
  uint32_t maxLimbIndex =
    (enableSupportOnArms || enableStepOnArms) ?
      NetworkConstants::networkMaxNumLegs + bb.m_owner->m_owner->data.numArms :
      bb.m_owner->m_owner->data.numLegs;
  return maxLimbIndex;
}

//----------------------------------------------------------------------------------------------------------------------
// This should be called if we give up balancing and want to clear our internal balance state just
// before an early out
static void clearBalanceData(BodyBalance& bb)
{
  for (uint32_t iLimb = 0; iLimb < BodyBalance::rigMaxNumSupports; ++iLimb)
  {
    bb.data.limbWeights[iLimb] = 0.0f;
    bb.data.supportPointWeightingPerLimb[iLimb] = 0.0f;
  }
  bb.data.balanceAmount = 0.0f;
}

//----------------------------------------------------------------------------------------------------------------------
void BodyBalance::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  BodyBalance& bb = *this; // for the SCALE_* macros

  // Outputs are recomputed every frame.
  out = Outputs();

  if (in.balanceParametersImportance == 0.0f) // can happen if the BI is disabled
    return;
  // This is non-const because it (the support weightings) gets modified
  BalanceParameters balanceParameters = in.balanceParameters;

  // Need to call this at the start of update and feedback because limb support/step may get
  // enabled/disabled
  const uint32_t maxLimbIndex = setSupportAndStepEnabledOnLimbs(*this);

  // Pose clamping
  clampPelvisRelSupport(*this, pDebugDrawInst, timeStep);

  // Jump start some smoothed values
  if (data.isFirstUpdate)
  {
    data.isFirstUpdate = false;
    for (uint32_t i = 0; i < m_owner->m_owner->data.numLegs; ++i)
    {
      float supportStrength = 1.0f - balanceParameters.balanceWeaknessPerLeg[i];
      data.smoothedLegStrength[i] = clampValue(supportStrength, 0.0f, 1.0f);
    }
    for (uint32_t i = 0; i < m_owner->m_owner->data.numArms; ++i)
    {
      float supportStrength = 1.0f - balanceParameters.balanceWeaknessPerArm[i];
      data.smoothedArmStrength[i] = clampValue(supportStrength, 0.0f, 1.0f);
    }
  }

  // Update a few things that get used here
  const Vector3 COMPos = m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState.getPosition();
  float staticBalanceAmount = clampValue(
    getBalanceAmount(*this, pDebugDrawInst, balanceParameters, COMPos, data.effectiveGravityDir * -1.0f), 0.0f, 2.0f);
  data.needToStep = staticBalanceAmount < 1.0f;

  // Keep track of when we last stepped. This will be zeroed in the stepping logic code (but we
  // increment it here since that logic is not called if we've fallen over, and we can't step when
  // fallen).
  data.timeSinceLastStep += timeStep;

  // First check to see if we consider ourselves balanced at all - we could be statically unbalanced
  // but still OK, because we're stepping.
  float oldBalanceAmount = data.balanceAmount;
  data.balanceAmount = clampValue(
    getBalanceAmount(*this, pDebugDrawInst, balanceParameters, COMPos, m_owner->m_owner->data.up), 0.0f, 1.0f);
  // The limbs might be externally supported, in which case we treat things as if we're being helped
  // to balance.
  if (data.balanceAmount == 0.0f && !feedIn.isSupportedByConstraint)
  {
    clearBalanceData(*this);
    return;
  }

  // up in the air?
  if (!feedIn.isSupportedByConstraint)
  {
    float onGroundAmount = 0.0f;
    for (uint32_t iLimb = 0; iLimb < maxLimbIndex; ++iLimb)
      onGroundAmount += feedIn.limbEndOnGroundAmounts[iLimb];
    if (onGroundAmount == 0.0f)
    {
      clearBalanceData(*this);
      return;
    }
  }

  // Now, we're going to try to balance
  if (staticBalanceAmount > 0.0f || data.needToStep)
  {
    Matrix34 desiredPelvisTransform;

    // decide whether to request a start/stop of stepping
    handleSteppingLogic(*this, maxLimbIndex, balanceParameters, pDebugDrawInst);

    // Calculate the main variables used in analysing the current balance situation
    BalanceUpdateData balanceUpdateData;
    calculateBalanceUpdateData(*this, pDebugDrawInst, balanceParameters, balanceUpdateData);

    desiredPelvisTransform = getBalanceDesiredPelvisTransform(
      *this,
      pDebugDrawInst,
      balanceParameters,
      balanceUpdateData);

    // Arms. Waving arms whilst stepping tends to destabilise... but it looks good!
    if (balanceParameters.spinAmount > 0.0f && data.balanceAmount > 0.0f && !feedIn.isDoingRecoveryStep)
    {
      useArmsToBalance(*this, timeStep);
    }

    out.desiredPelvisTM = desiredPelvisTransform;
    out.desiredPelvisTMImportance = 1.0f;
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawMatrix(desiredPelvisTransform, SCALE_DIST(0.5f));
      pDebugDrawInst->drawMatrix(in.pelvisRelSupport * data.supportTM, SCALE_DIST(0.2f));
    }

    // We only need to set the desired spine end (chest) TM if we're supporting with the arms.
    if (in.enableSupportOnArms)
    {
      const Matrix34& spinePoseEndRelativeToRoot =
        (in.spinePoseEndRelativeToRootImportance[0] > 0.0f) ?
          in.spinePoseEndRelativeToRoot[0] :
          m_owner->m_owner->data.defaultPoseEndsRelativeToRoot[MyNetworkData::firstSpineNetworkIndex];
      Matrix34 desiredChestTransform = spinePoseEndRelativeToRoot * desiredPelvisTransform;
      out.desiredChestTM = desiredChestTransform;
      out.desiredChestTMImportance = 1.0f;
      if (pDebugDrawInst)
      {
        pDebugDrawInst->drawMatrix(desiredChestTransform, SCALE_DIST(10.0f));
      }
    }

    out.averageSupportingLimbContactNormal = data.averageSupportingLimbContactNormal;
    out.averageSupportingLimbContactNormalImportance = 1.0f;

    // Set the target pelvis TM - what we want to actually achieve (not necessarily what we're
    // driving towards).
    Matrix34 targetPelvisTM = data.targetPelvisRelSupport * data.horizontalSupportTM;
    Vector3 horCOMOffsetFromPelvis = (balanceUpdateData.balancePoint - balanceUpdateData.pelvisMatrix.translation()).
      getComponentOrthogonalToDir(data.effectiveGravityDir);
    targetPelvisTM.translation() -= horCOMOffsetFromPelvis;

    out.targetPelvisTM = targetPelvisTM;
    out.targetPelvisTMImportance = 1.0f;

  } // staticBalanceAmount > 0 || data.needToStep
  else
  {
    // Might get here if we can't step (i.e. not enabled) and very unbalanced, in which case we give
    // up.
    clearBalanceData(*this);
    return;
  }

  // At this point we should have set a balance target, but we also want to output a strength.

  // disable balance when the last limb has left the ground completely
  float maxLimbOnGroundAmount = 0.0f;
  for (uint32_t iLimb = 0; iLimb < maxLimbIndex; ++iLimb)
  {
    float limbOnGroundAmount = feedIn.limbEndOnGroundAmounts[iLimb] * data.enableSupportOnLimbs[iLimb];
    if (limbOnGroundAmount > maxLimbOnGroundAmount)
    {
      maxLimbOnGroundAmount = limbOnGroundAmount;
    }
  }

  // Smooth the strength changes
  float strengthSmoothTime = SCALE_TIME(1.0f);
  for (uint32_t i = 0; i < m_owner->m_owner->data.numLegs; ++i)
  {
    const uint32_t iLimb = i;

    float supportStrength = 1.0f - balanceParameters.balanceWeaknessPerLeg[i];
    SmoothCD(data.smoothedLegStrength[i], data.smoothedLegStrengthRate[i], timeStep, supportStrength, strengthSmoothTime);
    data.smoothedLegStrength[i] = clampValue(data.smoothedLegStrength[i], 0.0f, 2.0f);
    supportStrength = data.smoothedLegStrength[i] * maxLimbOnGroundAmount;

    out.legSupportStrengthScales[i] = supportStrength;
    out.legSupportStrengthScalesImportance[i] = 1.0f;
    // avoid putting the CoM over a weak leg
    data.limbWeights[iLimb] = supportStrength * supportStrength * data.enableSupportOnLimbs[iLimb];
    data.supportPointWeightingPerLimb[iLimb] = balanceParameters.supportPointWeightingPerLeg[i];
  }
  for (uint32_t i = 0; i < m_owner->m_owner->data.numArms; ++i)
  {
    const uint32_t iLimb = NetworkConstants::networkMaxNumLegs + i;

    float supportStrength = 1.0f - balanceParameters.balanceWeaknessPerArm[i];
    SmoothCD(data.smoothedArmStrength[i], data.smoothedArmStrengthRate[i], timeStep, supportStrength, strengthSmoothTime);
    data.smoothedArmStrength[i] = clampValue(data.smoothedArmStrength[i], 0.0f, 2.0f);
    supportStrength = data.smoothedArmStrength[i] * maxLimbOnGroundAmount;

    if (data.enableSupportOnLimbs[iLimb] > 0.0f)
    {
      // Only output a support strength if support on arms is enabled
      out.armSupportStrengthScales[i] = supportStrength;
      out.armSupportStrengthScalesImportance[i] = 1.0f;
    }
    // avoid putting the CoM over a weak arm
    data.limbWeights[iLimb] = supportStrength * supportStrength * data.enableSupportOnLimbs[iLimb];
    data.supportPointWeightingPerLimb[iLimb] = balanceParameters.supportPointWeightingPerArm[i];
  }

  // Set some additional outputs used when we're balancing
  out.groundVelocity = data.groundVel;
  out.supportTM = data.horizontalSupportTM;
  out.supportTMImportance = 1.0f;

  out.spineDampingIncrease = 1.0f;
}

//----------------------------------------------------------------------------------------------------------------------
void BodyBalance::feedback(float timeStep, DebugInterface* pDebugDrawInst)
{
  BodyBalance& bb = *this; // for the SCALE_* macros

  // Outputs are recomputed every frame.
  feedOut = FeedbackOutputs();

  // Need to call this at the start of update and feedback because limb support/step may get
  // enabled/disabled
  const uint32_t maxLimbIndex = setSupportAndStepEnabledOnLimbs(*this);
  const HandFootTransform* endTMs[NetworkConstants::networkMaxNumLegs + NetworkConstants::networkMaxNumArms];
  getLimbEndTMs(*this, &endTMs[0]);

  data.isStepping = false;
  for (uint32_t iLimb = 0; iLimb < maxLimbIndex; ++iLimb)
  {
    if (feedIn.isStepping[iLimb])
    {
      data.isStepping = true;
      break;
    }
  }

  const BalanceParameters& balanceParameters = in.balanceParameters;

  Vector3 lastSupportPos = data.supportTM.translation();
  if (data.needToInitialiseSupportTM)
  {
    // On the first feedback update the behaviour interface won't have updated, so instead get the
    // info from the balanceBehaviourFeedback module. Don't do that normally because on normal
    // updates it can be a frame out of date.
    if (feedIn.enableSupportOnLegs && feedIn.enableSupportOnArms)
    {
      if (m_owner->feedIn.averageOfSupportingHandsAndFeetImportance > 0.0f)
      {
        data.supportTM.translation() = m_owner->feedIn.averageOfSupportingHandsAndFeet;
      }
      else
      {
        data.supportTM.translation() = m_owner->m_owner->data.bodyLimbSharedState.m_averageOfHandsAndFeetTM.translation();
      }
    }
    else if (feedIn.enableSupportOnArms)
    {
      if (m_owner->feedIn.averageOfSupportingHandsImportance > 0.0f)
      {
        data.supportTM.translation() = m_owner->feedIn.averageOfSupportingHands;
      }
      else
      {
        data.supportTM.translation() = m_owner->m_owner->data.bodyLimbSharedState.m_averageOfHandsTM.translation();
      }
    }
    else if (m_owner->feedIn.averageOfSupportingFeetImportance > 0.0f)
    {
      data.supportTM.translation() = m_owner->feedIn.averageOfSupportingFeet;
    }
    else
    {
      data.supportTM.translation() = m_owner->m_owner->data.bodyLimbSharedState.m_averageOfFeetTM.translation();
    }

    lastSupportPos = data.supportTM.translation();
  }
  else
  {
    float totalWeight = 0.0f;
    for (size_t iLimb = 0; iLimb < maxLimbIndex; ++iLimb)
    {
      totalWeight += data.limbWeights[iLimb] * data.supportPointWeightingPerLimb[iLimb];
    }
    if (totalWeight > g_minImportanceForJunction)
    {
      data.supportTM.translation().setToZero();
      float minY = SCALE_DIST(9999999.0f);
      for (uint32_t iLimb = 0; iLimb < maxLimbIndex; ++iLimb)
      {
        if (data.enableSupportOnLimbs[iLimb] > 0.0f)
        {
          if (endTMs[iLimb]->translation().dot(m_owner->m_owner->data.up) < minY)
          {
            minY = endTMs[iLimb]->translation().dot(m_owner->m_owner->data.up);
          }
          data.supportTM.translation() += endTMs[iLimb]->translation() *
            data.limbWeights[iLimb] * data.supportPointWeightingPerLimb[iLimb];
        }
      }
      data.supportTM.translation() /= totalWeight;
      data.supportTM.translation() += m_owner->m_owner->data.up *
        (minY - data.supportTM.translation().dot(m_owner->m_owner->data.up));
    }
    else
    {
      if (in.enableSupportOnLegs && in.enableSupportOnArms)
      {
        if (m_owner->feedIn.averageOfSupportingHandsAndFeetImportance > 0.0f)
        {
          data.supportTM.translation() = m_owner->feedIn.averageOfSupportingHandsAndFeet;
        }
        else
        {
          data.supportTM.translation() = m_owner->m_owner->data.bodyLimbSharedState.m_averageOfHandsAndFeetTM.translation();
        }
      }
      else if (in.enableSupportOnArms)
      {
        if (m_owner->feedIn.averageOfSupportingHandsImportance > 0.0f)
        {
          data.supportTM.translation() = m_owner->feedIn.averageOfSupportingHands;
        }
        else
        {
          data.supportTM.translation() = m_owner->m_owner->data.bodyLimbSharedState.m_averageOfHandsTM.translation();
        }
      }
      else if (m_owner->feedIn.averageOfSupportingFeetImportance > 0.0f)
      {
        data.supportTM.translation() = m_owner->feedIn.averageOfSupportingFeet;
      }
      else
      {
        data.supportTM.translation() = m_owner->m_owner->data.bodyLimbSharedState.m_averageOfFeetTM.translation();
      }
    }
  }

  // Calculate supportTM orientation based on the foot directions and COM motion, with smoothing

  // Calculate the motion of the ground under the feet/hands, and the floor normal
  const ContactInfo* limbEndContacts[NetworkConstants::networkMaxNumLimbs];
  getLimbEndContacts(*this, limbEndContacts);
  Vector3 groundVel(Vector3::InitZero);
  float totalWeight = 0.0f;
  data.averageSupportingLimbContactNormal.setToZero();
  data.groundContactPoint.setToZero();
  for (uint32_t iLimb = 0; iLimb < maxLimbIndex; ++iLimb)
  {
    if (data.enableSupportOnLimbs[iLimb] != 0.0f)
    {
      if (limbEndContacts[iLimb]->inContact)
      {
        float weight = data.limbWeights[iLimb];
        if (weight > 0.0f)
        {
          weight += 1e-8f; // Tiny weights do not normalise properly!
        }
        totalWeight += weight;
        groundVel += limbEndContacts[iLimb]->lastVelocity * weight;
        data.averageSupportingLimbContactNormal += limbEndContacts[iLimb]->lastNormal * weight;
        data.groundContactPoint += endTMs[iLimb]->translation() * weight;
      }
    }
  }
  if (totalWeight > 0.0f)
  {
    groundVel /= totalWeight;
    data.averageSupportingLimbContactNormal.normalise();
    data.groundContactPoint /= totalWeight;
  }
  else
  {
    data.averageSupportingLimbContactNormal = m_owner->m_owner->data.up;
    data.groundContactPoint = data.supportTM.translation();
  }

  Vector3 groundAccel = (groundVel - data.lastGroundVel) / timeStep;
  data.lastGroundVel = groundVel;

  /// COMVel isn't very good on transitioning into balance from SK, so effectively disable its
  /// effects.
  if (data.needToInitialiseSupportTM)
  {
    data.COMVel = groundVel;
  }
  else
  {
    data.COMVel = m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState.getVelocity();
  }

  // A small amount of smoothing is needed because otherwise the jitter from standing on smallish
  // objects messes up the balance horribly.
  float groundSmoothTime = SCALE_TIME(0.05f);
  SmoothCD(data.groundVel, data.groundVelRate, timeStep, groundVel, groundSmoothTime);
  SmoothCD(data.groundAccel, data.groundAccelRate, timeStep, groundAccel, groundSmoothTime);

  // Want to balance against an effective gravity direction that includes the tendency to decelerate
  // towards the floor motion
  data.effectiveGravityDir = m_owner->m_owner->data.gravity;

  // Lean into motion caused by accelerating floors. Remove the component along the acceleration
  // direction since it doesn't affect us when not leaning - i.e. if we're on a platform that's
  // accelerating upwards, we don't need to crouch/straighten.
  Vector3 horGroundAccel = data.groundAccel.getComponentOrthogonalToDir(m_owner->m_owner->data.down);
  data.effectiveGravityDir -= horGroundAccel;

  // When moving relative to the floor (mainly after stepping), we want to decelerate, so lean away
  // from the ground-relative motion. Note that it's tempting to calculate this exactly, assuming an
  // inverted pendulum, but that results in fairly big target angles at low velocity, triggering the
  // stepping etc. Also add in the balance velocity error as a target. Don't lean to decelerate when
  // stepping as that results in very lumpy stepping.
  float decelerateFrac = (data.isStepping) ? 0.0f : 1.0f;
  data.effectiveGravityDir += ((data.COMVel - data.groundVel) * decelerateFrac) *
    m_owner->m_owner->data.gravityMagnitude * balanceParameters.decelerationAmount;

  // Normalise the effective gravity direction and debug draw it
  data.effectiveGravityDir.normalise();

  // Calculate velocity of the CoM relative to the feet
  Vector3 COMVelRelGround = data.COMVel - data.groundVel;
  data.horCOMVelRelGround = COMVelRelGround.getComponentOrthogonalToDir(data.effectiveGravityDir);

  // Draw some useful things
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(
      m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState.getPosition(),
      m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState.getVelocity(), Vector3(0.0f, 1.0f, 0.0f)); // Green = CoM vel
    pDebugDrawInst->drawVector(
      m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState.getPosition(),
      data.horCOMVelRelGround, Vector3(0.0f, 0.0f, 1.0f)); // Blue = CoM vel relative to feet
  }

  // Calculate the support direction. Note that unless supporting on hands and feet, for now we just
  // use the foot/hand directions even though they might not even be limited, so won't always give us a
  // sensible orientation. Really should use the relative positions too - perhaps comparing to the
  // balance pose? MORPH-11182
  Vector3 supportForward(Vector3::InitZero);
  if (data.needToInitialiseSupportTM)
  {
    for (uint32_t iLimb = 0; iLimb < maxLimbIndex; ++iLimb)
    {
      supportForward += endTMs[iLimb]->pointDirection();
    }
  }
  else if (
    in.enableSupportOnLegs &&
    in.enableSupportOnArms &&
    m_owner->feedIn.averageOfSupportingHandsImportance > 0.0f &&
    m_owner->feedIn.averageOfSupportingFeetImportance > 0.0f)
  {
    // This assumes left/right symmetry, which will often be the case. However, perhaps we should
    // also use the supportPointWeightingPerLimb values. See MORPH-11183
    supportForward = m_owner->feedIn.averageOfSupportingHands - m_owner->feedIn.averageOfSupportingFeet;
  }
  else
  {
    for (uint32_t iLimb = 0; iLimb < maxLimbIndex; ++iLimb)
    {
      // Allow small minimum weighting so we get a direction even when all feet are up
      supportForward += endTMs[iLimb]->pointDirection() *
        maximum(feedIn.limbEndOnGroundAmounts[iLimb], 0.1f) * data.enableSupportOnLimbs[iLimb];
    }
  }

  // Bias the forwards direction to follow the step direction - the amount is not hugely important.
  if (data.isStepping)
  {
    supportForward += 2.0f * feedIn.stepDir;
  }

  if (supportForward.magnitudeSquared() > 0.0f && data.needToInitialiseSupportTM)
  {
    data.needToInitialiseSupportTM = false;
    data.supportTM.frontDirection() = supportForward;
  }
  else
  {
    // Smooth the support direction
    SmoothCD(data.supportTM.frontDirection(), data.supportForwardRate, timeStep,
      supportForward, SCALE_TIME(g_bodyBalanceSupportDirSmoothTime));
  }

  Vector3 targetSupportForward = data.supportTM.frontDirection();
  data.supportTM.createFromUpAlignedByForward(
    data.effectiveGravityDir * -1.0f, targetSupportForward, data.supportTM.translation());

  // Finally offset the supportTM according to the behaviour offsets
  data.supportTM.translation() += data.supportTM.frontDirection() * balanceParameters.supportFwdOffset;
  data.supportTM.translation() += data.supportTM.rightDirection() * balanceParameters.supportRightOffset;

  // also apply the requested horizontal offset
  float balanceUsingAnimationHorizontalPelvisOffsetAmount = in.balanceUsingAnimationHorizontalPelvisOffsetAmount;
  if (in.pelvisRelSupportImportance > 0.0f && data.initialisedTargetPelvisRelSupport)
  {
    const Vector3& pelvisRelSupport = data.targetPelvisRelSupport.translation();
    data.supportTM.translation() += data.supportTM.frontDirection() *
      (pelvisRelSupport.x * (1.0f - balanceUsingAnimationHorizontalPelvisOffsetAmount));
    data.supportTM.translation() += data.supportTM.rightDirection() *
      (pelvisRelSupport.z * (1.0f - balanceUsingAnimationHorizontalPelvisOffsetAmount));
  }

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawMatrix(data.supportTM, SCALE_DIST(2.0f));
  }

  // Also calculate a horizontal version of the support TM.
  data.horizontalSupportTM.createFromUpAlignedByForward(
    m_owner->m_owner->data.up, data.supportTM.frontDirection(), data.supportTM.translation());

  // output support position and movement - but only if balancing to some degree. However, we
  // calculate it always for internal use (seems rather expensive).
  if (data.balanceAmount > 0.0f || feedIn.isSupportedByConstraint)
  {
    // Remove the tilting component from the supportTM, since that's only used internally.
    feedOut.supportTM = data.horizontalSupportTM;
    feedOut.supportTMImportance = 1.0f;

    // Calculate/output the velocity of the supporting parts (this isn't meant to
    // be the velocity of the supporting surface!).
    Vector3 supportVelocity = (data.supportTM.translation() - lastSupportPos) / timeStep;
    feedOut.supportVelocity = supportVelocity;
  }

  float maxLimbOnGroundAmount = 0.0f;
  if (!feedIn.isSupportedByConstraint) // limbs may also be externally supported
  {
    if (data.balanceAmount > 0.0f)
    {
      for (uint32_t iLimb = 0; iLimb < maxLimbIndex; ++iLimb)
      {
        if (data.enableSupportOnLimbs[iLimb] > 0.0f)
        {
          // The limb end on ground amount will gradually ramp down if the foot lifts off the floor.
          // This can be good - it stops balance giving up completely just because he lifts off the
          // floor a bit. However, if he loses the floor entirely then he should claim to be not
          // balanced as quick as possible. This is done in the Leg code.
          maxLimbOnGroundAmount = maximum(feedIn.limbEndOnGroundAmounts[iLimb], maxLimbOnGroundAmount);
        }
      }
    }
  }
  else
  {
    maxLimbOnGroundAmount = 1.0f;
  }
  feedOut.balanceAmount = data.balanceAmount * maxLimbOnGroundAmount;

  // feedOut.isStepping = isBoolSet(feedIn.isStepping[*])
  feedOut.isStepping = data.isStepping;

  if (pDebugDrawInst)
  {
    // debug draw the support amount
    float balanceAmount = feedOut.balanceAmount;
    Vector3 a = m_owner->m_owner->data.spineLimbSharedStates[0].m_endTM.translation()
      + SCALE_DIST(m_owner->m_owner->data.up);
    Vector3 b = a + SCALE_DIST(m_owner->m_owner->data.up) * balanceAmount;
    Vector3 c = a + SCALE_DIST(m_owner->m_owner->data.up);
    pDebugDrawInst->drawLine(a, b, Vector3(0.0f, 1.0f, 0.0f)); // green for good
    pDebugDrawInst->drawLine(b, c, Vector3(1.0f, 0.0f, 0.0f)); // red for bad
  }
}

//----------------------------------------------------------------------------------------------------------------------
void BodyBalance::entry()
{
  data.isFirstUpdate = true;
  data.continueArmsTimer = 0.0f;
  data.supportTM.identity();
  data.horizontalSupportTM.identity();
  data.groundContactPoint.setToZero();
  data.supportForwardRate.setToZero();
  data.groundVel.setToZero();
  data.groundVelRate.setToZero();
  data.lastGroundVel.setToZero();
  data.groundAccel.setToZero();
  data.groundAccelRate.setToZero();
  data.COMVel.setToZero();
  data.horCOMVelRelGround.setToZero();
  data.effectiveGravityDir = m_owner->m_owner->data.down;
  data.averageSupportingLimbContactNormal = m_owner->m_owner->data.up;
  data.balanceAmount = 1.0f;
  data.numStepsTaken = 0;
  data.timeSinceLastStep = 0.0f; // A bit arbitrary
  data.needToInitialiseSupportTM = true;

  data.sidewaysPosErrorFrac = data.forwardsPosErrorFrac = 0.0f;

  int iLimb = 0;
  for (size_t iLeg = 0; iLeg < NetworkConstants::networkMaxNumLegs; ++iLeg, ++iLimb)
  {
    data.enableSupportOnLimbs[iLimb] = 0.0f;
    data.enableStepOnLimbs[iLimb] = 0.0f;
    data.smoothedLegStrength[iLeg] = 1.0f;
    data.smoothedLegStrengthRate[iLeg] = 0.0f;
  }
  for (size_t iArm = 0; iArm < NetworkConstants::networkMaxNumArms; ++iArm, ++iLimb)
  {
    data.enableSupportOnLimbs[iLimb] = 0.0f;
    data.enableStepOnLimbs[iLimb] = 0.0f;
    data.smoothedArmStrength[iArm] = 1.0f;
    data.smoothedArmStrengthRate[iArm] = 0.0f;
  }

  data.initialisedTargetPelvisRelSupport = false;
  data.targetPelvisRelSupportPosition.setToZero();
  data.targetPelvisRelSupportOrientation.setToZero();
  data.targetPelvisRelSupportPositionRate.setToZero();
  data.targetPelvisRelSupportOrientationRate.setToZero();
  data.targetPelvisRelSupport.identity();

  data.smoothedLegIKOrientationError = 0.0f;
  data.smoothedLegIKOrientationErrorRate = 0.0f;
}

} // namespace eph
