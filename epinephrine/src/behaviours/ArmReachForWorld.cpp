// ArmReachForWorld module implementation (ported, in simplified form, from
// ArmReachForWorldImpl.cpp - see ArmReachForWorld.h for the scope-reduction
// notes).

#include "epinephrine/behaviours/ArmReachForWorld.h"

#include "epinephrine/behaviours/Arm.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/behaviours/Reach.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// Swivel heuristic feature: calculates the swivel amount according to where the target is.
static float swivelHeuristicUpdateAux(const ArmReachForWorld& reach, const Vector3& ikTgt)
{
  const MyNetworkData& networkData = reach.m_owner->m_owner->data;
  const ArmAndLegLimbSharedState& limbState = networkData.armLimbSharedStates[reach.m_owner->data.childIndex];

  const Vector3 chestPos = limbState.m_reachLimit.m_transform.translation();
  Vector3 spineUpDir(chestPos - networkData.spineLimbSharedStates[0].m_rootTM.translation());
  spineUpDir.fastNormalise();
  const Vector3 shoulderPos = limbState.m_reachLimit.m_transform.translation();

  // shoulderToSpineLoca and direction and magnitude
  Vector3 shoulderToSpineLoca(chestPos - shoulderPos);
  shoulderToSpineLoca -= (spineUpDir.dot(shoulderToSpineLoca) * spineUpDir);
  const float shoulderToSpineDistance = fastSqrt(shoulderToSpineLoca.magnitudeSquared());
  Vector3 shoulderToSpineLocaDir(shoulderToSpineLoca);
  shoulderToSpineLocaDir.fastNormalise();
  const Vector3 shoulderPointOnSpine = shoulderPos + shoulderToSpineLoca;

  // spine to target projection (target is projected onto a cylinder with axis the spine up dir and radius the
  // shoulder to spine distance)
  Vector3 spineToTarget((ikTgt - chestPos).getComponentOrthogonalToDir(spineUpDir));
  spineToTarget.fastNormalise();
  spineToTarget *= shoulderToSpineDistance;
  const Vector3 targetProjection = shoulderPointOnSpine + spineToTarget;

  // shoulderToTarget
  const Vector3 shoulderToTargetProjection(targetProjection - shoulderPos);
  const float shoulderToTargetProjectionDotShoulderToSpineLocaDir =
    shoulderToTargetProjection.dot(shoulderToSpineLocaDir);

  // Swivel amount heuristic. First by height of target. If height is above shoulder or below shoulder,
  // but "above elbow" denoted by half arm length) we base the heuristic on that height offset otherwise we
  // base the heuristic on the lateral offset
  const float halfArmLength = reach.m_owner->data.length * 0.5f;
  const float tgtToShoulder = (shoulderPos - ikTgt).dot(spineUpDir);
  float swivelAmount = 0.0f;
  // above shoulder
  if (tgtToShoulder < 0.0f)
  {
    swivelAmount = -0.5f;
  }
  // above half arm length
  else if (tgtToShoulder < halfArmLength)
  {
    swivelAmount = -0.5f * ((halfArmLength - tgtToShoulder) / halfArmLength);
  }
  // below half arm length
  else
  {
    // (reference: divides by the shoulder to spine distance, which is zero there since the chest and
    // shoulder positions are the same point; the degenerate case is guarded here)
    if (shoulderToSpineDistance > 1e-6f)
    {
      swivelAmount =
        (shoulderToTargetProjectionDotShoulderToSpineLocaDir - shoulderToSpineDistance) / shoulderToSpineDistance;
      swivelAmount = clampValue(swivelAmount, -1.0f, 1.0f);
    }
  }
  return swivelAmount;
}

//----------------------------------------------------------------------------------------------------------------------
// Calculates a "reach sphere", (approximation to the reach workspace) and if ikTgt is not within it then this is
// projected onto the surface. Returns true if ikTgt is modified, false otherwise.
//
// The reach sphere calculation accounts for whether the character is in support or not as follows.
// If the character is not supported (balancing) the sphere is centered at the current position of the arm reach
// limit and has radius arm reach length (limb length scaled by maxReachScale); in support the sphere is centered
// on a point at pelvis height vertically (direction opposing gravity) above the support with radius the sum of
// arm and spine lengths.
static bool calculatePointProjectedIntoReachSphere(
  const ArmReachForWorld& reach, Vector3& ikTgt, DebugInterface* pDebugDrawInst)
{
  // We assume that the target is inside the reach sphere and there is no projection required, this is
  // determined below and the following flag set as required.
  bool targetModified = false;

  // Determine reach workspace: a sphere with position and radius depending on whether character is in support
  // or not.
  // - no support case: "reach radius" is arm reach length, position is arm reach limit position.
  // - in support case: "reach radius" is spine plus arm lengths, position is leg length above the support.
  float reachRadius;
  Vector3 reachSpherePos;
  const float armLength = reach.data.maxReach;
  const MyNetworkData& networkData = reach.m_owner->m_owner->data;

  // - no support case
  if (reach.in.supportTMImportance == 0.0f)
  {
    reachRadius = armLength;
    reachSpherePos =
      networkData.armLimbSharedStates[reach.m_owner->data.childIndex].m_reachLimit.m_transform.translation();
  }
  // - in support case
  else
  {
    const float legLength = networkData.defaultPoseLimbLengths[networkData.firstLegRigIndex];
    const float spineLength = networkData.defaultPoseLimbLengths[networkData.firstSpineRigIndex];

    reachRadius = spineLength + armLength;
    reachSpherePos = reach.in.supportTM.translation() + networkData.up * legLength;
  }

  // Determine if the target is outside the reach sphere, if so project it onto the surface and set the
  // return flag.
  const float targetDistanceFromReachCentre = fastSqrt((ikTgt - reachSpherePos).magnitudeSquared());
  if (targetDistanceFromReachCentre > reachRadius)
  {
    ikTgt = reachSpherePos + (ikTgt - reachSpherePos).getNormalised() * reachRadius;
    targetModified = true;
  }

  if (pDebugDrawInst)
  {
    const float pointSize = scaleDist(0.1f, reach.m_owner->data.dimensionalScaling);
    pDebugDrawInst->drawPoint(ikTgt, pointSize, Vector3(0.5f, 1.0f, 1.0f));
    pDebugDrawInst->drawSphere(reachSpherePos, reachRadius, Vector3(0.5f, 0.5f, 1.0f));
  }

  return targetModified;
}

//----------------------------------------------------------------------------------------------------------------------
void ArmReachForWorld::create(Arm* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* ArmReachForWorld::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void ArmReachForWorld::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  out.controlImportance = 0.0f;

  // No limb control means there's no reaching to be done so neither update() nor feedback() need run.
  // The importance is referenced here in update() and again in feedback() so it is cached here even if 0.
  data.reachImportance = in.limbControlImportance;
  if (data.reachImportance == 0.0f)
  {
    return;
  }

  // Limb control input must be accompanied by some reach params. In release we just won't reach, but we
  // zero the internal reachImportance so feedback() also returns.
  if (in.reachParamsImportance == 0.0f)
  {
    data.reachImportance = 0.0f;
    return;
  }

  const ReachWorldParameters& reachParameters = in.reachParams;

  // Derive a maximum reach length as the anatomical reach length scaled by the user specified scale (we
  // require a lower bound on this greater than zero for numerical stability).
  data.maxReach = m_owner->data.length * reachParameters.maxReachScale;
  EPH_ASSERT(data.maxReach > 0.001f);

  // Grab the current reach target input.
  const LimbControl& limbControl = in.limbControl;
  Vector3 ikTgt = limbControl.getTargetPos();

  // Filter unreachable target: if necessary we project the limbcontrol onto a "reach sphere" (approximation
  // of the arm or, in support, the full-body reach workspace). If the target is modified (iff deemed out of
  // reach) we adjust the reach importance by the user specified multiplier.
  if (calculatePointProjectedIntoReachSphere(*this, ikTgt, pDebugDrawInst))
  {
    data.reachImportance *= reachParameters.unreachableTargetImportanceScale;
  }

  // Grab the current effector position.
  const Vector3 effector =
    m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex].m_endTM.translation();

  // Modify/filter target for self-avoidance, if required.
  // Either way we store the angular error for reference in feedback().
  data.effectorToTargetAngle = 0.0f;
  if (reachParameters.selfAvoidanceStrategy == ReachWorldParameters::automatic)
  {
    ikTgt = m_owner->avoidSpineUsingAngleCoefficient(
      ikTgt, m_owner->m_owner->data.spineLimbSharedStates[0].m_rootTM.translation(),
      reachParameters.selfAvoidanceSlackAngle,
      pDebugDrawInst, &data.effectorToTargetAngle);
  }
  else
  {
    const Vector3 reachOrg =
      m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex].m_rootTM.translation();
    const Vector3 reachUp =
      m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex].m_rootTM.translation()
      - m_owner->m_owner->data.spineLimbSharedStates[0].m_rootTM.translation(); // Up
    const Vector3 reachForward =
      m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex].m_reachLimit.getReachConeDir(); // Forward

    data.effectorToTargetAngle =
      calcReachAngleToTarget(ikTgt, effector, PI / 60.0f, reachOrg, reachUp, reachForward, 0, 0);
  }

  // Given effector, target and a maximum (effector) displacement returns a new target no more than
  // displacement away from the effector (velocity limiting).
  // (reference: MORPH-14211 notes this should be exposed as a user parameter; it is hardcoded there too)
  const float effectorSpeedLimit = SCALE_VEL(20.0f);
  const float maxDisplacement = calcMaxDisplacement(
    effectorSpeedLimit, limbControl.getDampingRatio(), limbControl.getStiffness());
  ikTgt = calcDisplacementLimitedTarget(ikTgt, effector, maxDisplacement);

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(ikTgt, SCALE_DIST(0.05f), Vector3(0.5f, 0.5f, 1.0f));
  }

  // Bake result into a control structure.
  LimbControl& control = out.control;
  control = limbControl;

  // Final clamp to enforce max reach property applied if the ikTarget is further than maxReach from the
  // shoulder.
  const Vector3 pivot = m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex].m_basePosition;
  Vector3 shoulderToTarget = ikTgt - pivot;
  const float shoulderToTargetDistance = shoulderToTarget.magnitude();
  if (shoulderToTargetDistance > data.maxReach)
  {
    shoulderToTarget *= (data.maxReach / shoulderToTargetDistance);
    ikTgt = pivot + shoulderToTarget;
  }

  control.setTargetPos(ikTgt, limbControl.getPositionWeight());

  // IK substep size for advanced IK
  EPH_ASSERT(valueInRange(reachParameters.ikSubstepSize, 0.01f, 1.0f));
  control.setTargetDeltaStep(reachParameters.ikSubstepSize);

  // Swivel amount
  float swivelAmount = 0.0f; // default to no swivel case
  switch (reachParameters.swivelMode)
  {
  case REACH_SWIVEL_SPECIFIED:
    swivelAmount = reachParameters.swivelAmount;
    break;
  case REACH_SWIVEL_AUTOMATIC:
    swivelAmount = swivelHeuristicUpdateAux(*this, ikTgt);
    break;
  case REACH_SWIVEL_NONE:
  default:
    swivelAmount = 0.0f;
    break;
  }
  control.setSwivelAmount(swivelAmount);

  // Target normal.
  const Vector3 normal = limbControl.getTargetNormal();
  float normalWeight = limbControl.getNormalWeight();

  const float endEffectorToTargetDistance = fastSqrt(
    (limbControl.getTargetPos()
     - m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex].m_endTM.translation())
    .magnitudeSquared());
  const float targetRadius = SCALE_DIST(0.2f);
  const float normalWeightMul = maximum(1.0f - (endEffectorToTargetDistance / targetRadius), 0.0f);
  normalWeight *= normalWeightMul;

  control.setTargetNormal(normal, normalWeight);

  // When actively reaching increase the skin width to avoid penetration when we're reaching towards
  // a physical object.
  control.setSkinWidthIncrease(SCALE_DIST(0.1f));

  out.controlImportance = in.limbControlImportance * data.reachImportance;
}

//----------------------------------------------------------------------------------------------------------------------
void ArmReachForWorld::feedback(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  // Importances are recomputed every frame.
  feedOut = FeedbackOutputs();

  // no action for targets of zero importance
  if (in.limbControlImportance == 0.0f || data.reachImportance == 0.0f)
  {
    return;
  }

  const MyNetworkData& networkData = m_owner->m_owner->data;
  const ArmAndLegLimbSharedState& limbState = networkData.armLimbSharedStates[m_owner->data.childIndex];

  // Retrieve the target position and apply the same projection onto reach space filter as used in update.
  Vector3 targetPos(in.limbControl.getTargetPos());
  calculatePointProjectedIntoReachSphere(*this, targetPos, pDebugDrawInst);

  // In feedback, we set the rotation requests and the look parameters.

  // Make available the current error (end effector to target offset distance) to the rest of the network.
  const Vector3 endEffectorPos(limbState.m_endTM.translation());
  const float endEffectorToTargetDistance = fastSqrt((targetPos - endEffectorPos).magnitudeSquared());
  feedOut.distanceToTarget = endEffectorToTargetDistance;
  feedOut.distanceToTargetImportance = 1.0f;

  // Set full body motion requests only if the body is "in support".
  if (in.supportAmount > 0.0f)
  {
    // Determine reach workspace (a sphere of radius "reach radius" hovering at pelvis height above the
    // support point).
    const Vector3 worldUp(networkData.up);
    const float legLength = networkData.defaultPoseLimbLengths[networkData.firstLegRigIndex];
    const float armLength = limbState.m_reachLimit.m_distance;
    const float spineLength = networkData.defaultPoseLimbLengths[networkData.firstSpineRigIndex];
    const float reachRadius = spineLength + armLength;
    const Vector3 supportPoint = in.supportTM.translation();
    const Vector3 reachSpherePos = supportPoint + worldUp * legLength;

    // Determine if the target is outside the reach sphere and if so project it onto the surface.
    const float targetDistanceFromReachCentre = fastSqrt((targetPos - reachSpherePos).magnitudeSquared());
    const bool outOfReach = reachRadius - targetDistanceFromReachCentre < 0.0f;
    if (outOfReach)
    {
      targetPos = reachSpherePos + (targetPos - reachSpherePos).getNormalised() * reachRadius;
    }

    // Retrieve or calculate character state info required for request calcs below.
    const Vector3 pelvisPos(networkData.spineLimbSharedStates[0].m_rootTM.translation());
    const Vector3 chestPos(limbState.m_rootTM.translation());
    const Vector3 spineUp(chestPos - pelvisPos);
    Vector3 chestToTargetDirection = targetPos - chestPos;
    const float chestToTargetDistance = chestToTargetDirection.magnitude();
    chestToTargetDirection /= chestToTargetDistance;
    const Vector3 armBaseToTarget = targetPos - limbState.m_basePosition;

    // Compute multipliers to reflect distribution of rotation between chest and pelvis as given by the
    // reach params.
    const float sum = in.reachParams.pelvisRotationScale + in.reachParams.chestRotationScale;
    const float factor = floatSelect(sum - 1.0f, 1.0f / sum, 1.0f);
    const float pelvisRotationScale = in.reachParams.pelvisRotationScale * factor;
    const float chestRotationScale = in.reachParams.chestRotationScale * factor;

    // Pre-calculate effector to target angle quat, if chest and/or pelvis direction request is required.
    Quat qEffToTarget;
    if (chestRotationScale + pelvisRotationScale > 0.0f)
    {
      qEffToTarget.fromAxisAngle(spineUp.getNormalised(), data.effectorToTargetAngle);
    }

    // Calculate required chest rotation and formulate a corresponding direction request.
    if (chestRotationScale > 0.0f)
    {
      // Request a chest rotation that brings the shoulder closer to the target position if this is necessary
      // to reach the target. Try to rotate the chest so that a triangle is formed by the line from the chest
      // to the target, the line from the shoulder to the target and the line from the chest to the shoulder.
      // Find cosine of angle at the chest position in the triangle using the cosine rule and the lengths of
      // the sides of the triangle. Use this to find the angle between the current chest to target direction
      // and the desired chest forward direction needed to form the triangle.
      //
      // note: -ve cosAngle indicates that a triangle cannot be formed because the target is out of reach
      //       (the sum of the arm length and the distance from chest to shoulder is less than the distance
      //       from chest to target).
      const float cosAngle = clampValue(
        (sqr(networkData.selfAvoidanceRadius) + sqr(chestToTargetDistance) - sqr(armLength)) /
        (2.0f * networkData.selfAvoidanceRadius * chestToTargetDistance), 0.0f, 1.0f);
      const float targetDirToChestDirAngle = PI_OVER_TWO - fastArccos(cosAngle);

      // Find axis about which chest should rotate. This will be parallel or anti-parallel with world up
      // direction.
      Vector3 chestRotationAxis =
        vCross(limbState.m_reachLimit.getReachConeDir(), limbState.m_rootTM.frontDirection());
      chestRotationAxis = networkData.up * vDot(chestRotationAxis, networkData.up);
      chestRotationAxis.fastNormalise();

      // Find current chest forward direction projected into ground plane.
      Vector3 desiredChestDirection = chestToTargetDirection.getComponentOrthogonalToDir(networkData.up);
      desiredChestDirection.fastNormalise();

      // Rotate current chest direction to find desired chest direction.
      const Quat targetDirToChestDir(chestRotationAxis, targetDirToChestDirAngle);
      desiredChestDirection = targetDirToChestDir.rotateVector(desiredChestDirection);

      // Generate chest rotation request.
      const Vector3 chestFwdLocal(1, 0, 0);
      DirectionRequest chestDirRequest(chestFwdLocal, desiredChestDirection, SCALING_SOURCE);

      chestDirRequest.imminence = minimum(in.reachParams.reachImminence, SCALE_IMMINENCE(2.0f));
      chestDirRequest.debugControlAmounts.setControlAmount(reachControl, 1.0f);

      feedOut.chestDirectionRequest = chestDirRequest;
      feedOut.chestDirectionRequestImportance = in.limbControlImportance * data.reachImportance;

      if (pDebugDrawInst)
      {
        const float lengthScale = SCALE_DIST(1.0f);
        pDebugDrawInst->drawVector(
          chestPos, limbState.m_rootTM.frontDirection(), Vector3(0.0f, 1.0f, 0.0f), lengthScale);
        pDebugDrawInst->drawVector(chestPos, desiredChestDirection, Vector3(1.0f, 0.5f, 0.0f), lengthScale);
      }
    }

    // Calculate required pelvis rotation and formulate a corresponding direction request.
    if (pelvisRotationScale > 0.0f)
    {
      Quat desiredOrientation = networkData.spineLimbSharedStates[0].m_rootTM.toQuat();
      Quat aligned;
      aligned.multiply(qEffToTarget, limbState.m_rootTM.toQuat());

      Quat desiredPelvisPitch;
      desiredPelvisPitch.forRotation(
        networkData.spineLimbSharedStates[0].m_rootTM.frontDirection(), targetPos - pelvisPos);
      aligned.multiply(desiredPelvisPitch);

      desiredOrientation.slerp(aligned, pelvisRotationScale);

      // Pelvis direction request : align pelvis front towards the target.
      const Vector3 pelvisFwdLocal(1, 0, 0);
      DirectionRequest pelvisDirRequest(pelvisFwdLocal, desiredOrientation.getXAxis(), SCALING_SOURCE);
      pelvisDirRequest.imminence = maximum(in.reachParams.reachImminence, SCALE_IMMINENCE(2.0f));
      pelvisDirRequest.debugControlAmounts.setControlAmount(reachControl, 1.0f);

      // (reference: this importance is not scaled by reachImportance, unlike the chest request above)
      feedOut.pelvisDirectionRequest = pelvisDirRequest;
      feedOut.pelvisDirectionRequestImportance = in.limbControlImportance;

      if (pDebugDrawInst)
      {
        pDebugDrawInst->drawVector(pelvisPos, desiredOrientation.getXAxis(), Vector3(1.0f, 0.0f, 0.0f));
      }
    }

    // Compute chest and pelvis translation requests.

    // Chest translation.
    if (in.reachParams.maxChestTranslation > 0.0f)
    {
      // Determine whether the chest must move to enable this arm to reach the target.
      const float armBaseToTargetDistance = fastSqrt(armBaseToTarget.magnitudeSquared());
      const float handToTargetDistance    = maximum(armBaseToTargetDistance - armLength, 0.0f);
      const float translationImportance   = clampValue(handToTargetDistance / SCALE_DIST(0.1f), 0.0f, 1.0f);

      if (translationImportance > 0.0f)
      {
        // Find vertical component of required chest translation.
        const Vector3 handToTarget = armBaseToTarget * (handToTargetDistance / armBaseToTargetDistance);
        const Vector3 handToTargetUpComponent =
          handToTarget - handToTarget.getComponentOrthogonalToDir(networkData.up);

        // Calculate horizontal component of chest translation such that the spine would not be compressed
        // if the translation occurred. This should cause the character to lean forward more to reach low
        // targets.
        Vector3 directionInGroundPlane =
          (targetPos - in.supportTM.translation()).getComponentOrthogonalToDir(networkData.up);
        directionInGroundPlane.fastNormalise();
        const Vector3 handToTargetHorizontalComponent = directionInGroundPlane *
          fastSqrt(maximum(sqr(spineLength) - handToTargetUpComponent.magnitudeSquared(), 0.0f));

        TranslationRequest chestTranslationRequest(Vector3(Vector3::InitZero), SCALING_SOURCE);
        chestTranslationRequest.translation =
          (handToTargetUpComponent + handToTargetHorizontalComponent) * data.reachImportance;
        chestTranslationRequest.imminence = in.reachParams.reachImminence;
        // Zero as this module is setting targets for other limbs by hand.
        chestTranslationRequest.passOnAmount = 0.0f;
        chestTranslationRequest.debugControlAmounts.setControlAmount(reachControl, 1.0f);

        feedOut.chestTranslationRequest = chestTranslationRequest;
        feedOut.chestTranslationRequestImportance = in.limbControlImportance * translationImportance;

        if (pDebugDrawInst)
        {
          pDebugDrawInst->drawPoint(
            limbState.m_rootTM.translation() + chestTranslationRequest.translation,
            SCALE_DIST(0.4f), Vector3(1.0f, 1.0f, 0.0f));
        }
      }
    }

    // Pelvis translation.
    if (in.reachParams.maxPelvisTranslation > 0.0f)
    {
      float targetHeight =
        maximum(vDot(targetPos - in.supportTM.translation(), networkData.up), 0.0f);
      targetHeight = legLength - ((legLength - targetHeight) * data.reachImportance);
      targetHeight = maximum(targetHeight, legLength * (1.0f - in.reachParams.maxPelvisTranslation));
      const float currentHeight =
        maximum(vDot(networkData.spineLimbSharedStates[0].m_rootTM.translation()
        - in.supportTM.translation(), networkData.up), 0.0f);
      const Vector3 translationRequired = networkData.down * (currentHeight - targetHeight);

      TranslationRequest pelvisTranslation(translationRequired, SCALING_SOURCE);
      pelvisTranslation.imminence = in.reachParams.reachImminence;
      pelvisTranslation.passOnAmount = 0.0f;
      pelvisTranslation.debugControlAmounts.setControlAmount(reachControl, 1.0f);

      feedOut.pelvisTranslationRequest = pelvisTranslation;
      feedOut.pelvisTranslationRequestImportance = in.limbControlImportance;

      if (pDebugDrawInst)
      {
        pDebugDrawInst->drawPoint(
          in.supportTM.translation() + (networkData.up * targetHeight),
          SCALE_DIST(0.4f), Vector3(0.0f, 0.5f, 0.0f));
      }
    }
  }
  else if (in.reachParams.pelvisRotationScale + in.reachParams.chestRotationScale > 0.0f)
  {
    // When character is not supported, we only send a root rotation request.
    // Root rotation request : align chest front in direction to the target.
    const Vector3 currentDir = limbState.m_rootTM.frontDirection();
    const Vector3 targetDir = targetPos - limbState.m_rootTM.translation();
    Quat toTarget;
    toTarget.forRotation(currentDir, targetDir);
    // To scale the rotation requests, we take the average of the rotationScales of the chest and the pelvis.
    // (reference: the missing parentheses around the sum are in the original)
    const float avg = in.reachParams.pelvisRotationScale + in.reachParams.chestRotationScale / 2.0f;
    RotationRequest rootRotRequest(toTarget.toRotationVector() * avg, SCALING_SOURCE);
    rootRotRequest.imminence = in.reachParams.reachImminence;
    rootRotRequest.passOnAmount = 1.0f;
    rootRotRequest.debugControlAmounts.setControlAmount(reachControl, 1.0f);

    feedOut.rootRotationRequest = rootRotRequest;
    feedOut.rootRotationRequestImportance = in.limbControlImportance;
  }
}

} // namespace eph
