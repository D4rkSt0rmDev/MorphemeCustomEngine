// PointIK.cpp
//
// Pointing IK solver (head look IK). Iterates a joint chain so that a direction fixed
// to the end effector passes through a target point, distributing motion along the
// chain according to per-joint weights, with optional 'keep upright' control.

#include "epinephrine/math/PointIK.h"

//----------------------------------------------------------------------------------------------------------------------
// Tuning parameters

// Tweak this to improve results with limits (at the cost of CPU performance)
#define MAX_ITERATIONS 1

//----------------------------------------------------------------------------------------------------------------------
// Macros

#define INWARD_LOOP true
#define OUTWARD_LOOP false

// Very approximate arccos function, for determining the amount of rotation the
// algorithm applies.
#define VERY_APPROX_ACOSF(x) fastSqrt(2.0f * eph::maximum((1.0f - (x)), 0.0f))

namespace eph
{
namespace PointIK
{

//----------------------------------------------------------------------------------------------------------------------
void solve(
  const Params* params,
  GeomUtils::PosQuat* joints,
  uint32_t* jointIndices,
  uint32_t numJoints,
  const GeomUtils::PosQuat& target,
  const GeomUtils::PosQuat* globalTransform /* = 0 */)
{
  EPH_ASSERT(params);
  EPH_ASSERT(joints);
  EPH_ASSERT(jointIndices);

  // We need to keep track of the end effector in the current joint frame at each stage.
  // We need to FK out to the end effector to find it.
  GeomUtils::PosQuat localEndEffector;
  GeomUtils::identityPosQuat(localEndEffector);
  // Start at 1 because the current joint is the root, so we don't include its transform.
  for (uint32_t j = 1; j < numJoints; ++j)
  {
    const uint32_t& ji = jointIndices[j];

    GeomUtils::premultiplyPosQuat(joints[ji], localEndEffector);
  }

  // Calculate our tilt reference vector in the frame of the end effector. This can then
  // adapt to the input animation.
  Quat worldEndEffectorQ = joints[jointIndices[0]].q * localEndEffector.q;
  if (globalTransform)
  {
    worldEndEffectorQ = globalTransform->q * worldEndEffectorQ;
  }
  Vector3 worldUpAtEndEffector = worldEndEffectorQ.inverseRotateVector(params->worldUpAxis);
  Vector3 tiltReferenceVector;
  tiltReferenceVector.cross(worldUpAtEndEffector, params->pointingVector);

  //----------------------------------------------------------------------------------------------------------------------
  // ITERATION LOOP
  // Inside this loop we go from root to end effector, and back down once.
  float weightRemaining = 1.0f;
  float additionalWeight = 0.0f;
  for (uint32_t i = 0; i < MAX_ITERATIONS; ++i)
  {
    // We need to keep track of the 'globalJointTM', the fixed frame at each joint
    // relative to the root.
    GeomUtils::PosQuat globalJointTM;
    if (globalTransform)
    {
      globalJointTM = *globalTransform;
      globalJointTM.t += globalJointTM.q.rotateVector(joints[jointIndices[0]].t);
    }
    else
    {
      globalJointTM.q.identity();
      globalJointTM.t = joints[jointIndices[0]].t;
    }

    //----------------------------------------------------------------------------------------------------------------------
    // Outward loop.  Traverse from root to end effector.
    bool solved = false;
    for (uint32_t j = 0; j < numJoints; ++j)
    {
      solved = solveJoint(
        params,
        joints,
        jointIndices,
        j,
        OUTWARD_LOOP,
        weightRemaining,
        additionalWeight,
        numJoints,
        localEndEffector,
        target,
        tiltReferenceVector,
        globalJointTM);

      // Normally the solve will complete after one traverse because the solve is
      // analytical, but joint limits can prevent that.
      if (solved)
      {
        return;
      }

    } // end of outward loop

    // The local end effector TM should now be the identity, so make sure of this.
    GeomUtils::identityPosQuat(localEndEffector);

    //----------------------------------------------------------------------------------------------------------------------
    // Inward loop.  Traverse from end effector to root.
    for (int32_t j = (int32_t)numJoints - 1; j >= 0; --j)
    {
      solved = solveJoint(
        params,
        joints,
        jointIndices,
        (uint32_t)j,
        INWARD_LOOP,
        weightRemaining,
        additionalWeight,
        numJoints,
        localEndEffector,
        target,
        tiltReferenceVector,
        globalJointTM);

      // Exit early on the return loop
      if (solved)
      {
        return;
      }

    } // end of inward loop

  } // end of iteration loop

} // end of PointIK::solve()

//----------------------------------------------------------------------------------------------------------------------
bool solveJoint(
  const Params* params,
  GeomUtils::PosQuat* joints,
  uint32_t* jointIndices,
  uint32_t jointPosition,
  bool isInwardLoop,
  float& weightRemaining,
  float& additionalWeight,
  uint32_t numJoints,
  GeomUtils::PosQuat& localEndEffector,
  const GeomUtils::PosQuat& target,
  const Vector3& tiltReferenceVector,
  GeomUtils::PosQuat& globalJointTM)
{
  // Some useful data
  uint32_t& j = jointPosition;
  const uint32_t& ji = jointIndices[j];
  GeomUtils::PosQuat& joint = joints[ji];
  const HybridIK::IKJointParams& jointParams = params->perJointParams[ji];

  // Determine the bias weight for this joint
  float jointWeight = jointParams.weight + additionalWeight;
  float jointBiasWeight = eph::minimum(jointWeight / weightRemaining, 1.0f);
  float weightUsed = 0.0f;

  //----------------------------------------------------------------------------------------------------------------------
  // MAIN SOLVE CLAUSE
  if (jointParams.enabled)
  {
    //----------------------------------------------------------------------------------------------------------------------
    // SOLVE

    // Obtain the target in the fixed frame
    GeomUtils::PosQuat targetFF = target;
    GeomUtils::multiplyInversePosQuat(targetFF, globalJointTM);

    // Package arguments into a more concise structure.
    IKSolverData solverData = {
      localEndEffector,
      targetFF,
      globalJointTM,
      joint.q,
      0, // No tertiary constraints
      jointPosition,
      jointIndices,
      numJoints
    };

    weightUsed = solveAimJoint(
      params,
      joints,
      solverData,
      jointBiasWeight,
      &tiltReferenceVector);
    weightUsed *= weightRemaining;
  }

  // Update the additional weight to be passed on to other joints, that has been lost to
  // joint limit clamping (or disabled joints).
  float moreAdditionalWeight = eph::clampValue(jointWeight - weightUsed, 0.0f, 1.0f);
  // Divide amongst the other joints (all joints minus this one, which is apparently stuck)
  moreAdditionalWeight = GeomUtils::safelyDivide(moreAdditionalWeight, (float)(numJoints - 1), 0.0f);
  // Add to the existing additional weight
  additionalWeight += moreAdditionalWeight;

  // Update the amount of overall weight left
  weightRemaining -= weightUsed;
  weightRemaining = eph::maximum(weightRemaining, 0.0f);

  // If we've used up all the weight, we can exit now
  if (weightRemaining < xAccuracy)
  {
    return true;
  }

  //----------------------------------------------------------------------------------------------------------------------
  // SHIFT

  // Shift frame up to parent joint or down to child joint, depending whether this is
  // inward or outward loop.
  if (isInwardLoop)
  {
    // Shift frame up to parent joint
    if (j > 0)
    {
      const uint32_t& jiNext = jointIndices[j - 1];
      GeomUtils::multiplyPosQuat(localEndEffector, joint);
      globalJointTM.t -= globalJointTM.q.rotateVector(joint.t);
      globalJointTM.q *= ~joints[jiNext].q;
    }
  }
  else
  {
    // Shift frame down to child joint
    if (j < numJoints - 1)
    {
      const uint32_t& jiNext = jointIndices[j + 1];
      GeomUtils::multiplyInversePosQuat(localEndEffector, joints[jiNext]);
      globalJointTM.q *= joint.q;
      globalJointTM.t += globalJointTM.q.rotateVector(joints[jiNext].t);
    }
  }

  return false;
}

//----------------------------------------------------------------------------------------------------------------------
float solveAimJoint(
  const Params* params,
  GeomUtils::PosQuat* joints,
  const IKSolverData& solverData,
  float biasWeight,
  const Vector3* tiltReferenceVector /* = 0 */)
{
  // Useful data
  uint32_t j = solverData.jointPosition;
  uint32_t ji = solverData.jointIndices[j];
  const HybridIK::IKJointParams& jointParams = params->perJointParams[ji];
  GeomUtils::PosQuat& joint = joints[ji];
  Quat oldQ = joint.q;
  const GeomUtils::PosQuat& localEndEffector = solverData.localEndEffector;
  const GeomUtils::PosQuat& localTarget = solverData.localTarget;

  // Exit if this joint has zero weight
  if (biasWeight == 0 || jointParams.weight == 0 || !jointParams.enabled)
  {
    return 0;
  }

  // Initialise the weight we ended up actually using after applying joint limits
  float effectiveWeight = biasWeight;

  // If the target and end effector are coincident, we cannot move any more joints
  // because there is no correct solution
  if ((joint.q.rotateVector(localEndEffector.t) - localTarget.t).magnitudeSquared() > GeomUtils::nTolSq)
  {
    // Distance and unit vector to target
    Vector3 tV = joint.q.inverseRotateVector(localTarget.t);
    float t2 = tV.magnitudeSquared();

    // Pointing vector in frame of current joint
    Vector3 pV;
    localEndEffector.q.rotateVector(params->pointingVector, pV);

    // The end effector vector
    const Vector3& eV = localEndEffector.t;
    float e2 = eV.magnitudeSquared();

    //-----------------------------------
    // SWING and TWIST

    // What is the minimum value of t that I can actually point to? It's when pV is
    // perpendicular to tV, unless the angle of eV to pV is acute, in which case it's e.
    float eVdotpV = eV.dot(pV);
    float subtractor = eph::floatSelect(eVdotpV, 0.0f, eVdotpV * eVdotpV);
    float minT2 = e2 - subtractor;
    float clampedT2 = eph::maximum(t2, minT2);

    // How far, lambda, do I need to move along pointing vector pV 'til I'm distance t
    // from the joint?
    float A = 1.0f;
    float B = 2.0f * eVdotpV;
    float C = e2 - clampedT2;
    float lambda1, lambda2;
    GeomUtils::solveQuadratic(A, B, C, lambda1, lambda2);

    // Reject a solution if lambda is negative, which is invalid (we must point towards
    // the target, not away from it)
    lambda1 = eph::floatSelect(lambda1, lambda1, lambda2);
    lambda2 = eph::floatSelect(lambda2, lambda2, lambda1);

    // Get two possible solutions for the swing reference tprimeV
    Vector3 tprimeV1 = eV + lambda1 * pV;
    Vector3 tprimeV2 = eV + lambda2 * pV;

    // Choose the swing reference closest to the current target direction
    float amountOfMotion1 = tV.dot(tprimeV1);
    float amountOfMotion2 = tV.dot(tprimeV2);
    float selector = amountOfMotion1 - amountOfMotion2;
    Vector3 tprimeV;
    tprimeV.x = eph::floatSelect(selector, tprimeV1.x, tprimeV2.x);
    tprimeV.y = eph::floatSelect(selector, tprimeV1.y, tprimeV2.y);
    tprimeV.z = eph::floatSelect(selector, tprimeV1.z, tprimeV2.z);

    // Get the swing-twist rotation. forRotation() correctly handles a zero-length
    // vector to target.
    Quat resultQ;
    resultQ.forRotation(tprimeV, tV);

    //----------------------------------------------------------------------------------------------------------------------
    // BIAS and WEIGHT
    float weightBackToZero = 1.0f - effectiveWeight;
    GeomUtils::shortestArcFastSlerp(resultQ, QuatIdentity(), weightBackToZero);

    //-----------------------------------
    // KEEP UPRIGHT and MINIMISE TRANSLATION

    // These special formulations require a non-zero vector to the target
    if (t2 > GeomUtils::nTolSq)
    {
      // Recalculate the joint rotation enforcing yaw and tilt in order to eliminate roll
      // around the aiming direction.
      if (params->keepUpright && tiltReferenceVector)
      {
        // Up axis reference in original joint frame
        Vector3 localWorldUp =
          (solverData.globalJointTM.q * oldQ).inverseRotateVector(params->worldUpAxis);

        // Tilt vector in frame of current joint
        Vector3 localTiltReference;
        localEndEffector.q.rotateVector(*tiltReferenceVector, localTiltReference);

        // Where do I want my tilt vector to point now? Perpendicular to the world up.
        // Get this by removing the component in the up direction.
        Vector3 newTiltReference = localTiltReference;
        newTiltReference -= localWorldUp * (newTiltReference.dot(localWorldUp));

        // Correct aberration from valid lean angle by rolling upright. This may be
        // caused by joint limits or other constraints. This correctly handles poor
        // conditioning in which the newTiltReference is of zero length.
        Quat rollQ;
        rollQ.forRotation(localTiltReference, newTiltReference);

        // Correct direction to target for roll
        tV = rollQ.inverseRotateVector(tV);

        // Yaw around up direction to obtain target
        float condition;
        //    Normalise the vectors otherwise the condition value is incorrect
        float t = fastSqrt(t2);
        tprimeV /= t;
        tV /= t;
        Quat yawQ = GeomUtils::forRotationAroundAxis(tprimeV, tV, localWorldUp, &condition);

        // Tilt onto target
        Quat tiltQ;
        tiltQ.forRotation(tprimeV, yawQ.inverseRotateVector(tV));

        // Conflate roll and yaw - they can be weighted together because roll should be
        // minimal
        Quat rollYawQ = rollQ * yawQ;

        // Apply the bias and weight, which must be done independently for the two
        // components to retain the keep upright constraint.
        GeomUtils::shortestArcFastSlerp(rollYawQ, QuatIdentity(), weightBackToZero);
        GeomUtils::shortestArcFastSlerp(tiltQ, QuatIdentity(), weightBackToZero);

        // Calculate a weight between the original solve and the keep upright solve which
        // will smoothly switch off the keep upright version near singularities (aiming
        // directly up or down).
        float rescaledCondition = (condition - xKeepUprightConditionRangeMin) *
          (1.0f / (xKeepUprightConditionRangeMax - xKeepUprightConditionRangeMin));
        float blendWeight = eph::clampValue(rescaledCondition, 0.0f, 1.0f);

        // Apply this weight
        GeomUtils::shortestArcFastSlerp(resultQ, rollYawQ * tiltQ, blendWeight);
      }

      // Use redundant motion around the target direction to minimise the overall
      // translation of the end effector.
      else if (!params->minimiseRotation)
      {
        Quat qSwivel = GeomUtils::forRotationAroundAxis(resultQ.rotateVector(eV), eV, tV);

        // Still have to weight the swivel component correctly.
        GeomUtils::shortestArcFastSlerp(resultQ, qSwivel * resultQ, effectiveWeight);
      }
    }

    // Copy back result
    joint.q = oldQ * resultQ;
    joint.q.fastNormalise();

    //----------------------------------------------------------------------------------------------------------------------
    // CLAMP
    Quat desiredQ = joint.q;

    // Clamp this motion to be around the hinge axis, if this is a hinge
    if (jointParams.isHinge)
    {
      Quat qOffset = ~oldQ * joint.q;  // Effective motion of moving frame
      Quat qRot = GeomUtils::closestRotationAroundAxisSoft(qOffset, jointParams.hingeAxis, xHingeSoftness);
      joint.q = oldQ * qRot;
    }

    if (isViolated(jointParams, joint.q))
    {
      JointLimits::Params tightenedLimits(jointParams.limits, xClampTighten);
      JointLimits::clampBetween(tightenedLimits, oldQ, joint.q, xLimitSmoothness);
    }

    // Get effective amount of rotation compared to desired, after clamping
    float remainingHalfAngle = VERY_APPROX_ACOSF(fabsf(desiredQ.dot(joint.q)));
    float desiredHalfAngle = VERY_APPROX_ACOSF(fabsf(oldQ.dot(desiredQ)));
    effectiveWeight *= eph::maximum((1.0f - GeomUtils::safelyDivide(remainingHalfAngle, desiredHalfAngle, 0.0f)), 0.0f);

  } // end of coincidence condition

  return effectiveWeight;

} // end of PointIK::solveAimJoint()

} // namespace PointIK
} // namespace eph
