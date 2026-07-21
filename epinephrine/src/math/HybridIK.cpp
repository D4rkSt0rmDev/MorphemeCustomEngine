// HybridIK.cpp
//
// Hybrid CCD/2-bone IK solver. Iterates a joint chain (expressed as PosQuat geometry)
// towards position, orientation and pole vector targets under weighted combinations of
// constraints, honouring joint limits and guide (bind) poses. Each joint can be solved
// with the plain CCD step or with a hybrid step that runs an analytical two-bone solve
// rooted at the joint, using each downstream hinge joint in turn as the middle joint.
//
// Configuration notes: tertiary (redundancy) constraints are not resolved by this
// solver, and the joint limit offset frames are assumed to be the identity (the child
// frame is the limited frame); both assumptions are checked with asserts.

#include "epinephrine/math/HybridIK.h"
#include "epinephrine/math/IKCommon.h"
#include "epinephrine/math/TwoBoneIK.h"

#define INWARD_LOOP true
#define OUTWARD_LOOP false

#define PRIMARY_SOLVE true
#define SECONDARY_SOLVE false

namespace eph
{
namespace HybridIK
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
  GeomUtils::PosQuat unused;
  solve(params, joints, jointIndices, numJoints, target, unused, globalTransform);
}

//----------------------------------------------------------------------------------------------------------------------
void solve(
  const Params* params,
  GeomUtils::PosQuat* joints,
  uint32_t* jointIndices,
  uint32_t numJoints,
  const GeomUtils::PosQuat& target,
  GeomUtils::PosQuat& solutionEE,
  const GeomUtils::PosQuat* globalTransform /* = 0 */)
{
  EPH_ASSERT(params);
  EPH_ASSERT(joints);
  EPH_ASSERT(jointIndices);

  // Tertiary constraints are not resolved by this solver
  EPH_ASSERT(!(params->constraints &
    (IKCONSTRAINT_TERTIARY_ORIENTATION | IKCONSTRAINT_TERTIARY_POLEVECTOR | IKCONSTRAINT_TERTIARY_BINDPOSE)));

  //----------------------------------------------------------------------------------------------------------------------
  // PRE-CLAMP
  // Joints that are violating hard limits from the outset can cause problems for IK, so
  // they can optionally be clamped onto the limit boundary first.
  preClampJoints(params->perJointParams, joints, numJoints);

  // We need to keep track of the end effector in the current joint frame at each stage.
  // We need to FK out to the end effector to find it.
  GeomUtils::PosQuat localEndEffector;
  GeomUtils::identityPosQuat(localEndEffector);
  // Start at 1 because the current joint is the root, so we don't include its transform
  for (uint32_t j = 1; j < numJoints; ++j)
  {
    const uint32_t& ji = jointIndices[j];

    GeomUtils::premultiplyPosQuat(joints[ji], localEndEffector);
  }

  //----------------------------------------------------------------------------------------------------------------------
  // Iteration loop.  Inside this loop we go from root to end effector, and back down
  // once. Recalculate the maximum number of iterations to adjust for non-reversed solve
  // direction. 'Reversed' is the direction from root to end effector first, because in
  // the standard CCD algorithm it is more normal to start at the end effector to give
  // the end joints more bias.
  uint32_t maxIters =
    params->maxIterations + (!params->reverseDirectionOfSolve && !params->traverseOneWayOnly ? 1 : 0);
  for (uint32_t i = 0; i < maxIters; ++i)
  {
    bool solveInwardLoop = !((params->reverseDirectionOfSolve && params->traverseOneWayOnly) ||
      (!params->reverseDirectionOfSolve && !params->traverseOneWayOnly && i == maxIters - 1));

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
    // Outward loop.  Traverse from root to end effector
    for (uint32_t j = 0; j < numJoints; ++j)
    {
      solveJoint(
        params,
        joints,
        jointIndices,
        j,
        i,
        OUTWARD_LOOP,
        numJoints,
        localEndEffector,
        target,
        globalJointTM);

    } // end of outward loop

    // If this is the last iteration and we're only doing the outward loop, skip the
    // inward loop
    if (i == maxIters - 1 && !solveInwardLoop)
    {
      // Return solution end effector TM
      solutionEE = globalJointTM;
      solutionEE.q *= joints[numJoints - 1].q;

      return;
    }

    // The local end effector TM should now be the identity, so make sure of this
    GeomUtils::identityPosQuat(localEndEffector);

    //----------------------------------------------------------------------------------------------------------------------
    // Inward loop.  Traverse from end effector to root
    for (int32_t j = (int32_t)numJoints - 1; j >= 0; --j)
    {
      solveJoint(
        params,
        joints,
        jointIndices,
        (uint32_t)j,
        i,
        INWARD_LOOP,
        numJoints,
        localEndEffector,
        target,
        globalJointTM);

    } // end of inward loop

    // Calculate and write end effector TM output on last iteration
    if (i == maxIters - 1)
    {
      solutionEE = localEndEffector;
      GeomUtils::multiplyPosQuat(solutionEE, joints[0]);
      if (globalTransform)
      {
        GeomUtils::multiplyPosQuat(solutionEE, *globalTransform);
      }
    }

  } // end of iteration loop

} // end of HybridIK::solve()

//----------------------------------------------------------------------------------------------------------------------
bool solveJoint(
  const Params* params,
  GeomUtils::PosQuat* joints,
  uint32_t* jointIndices,
  uint32_t jointPosition,
  uint32_t iteration,
  bool isInwardLoop,
  uint32_t numJoints,
  GeomUtils::PosQuat& localEndEffector,
  const GeomUtils::PosQuat& target,
  GeomUtils::PosQuat& globalJointTM)
{
  EPH_ASSERT(jointIndices);

  uint32_t& j = jointPosition;
  uint32_t& i = iteration;
  const uint32_t& ji = jointIndices[j];
  GeomUtils::PosQuat& joint = joints[ji];
  const PerJointParams& jointParams = params->perJointParams[ji];

  // Simplify whether or not we solve here. We skip inward loops or outward loops under
  // certain circumstances.
  bool doSolve =
    (isInwardLoop && !(params->reverseDirectionOfSolve && params->traverseOneWayOnly)) ||
    (!isInwardLoop && !(!params->reverseDirectionOfSolve && (i == 0 || params->traverseOneWayOnly)));

  // Other checks for doing a solve on this joint
  bool includeThisJoint =
    jointParams.weight != 0 &&
    jointParams.enabled;            // Joint is fixed

  //----------------------------------------------------------------------------------------------------------------------
  // MAIN SOLVE CLAUSE
  // Skip under certain conditions
  if (doSolve && includeThisJoint)
  {
    //----------------------------------------------------------------------------------------------------------------------
    // SOLVE

    // Obtain the target in the fixed frame
    GeomUtils::PosQuat targetFF = target;
    GeomUtils::multiplyInversePosQuat(targetFF, globalJointTM);

    // Package arguments for processing
    const IKSolverData solverData = {
      localEndEffector,
      targetFF,
      globalJointTM,
      joint.q, // solveStartQuat
      0, // No redundancy control
      j,
      jointIndices,
      numJoints
    };

    solveHybridJoint(joints, localEndEffector, solverData, params);

  } // end of solve clause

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

    // Sanity check
    EPH_ASSERT(localEndEffector.t.magnitudeSquared() * 0 == 0);
    EPH_ASSERT(localEndEffector.q.magnitudeSquared() * 0 == 0);
    EPH_ASSERT(fabsf(localEndEffector.q.magnitudeSquared() - 1.0f) < 0.1f);
  }

  return false;
}

//----------------------------------------------------------------------------------------------------------------------
void solveHybridJoint(
  GeomUtils::PosQuat* joints,
  GeomUtils::PosQuat& localEndEffector,
  const IKSolverData& solverData,
  const Params* params)
{
  const uint32_t& jointPosition = solverData.jointPosition;
  const uint32_t& ji = solverData.jointIndices[jointPosition];
  const PerJointParams& jointParams = params->perJointParams[ji];
  GeomUtils::PosQuat& joint = joints[ji];
  Quat oldQ = joint.q;

  //----------------------------------------------------------------------------------------------------------------------
  // SECONDARY CONSTRAINTS
  solveHybridJointPositionOrientation(SECONDARY_SOLVE, joints, localEndEffector, solverData, params);

  //----------------------------------------------------------------------------------------------------------------------
  // PRIMARY CONSTRAINTS
  if (!jointParams.secondaryOnly)
  {
    solveHybridJointPositionOrientation(PRIMARY_SOLVE, joints, localEndEffector, solverData, params);
  }

  //----------------------------------------------------------------------------------------------------------------------
  // WEIGHT and CLAMP
  // It is more accurate to clamp before the swivel component, otherwise swivel can
  // prevent the approach to the target. If we were doing two-bone solves, we were
  // weighting and clamping anyway.
  bool doTwoBoneSolve =
    jointParams.doTwoBoneSolve && (int32_t)jointPosition < ((int32_t)solverData.numJoints - 2);
  if (!doTwoBoneSolve)
  {
    weightAndClamp(jointParams, oldQ, joint.q, true);
  }

} // end of HybridIK::solveHybridJoint()

//----------------------------------------------------------------------------------------------------------------------
void solveHybridJointPositionOrientation(
  bool isPrimary,
  GeomUtils::PosQuat* joints,
  GeomUtils::PosQuat& localEndEffector,
  const IKSolverData& solverData,
  const Params* params)
{
  const uint32_t& ji = solverData.jointIndices[solverData.jointPosition];
  const PerJointParams& jointParams = params->perJointParams[ji];
  GeomUtils::PosQuat& joint = joints[ji];

  bool applyBindPose = (isPrimary && (params->constraints & IKCONSTRAINT_PRIMARY_BINDPOSE)) ||
    (!isPrimary && (params->constraints & IKCONSTRAINT_SECONDARY_BINDPOSE));
  bool solveForOrientation = (isPrimary && (params->constraints & IKCONSTRAINT_PRIMARY_GEN_ORIENT)) ||
    (!isPrimary && (params->constraints & IKCONSTRAINT_SECONDARY_GEN_ORIENT));
  bool solveForPosition = (isPrimary && (params->constraints & IKCONSTRAINT_PRIMARY_POSITION)) ||
    (!isPrimary && (params->constraints & IKCONSTRAINT_SECONDARY_POSITION));

  ////////////////
  // BIND POSE
  if (applyBindPose)
  {
    // NOTE If the bind pose violates the joint limit, then this can potentially cause
    // problems for a two-bone position solve, since that requires the joint to be
    // within the limits to start with. For performance reasons, it is up to the user to
    // control bind pose validity.
    jointApplyBindPose(isPrimary, joints, solverData, params);
  }

  // Quit early
  if (!solveForOrientation && !solveForPosition)
  {
    return;
  }

  Quat oldQ = joint.q;
  Quat resultQ(0, 0, 0, 0);

  bool doTwoBoneSolve =
    jointParams.doTwoBoneSolve && (int32_t)solverData.jointPosition < (int32_t)solverData.numJoints - 2;
  float orientationsWeight = 0;

  ///////////////////////////////
  // ORIENTATION AND POLE VECTOR
  if (solveForOrientation)
  {
    solveJointOrientations(isPrimary, orientationsWeight, joints, solverData, params);

    // Any motion should be weighted and clamped if we are doing a two-bone solve,
    // because that method requires weighting and clamping internally to the position
    // solve.
    if (doTwoBoneSolve)
    {
      weightAndClamp(jointParams, oldQ, joint.q, true);
    }

    // Need to use the correct weights
    resultQ += joint.q * orientationsWeight;
  }

  // Reset start orientation
  joint.q = oldQ;

  /////////////
  // POSITION
  float positionWeight = params->targetPositionWeight * jointParams.positionWeight;
  if (solveForPosition)
  {
    if (doTwoBoneSolve)
    {
      solveTwoBoneJoint(joints, localEndEffector, solverData, params);
    }
    else
    {
      solveCCDJoint(joints, solverData, params);
    }
  }
  else
  {
    positionWeight = eph::maximum(0.0f, 1.0f - orientationsWeight);
  }

  //////////
  // BLEND

  // Even if I'm not solving for position, I have to balance the orientation with
  // 'resistance' to moving at all - this gives the expected behaviour, i.e. that as you
  // reduce the orientation weights the IK chain will 'try less hard' to achieve the
  // orientation goals.
  resultQ += joint.q * eph::floatSelect(resultQ.dot(joint.q), positionWeight, -positionWeight);

  // Reset start orientation
  joint.q = oldQ;

  // Blend position and orientation results
  if (resultQ.magnitudeSquared() > 0)
  {
    resultQ.fastNormalise();
    joint.q = resultQ;
  }

} // end of HybridIK::solveHybridJointPositionOrientation()

//----------------------------------------------------------------------------------------------------------------------
void solveCCDJoint(
  GeomUtils::PosQuat* joints,
  const IKSolverData& solverData,
  const Params* params)
{
  const uint32_t& ji = solverData.jointIndices[solverData.jointPosition];
  const PerJointParams& jointParams = params->perJointParams[ji];
  GeomUtils::PosQuat& joint = joints[ji];

  // Exit if this joint has zero weight
  if (jointParams.weight == 0 || !jointParams.enabled)
  {
    return;
  }

  //----------------------------------------------------------------------------------------------------------------------
  // POSITION IK
  bool doPositionIK =
    solverData.jointPosition < solverData.numJoints - 1 &&
    solverData.localEndEffector.t.magnitudeSquared() > GeomUtils::gTolSq &&
    solverData.localTarget.t.magnitudeSquared() > GeomUtils::gTolSq;
  if (doPositionIK)
  {
    Quat newQ = joint.q;

    // INVERSE KINEMATICS ALGORITHM
    forRotationToTarget(jointParams, joint.q, newQ, params->directionHintsFactor, solverData);

    // Copy back result
    joint.q = newQ;

    // If we are balancing two-bone with CCD, then doing a two-bone solve must come
    // after, and in addition to the CCD solve
    if (jointParams.twoBoneRootJointIndex >= 0)
    {
      solveTwoBoneHinge(joints, solverData, params);
    }

  } // if (doPositionIK)

} // end of HybridIK::solveCCDJoint()

//----------------------------------------------------------------------------------------------------------------------
void solveTwoBoneJoint(
  GeomUtils::PosQuat* joints,
  GeomUtils::PosQuat& localEndEffector,
  const IKSolverData& solverData,
  const Params* params)
{
  const uint32_t& jointIndex = solverData.jointIndices[solverData.jointPosition];
  const PerJointParams& jointParams = params->perJointParams[jointIndex];
  GeomUtils::PosQuat& joint = joints[jointIndex];

  //----------------------------------------------------------------------------------------------------------------------
  // Set up 2-bone IK chain
  // Start with both the end effector (the second 'joint' in the 2-bone chain) and the
  // hinge joint (the middle joint) at the end effector, and then start each loop by
  // moving the hinge joint up to its parent.
  static GeomUtils::PosQuat twoBoneJoints[3]; // Static to avoid continual construction
  twoBoneJoints[0].q = joint.q;
  twoBoneJoints[0].t.setToZero();
  twoBoneJoints[1].q = solverData.localEndEffector.q;
  twoBoneJoints[1].t = solverData.localEndEffector.t;
  twoBoneJoints[2].q.identity();
  twoBoneJoints[2].t.setToZero();
  TwoBoneIK::Params twoBoneSolverParams;

  //----------------------------------------------------------------------------------------------------------------------
  // Treating the current joint as the root in each case, loop through from the
  // end-effector-but-one up towards this joint treating each joint in turn as the hinge
  // in a two-bone system
  for (int32_t hingePosition = (int32_t)solverData.numJoints - 2;
       hingePosition > (int32_t)solverData.jointPosition;
       --hingePosition)
  {
    const uint32_t& hingeJoint = solverData.jointIndices[hingePosition];
    const PerJointParams& hingeParams = params->perJointParams[hingeJoint];

    //----------------------------------------------------------------------------------------------------------------------
    // SHIFT
    // Shift to next joint up
    const uint32_t& hingeChild = solverData.jointIndices[hingePosition + 1];
    GeomUtils::premultiplyInversePosQuat(joints[hingeChild], twoBoneJoints[1]);
    GeomUtils::multiplyPosQuat(twoBoneJoints[2], joints[hingeChild]);

    Quat realHingeFixedFrameToVirtualHingeFixedFrame = twoBoneJoints[1].q * ~joints[hingeJoint].q;

    //----------------------------------------------------------------------------------------------------------------------
    // Conditions for doing a two-bone solve on this pair of joints
    // In the current version, we only pair up roots and genuine hinge joints.
    if (hingeParams.isHinge)
    {
      //----------------------------------------------------------------------------------------------------------------------
      // Choose a mid-joint hinge axis
      twoBoneSolverParams.preventBendingBackwards = false;
      twoBoneSolverParams.zeroHingeTanHalfAngle = 0;
      twoBoneSolverParams.correctHingeDrift = false;
      if (hingeParams.isHinge)
      {
        // Get the hinge axis in the correct space for our virtual two-bone system
        twoBoneSolverParams.hingeAxis =
          realHingeFixedFrameToVirtualHingeFixedFrame.rotateVector(hingeParams.hingeAxis);

        // Calculate backwards-bending params (the two-bone solver's hinge joint
        // 'limits') from the joint limits.
        //   Extra check for if any real or virtual bones are zero length, when this
        //   kind of limit is not meaningful
        if (hingeParams.isLimited && hingeParams.applyHardLimits &&
            twoBoneJoints[1].t.magnitudeSquared() > GeomUtils::gTolSq &&
            twoBoneJoints[2].t.magnitudeSquared() > GeomUtils::gTolSq &&
            joints[hingeJoint].t.magnitudeSquared() > GeomUtils::gTolSq &&
            joints[hingeChild].t.magnitudeSquared() > GeomUtils::gTolSq)
        {
          twoBoneSolverParams.preventBendingBackwards = true;

          ////////////////////////////////////////////////////////////////////////////////////////////////////
          // What this is doing is calculating the rotation from the current orientation
          // to where the bones of the virtual limb are straight, called qs. Then we
          // calculate the rotation from current to where the hinge joint is rotated at
          // its furthest backwards limit, which is calculated by making use of knowledge
          // of when the real bones either side of that joint are parallel (that joint is
          // 'straight'). The angle between these two gives us the 'zero hinge angle', an
          // offset from 'straight' for the two-bone IK to work out which direction of
          // hinge rotation to favour in its solution.
          ////////////////////////////////////////////////////////////////////////////////////////////////////

          const Vector3& axis = twoBoneSolverParams.hingeAxis;
          //   When the bones of this virtual two-bone system are 'straight', what is the
          //   hinge rotation?
          Vector3 v1 = vNormalise(twoBoneJoints[1].t);
          Vector3 v2 = vNormalise(twoBoneJoints[1].q.rotateVector(twoBoneJoints[2].t));
          Quat qs = GeomUtils::forRotationAroundAxis(v2, v1, axis);

          // If the hinge axis and the joint limits are compatible, the hinge axis
          // should be parallel to the x-axis in the limit frame. If it is, calculate the
          // zero hinge angle from the straight-limb twist limit combined with the
          // 'straightAngle' rotation calculated above. If it isn't, the zero angle is
          // taken to be when the two real bones are parallel. In other words, the zero
          // hinge angle will just be zero, but transferred onto the virtual limb. We
          // have to do this because if the hinge axis isn't lined up with the joint
          // limits then it's hard to use the joint limits to determine the allowed
          // extent of joint rotation.
          Vector3 hingeAxisInLimitFrame = hingeParams.limits.frame.inverseRotateVector(hingeParams.hingeAxis);
          if (fabsf(fabsf(hingeAxisInLimitFrame.x) - 1.0f) < GeomUtils::gTol)
          {
            // This is calculating the relevant quaternion representing the orientation
            // of this joint when it is on its furthest backwards-bent limit. As long as
            // I've calculated my hinge axis correctly, then this is defined by whichever
            // limit is closest to a straight limb.
            Quat lowerTwistLimitQ;
            Quat upperTwistLimitQ;
            // It is probably okay to use twistSwingToQuat(), it is pretty fast (no trig
            // or sqrts)
            GeomUtils::twistSwingToQuat(Vector3(hingeParams.limits.lower.x, 0, 0), lowerTwistLimitQ);
            GeomUtils::twistSwingToQuat(Vector3(hingeParams.limits.upper.x, 0, 0), upperTwistLimitQ);
            Quat preMultiply = realHingeFixedFrameToVirtualHingeFixedFrame * hingeParams.limits.frame;
            Quat postMultiply = ~hingeParams.limits.offset * ~twoBoneJoints[1].q;
            Quat qhLower = preMultiply * lowerTwistLimitQ * postMultiply;
            Quat qhUpper = preMultiply * upperTwistLimitQ * postMultiply;
            float dotQLower = fabsf(qhLower.dot(qs));
            float dotQUpper = fabsf(qhUpper.dot(qs));
            // Clamping to -0.9999f avoids a divide-by-zero, and only prevents silly
            // values of zero hinge angle.
            float cosHalfAngle = eph::clampValue(eph::maximum(dotQLower, dotQUpper), -0.9999f, 1.0f);
            twoBoneSolverParams.zeroHingeTanHalfAngle = fastSqrt((1.0f - cosHalfAngle) / (1.0f + cosHalfAngle));
          }
          else
          {
            //  What is the hinge rotation when the neighbouring /true/ bones are
            //  straight?
            v1 = vNormalise(
              twoBoneJoints[1].q.rotateVector(joints[hingeJoint].q.inverseRotateVector(joints[hingeJoint].t)));
            v2 = vNormalise(twoBoneJoints[1].q.rotateVector(joints[hingeChild].t));
            Quat qh = GeomUtils::forRotationAroundAxis(v2, v1, axis);

            // Rotation between the orientation where the virtual bones are parallel,
            // and the reference orientation as calculated above. Calculate this via the
            // dot-product.
            float dotQ = fabsf(qh.dot(qs));
            // Clamping to -0.9999f avoids a divide-by-zero, and only prevents silly
            // values of zero hinge angle.
            float cosHalfAngle = eph::clampValue(dotQ, -0.9999f, 1.0f);
            twoBoneSolverParams.zeroHingeTanHalfAngle = fastSqrt((1.0f - cosHalfAngle) / (1.0f + cosHalfAngle));
          }
        }

      } // end of if (hingeParams.isHinge)

      // If the hinge axis is not provided, use one perpendicular to the bones of our
      // virtual system. We do this because the primary purpose of the hinge action is
      // to set the distance between root and end effector, and this choice of hinge
      // axis does this most effectively
      else
      {
        static const float xUnstableHingeAxisTolerance = 1e-4f;
        twoBoneSolverParams.hingeAxis.cross(
          twoBoneJoints[1].q.rotateVector(twoBoneJoints[2].t), twoBoneJoints[1].t);
        // Test for unstable hinge axis and correct
        if (twoBoneSolverParams.hingeAxis.magnitudeSquared() <= xUnstableHingeAxisTolerance)
        {
          // Try getting the axis defined by the bones when they are in their zero position
          twoBoneSolverParams.hingeAxis.cross(twoBoneJoints[2].t, twoBoneJoints[1].t);
          if (twoBoneSolverParams.hingeAxis.magnitudeSquared() <= xUnstableHingeAxisTolerance)
          {
            // Give up and get any axis - we'll end up here if the end effector is
            // coincident with the hinge joint, or with the root joint (say the IK chain
            // is curled up) - that's okay, the 2-bone solver should handle it adequately
            twoBoneSolverParams.hingeAxis.makeOrthogonal(twoBoneJoints[1].t);
          }
        }
        twoBoneSolverParams.hingeAxis.normalise();
      } // end of setting of hinge axis

      //----------------------------------------------------------------------------------------------------------------------
      // Set other parameters
      // Turn off orientation, pole vectors and swivel since secondary constraints are
      // done externally
      twoBoneSolverParams.endJointOrientationWeight = 0;
      twoBoneSolverParams.midJointRedundancyParams.active = false;
      twoBoneSolverParams.endEffectorPoleVectorParams.active = false;
      twoBoneSolverParams.swivelOrientationWeight = 0;
      twoBoneSolverParams.hingeConditionLowerBound = 0.0f; // Never scale down hinge rotation

      //----------------------------------------------------------------------------------------------------------------------
      // SOLVE
      Quat oldVirtualRootQuat = twoBoneJoints[0].q;
      Quat oldVirtualHingeQuat = twoBoneJoints[1].q;
      TwoBoneIK::solve(&twoBoneSolverParams, twoBoneJoints, solverData.localTarget);

      // The two-bone system assumes that the root joint can move freely. However, if we
      // have specified this joint as a hinge, this is not true; so even without joint
      // limits we must restrict the root motion to the closest position to the
      // calculated motion that is possible around the correct axis
      if (jointParams.isHinge)
      {
        Quat rootRotation = twoBoneJoints[0].q * ~oldVirtualRootQuat;
        float condition;
        twoBoneJoints[0].q =
          GeomUtils::closestRotationAroundAxis(rootRotation, jointParams.hingeAxis, &condition) * oldVirtualRootQuat;
        // Weight result by conditioning, to avoid instabilities
        GeomUtils::shortestArcFastSlerp(twoBoneJoints[0].q, oldVirtualRootQuat, 1.0f - condition);
      }

      //----------------------------------------------------------------------------------------------------------------------
      // WEIGHT
      // Weight is combined from the two joints involved, plus the position weight
      float weight = jointParams.weight * hingeParams.weight * params->targetPositionWeight;
      float invWeight = 1.0f - weight;
      GeomUtils::shortestArcFastSlerp(twoBoneJoints[0].q, oldVirtualRootQuat, invWeight);
      GeomUtils::shortestArcFastSlerp(twoBoneJoints[1].q, oldVirtualHingeQuat, invWeight);

      //----------------------------------------------------------------------------------------------------------------------
      // Get result
      Quat oldRootQuat = joint.q;
      Quat oldHingeQuat = joints[hingeJoint].q;
      joint.q = twoBoneJoints[0].q;
      joints[hingeJoint].q = oldHingeQuat * ~oldVirtualHingeQuat * twoBoneJoints[1].q;
      joint.q.fastNormalise();
      joints[hingeJoint].q.fastNormalise();

      //----------------------------------------------------------------------------------------------------------------------
      // CLAMP
      bool jointIsLimited = jointParams.isLimited && jointParams.applyHardLimits;
      bool hingeIsLimited = hingeParams.isLimited && hingeParams.applyHardLimits;
      if (jointIsLimited || hingeIsLimited)
      {
        char clampValRoot = jointParams.applyHardLimits ? eph::isViolated(jointParams, joint.q) : (char)0;
        char clampValHinge = hingeParams.applyHardLimits ? eph::isViolated(hingeParams, joints[hingeJoint].q) : (char)0;
        if (clampValRoot || clampValHinge)
        {
          Quat unclampedHingeQuat = joints[hingeJoint].q;

          // Bisection search for intermediate pose on limit boundary, employing smooth
          // motion of both joints towards their desired orientation: if hinge joint hits
          // a limit, root joint is also prevented from moving further, and vice versa.
          // This is important to preserve convergence guarantee.
          float a = 0;
          float b = 1.0f;
          float fromDotToRoot = oldRootQuat.dot(joint.q);
          float fromDotToHinge = oldHingeQuat.dot(joints[hingeJoint].q);
          // fastSlerp can't handle reversed quats so we have to check for this
          // explicitly
          if (fromDotToRoot < 0)
          {
            fromDotToRoot = -fromDotToRoot;
            joint.q = -joint.q;
          }
          if (fromDotToHinge < 0)
          {
            fromDotToHinge = -fromDotToHinge;
            joints[hingeJoint].q = -joints[hingeJoint].q;
          }

          // Destination quats
          Quat targetRootQ = joint.q;
          Quat targetHingeQ = joints[hingeJoint].q;

          // Bisection search loop
          static const uint32_t xMaxTwoBoneBinarySearchIters = 10;
          bool currentlyViolatingLimit = true;
          for (uint32_t iter = 0; iter < xMaxTwoBoneBinarySearchIters; ++iter)
          {
            float t = 0.5f * (a + b);
            joint.q.fastSlerp(oldRootQuat, targetRootQ, t, fromDotToRoot);
            joints[hingeJoint].q.fastSlerp(oldHingeQuat, targetHingeQ, t, fromDotToHinge);
            currentlyViolatingLimit =
              (jointIsLimited && eph::isViolated(jointParams, joint.q)) ||
              (hingeIsLimited && eph::isViolated(hingeParams, joints[hingeJoint].q));
            if (currentlyViolatingLimit)
            {
              b = t;
            }
            else
            {
              a = t;
            }
          }
          // If we end over the limit, make sure our output is inside the limit
          if (currentlyViolatingLimit)
          {
            joint.q.fastSlerp(oldRootQuat, targetRootQ, a, fromDotToRoot);
            joints[hingeJoint].q.fastSlerp(oldHingeQuat, targetHingeQ, a, fromDotToHinge);
          }

          // Copy back clamped result
          twoBoneJoints[0].q = joint.q;
          twoBoneJoints[1].q = twoBoneJoints[1].q * ~unclampedHingeQuat * joints[hingeJoint].q;

          // If we have clamped, we need to make a second motion of the root from here
          // towards the target
          Quat newQ;
          forRotationToTarget(jointParams, joint.q, newQ, solverData);
          // Apply weight
          GeomUtils::shortestArcFastSlerp(newQ, joint.q, 1.0f - jointParams.weight);
          // And clamp again
          if (jointIsLimited)
          {
            JointLimits::Params tightenedLimits(jointParams.limits, xClampTighten);
            JointLimits::clamp(tightenedLimits, newQ);
          }
          // Copy back result to our virtual and real joint chains
          twoBoneJoints[0].q = newQ;
          joint.q = newQ;
        }
      } // end of clamping clause

    } // end of conditions for doing a two-bone solve on this pair of joints

    //----------------------------------------------------------------------------------------------------------------------
    // Adjust local end effector (moving frame)
    GeomUtils::multiplyPosQuat(localEndEffector, twoBoneJoints[2], twoBoneJoints[1]);

    // Sanity check
    EPH_ASSERT(localEndEffector.t.magnitudeSquared() * 0 == 0);
    EPH_ASSERT(localEndEffector.q.magnitudeSquared() * 0 == 0);
    EPH_ASSERT(fabsf(localEndEffector.q.magnitudeSquared() - 1.0f) < 0.1f);

  } // end of loop through different hinge joints

} // end of function HybridIK::solveTwoBoneJoint()

//----------------------------------------------------------------------------------------------------------------------
void solveTwoBoneHinge(
  GeomUtils::PosQuat* joints,
  const IKSolverData& solverData,
  const Params* params)
{
  const uint32_t& jointIndex = solverData.jointIndices[solverData.jointPosition];
  const PerJointParams& jointParams = params->perJointParams[jointIndex];
  GeomUtils::PosQuat& joint = joints[jointIndex];
  Quat newQ = joint.q;

  // Generate a virtual two-bone system
  GeomUtils::PosQuat twoBoneJoints[3];
  // FK to the root
  GeomUtils::identityPosQuat(twoBoneJoints[1]);
  int32_t jr = (int32_t)solverData.jointPosition;
  uint32_t jir = jointIndex;
  do
  {
    GeomUtils::multiplyPosQuat(twoBoneJoints[1], joints[jir]);
    // Go to next joint up
    --jr;
    jir = solverData.jointIndices[jr];
  }
  while (jr >= 0 && (int32_t)jir != jointParams.twoBoneRootJointIndex);
  // The root joint's transform just takes us back into the mid joint frame, so that our
  // target is in the right space.
  GeomUtils::invertPosQuat(twoBoneJoints[0], twoBoneJoints[1]);
  // And the end joint is just the end effector transform
  twoBoneJoints[2] = solverData.localEndEffector;
  // Generate a target in the moving frame
  GeomUtils::PosQuat targetMovingFrame;
  targetMovingFrame.q = ~joint.q * solverData.localTarget.q;
  targetMovingFrame.t = joint.q.inverseRotateVector(solverData.localTarget.t);

  // Get the hinge axis in the joint moving frame
  Vector3 hingeAxis = joint.q.inverseRotateVector(jointParams.hingeAxis);
  if (!jointParams.isHinge)
  {
    // Find a good rotation axis
    static const float xUnstableHingeAxisTolerance = 1e-4f;
    float quality = 0;

    // Get the axis that folds the limb and choose a direction based on the direction
    // hint orientation
    if (quality < xUnstableHingeAxisTolerance)
    {
      hingeAxis.cross(solverData.localEndEffector.t, twoBoneJoints[0].t);
      quality = hingeAxis.magnitudeSquared();
      Vector3 desiredDirection = jointParams.directionHintQuat.rotateVector(solverData.localEndEffector.t);
      Vector3 hingeAxisFromDesiredDirection;
      hingeAxisFromDesiredDirection.cross(joint.q.inverseRotateVector(desiredDirection), twoBoneJoints[0].t);
      if (hingeAxisFromDesiredDirection.dot(hingeAxis) < 0)
      {
        hingeAxis = -hingeAxis;
      }
    }

    // Get the axis that rotates us to our direction hint orientation
    if (quality < xUnstableHingeAxisTolerance && jointParams.directionHintQuat.w <= 1.0f)
    {
      // Get the direction of the end effector when the joint is in the direction hint
      // orientation
      Vector3 desiredDirection = jointParams.directionHintQuat.rotateVector(solverData.localEndEffector.t);
      hingeAxis.cross(solverData.localEndEffector.t, joint.q.inverseRotateVector(desiredDirection));
      quality = hingeAxis.magnitudeSquared();
    }

    // Get the axis that most effectively varies the distance to the root
    if (quality < xUnstableHingeAxisTolerance)
    {
      hingeAxis.cross(solverData.localEndEffector.t, twoBoneJoints[0].t);
      quality = hingeAxis.magnitudeSquared();
    }

    // Get the axis that rotates the end effector towards the target
    if (quality < xUnstableHingeAxisTolerance)
    {
      hingeAxis.cross(solverData.localEndEffector.t, targetMovingFrame.t);
      quality = hingeAxis.magnitudeSquared();
    }

    // Get any perpendicular hinge axis
    if (quality < xUnstableHingeAxisTolerance)
    {
      hingeAxis.makeOrthogonal(solverData.localEndEffector.t);
    }

    hingeAxis.normalise();
  }

  // Solve for the possible angles of rotation
  float angle1, angle2;
  TwoBoneIK::solveHinge(hingeAxis, twoBoneJoints, targetMovingFrame, angle1, angle2);

  // Reduce the amount of rotation depending on how close the root joint is to its limits
  float twoBoneWeight = 1.0f;
  if (params->perJointParams[jir].isLimited)
  {
    twoBoneWeight =
      JointLimits::degreeOfViolation(params->perJointParams[jir].limits, joints[jir].q, 1.0f);
    // Take the weight to a high power, which will keep it close to 1 except as we
    // approach the limit.
    twoBoneWeight *= twoBoneWeight;
    twoBoneWeight *= twoBoneWeight;
    twoBoneWeight *= twoBoneWeight;
    twoBoneWeight = eph::clampValue((1.0f - twoBoneWeight), 0.0f, 1.0f);
  }

  // Find the quaternion that represents this rotation
  Quat jointRotation(hingeAxis, angle1 * twoBoneWeight);
  // Update joint orientation
  newQ *= jointRotation;

  // We need to choose between the two solutions, by finding the semicircle in the plane
  // perpendicular to the hinge axis we want this joint to operate in. That semicircle is
  // defined as whichever it would be in were the joint at its 'direction hint'
  // orientation - so this can still cause flipping if the direction hint direction is
  // close to parallel to the direction to the root joint. In other words, you should
  // select direction hint orientations which tend to put the 2-bone system at
  // right-angles. Otherwise you're not really saying much about which way you want the
  // joint to bend, are you?
  if (jointParams.directionHintQuat.w <= 1.0f)
  {
    Vector3 newEndEffectorVector = jointRotation.rotateVector(twoBoneJoints[2].t);
    Vector3 testDirection;
    testDirection.cross(hingeAxis, twoBoneJoints[0].t);
    Vector3 desiredDirection = (~joint.q * jointParams.directionHintQuat).rotateVector(twoBoneJoints[2].t);
    // Comparing dot products tells us whether to switch to the other solution
    if (testDirection.dot(desiredDirection) * testDirection.dot(newEndEffectorVector) < 0)
    {
      jointRotation.fromAxisAngle(hingeAxis, angle2 * twoBoneWeight);
      newQ = joint.q * jointRotation;
    }
  }

  joint.q = newQ;
  joint.q.fastNormalise();

} // end of function HybridIK::solveTwoBoneHinge()

//----------------------------------------------------------------------------------------------------------------------
void jointApplyBindPose(
  bool isPrimary,
  GeomUtils::PosQuat* joints,
  const IKSolverData& solverData,
  const Params* params)
{
  const uint32_t& ji = solverData.jointIndices[solverData.jointPosition];

  const PerJointParams& jointParams = params->perJointParams[ji];
  GeomUtils::PosQuat& joint = joints[ji];

  // BIND POSE CONSTRAINT
  // Applied as a partial rotation
  float bindPoseWeight = jointParams.bindPoseWeight * params->jointBindPoseWeight;
  bool applyBindPose =
    ((isPrimary && (params->constraints & IKCONSTRAINT_PRIMARY_BINDPOSE)) ||
     (!isPrimary && (params->constraints & IKCONSTRAINT_SECONDARY_BINDPOSE)));
  if (applyBindPose)
  {
    Quat q;
    if (jointParams.isHinge)
    {
      q = GeomUtils::closestRotationAroundAxis(jointParams.bindPose * ~joint.q, jointParams.hingeAxis) * joint.q;
    }
    else
    {
      q = jointParams.bindPose;
    }

    // Do the partial rotation via slerp
    GeomUtils::shortestArcFastSlerp(joint.q, q, eph::clampValue(bindPoseWeight, 0.0f, 1.0f));
  }

} // end of HybridIK::jointApplyBindPose()

//----------------------------------------------------------------------------------------------------------------------
void solveJointOrientations(
  bool isPrimary,
  float& weightOut,
  GeomUtils::PosQuat* joints,
  const IKSolverData& solverData,
  const Params* params)
{
  const uint32_t& ji = solverData.jointIndices[solverData.jointPosition];

  const PerJointParams& jointParams = params->perJointParams[ji];
  GeomUtils::PosQuat& joint = joints[ji];
  Quat newQ = joint.q;
  Quat startQ = joint.q;
  Quat resultQ(0, 0, 0, 0);

  // Initialise output weight
  weightOut = 0;

  // POLE VECTOR CONTROL
  bool solvePoleVectors =
    params->endEffectorPoleVectorParams.active &&
    ((isPrimary && (params->constraints & IKCONSTRAINT_PRIMARY_POLEVECTOR)) ||
     (!isPrimary && (params->constraints & IKCONSTRAINT_SECONDARY_POLEVECTOR)));
  if (solvePoleVectors)
  {
    Quat eeFFQ = newQ * solverData.localEndEffector.q;
    Vector3 controlVector = eeFFQ.rotateVector(params->endEffectorPoleVectorParams.controlPoleVector);
    Vector3 referenceVector =
      solverData.localTarget.q.rotateVector(params->endEffectorPoleVectorParams.referencePoleVector);
    Quat endOrientate(Quat::kIdentity);
    if (jointParams.isHinge)
    {
      endOrientate = GeomUtils::forRotationAroundAxisSoft(
        controlVector, referenceVector, jointParams.hingeAxis, xHingeSoftness, xFlipSoftness);
    }
    else
    {
      endOrientate = GeomUtils::forRotationSoft(controlVector, referenceVector, xFlipSoftness);
    }

    endOrientate.multiply(newQ);

    // Apply weight
    endOrientate *= params->endEffectorPoleVectorParams.weight * jointParams.endEffectorPoleVectorWeight;
    GeomUtils::quatSelect(endOrientate, resultQ.dot(endOrientate));
    resultQ += endOrientate;

    // Set weight result
    weightOut += params->endEffectorPoleVectorParams.weight * jointParams.endEffectorPoleVectorWeight;
  }

  // ORIENTATION
  newQ = startQ;
  bool solveOrientation =
    (isPrimary && (params->constraints & IKCONSTRAINT_PRIMARY_ORIENTATION)) ||
    (!isPrimary && (params->constraints & IKCONSTRAINT_SECONDARY_ORIENTATION));
  if (solveOrientation)
  {
    Quat eeFFQ = newQ * solverData.localEndEffector.q;
    Quat endOrientate = newQ;
    if (jointParams.isHinge)
    {
      endOrientate =
        GeomUtils::closestRotationAroundAxis(solverData.localTarget.q * ~eeFFQ, jointParams.hingeAxis) * newQ;
    }
    else
    {
      endOrientate = solverData.localTarget.q * ~solverData.localEndEffector.q;
    }

    // Apply weight and add to this joint's rotation
    endOrientate *= params->targetOrientationWeight * jointParams.orientationWeight;
    GeomUtils::quatSelect(endOrientate, resultQ.dot(endOrientate));
    resultQ += endOrientate;

    // Set weight result
    weightOut += params->targetOrientationWeight * jointParams.orientationWeight;
  }

  // Blend pole vector and orientation results
  newQ = startQ;
  if (resultQ.magnitudeSquared() > 0)
  {
    resultQ.fastNormalise();
    newQ = resultQ;
  }

  // Copy back result
  joint.q = newQ;

} // end of HybridIK::solveJointOrientations()

//----------------------------------------------------------------------------------------------------------------------
void preClampJoints(
  const PerJointParams* EPH_UNUSED(jointParams),
  GeomUtils::PosQuat* EPH_UNUSED(joints),
  uint32_t EPH_UNUSED(numJoints))
{
  // Disabled: the solvers clamp joints onto the limit boundaries as they go.
}

//----------------------------------------------------------------------------------------------------------------------
void weightAndClamp(
  const PerJointParams& jointParams,
  const Quat& qPrev,
  Quat& qNext,
  bool EPH_UNUSED(overrideClampBetween))
{
  // WEIGHT
  GeomUtils::shortestArcFastSlerp(qNext, qPrev, 1.0f - jointParams.weight);

  // Contract limits as desired
  JointLimits::Params tightenedLimits;
  const JointLimits::Params* limits = &jointParams.limits;
  if (xClampTighten != 1.0f) // Optimised away
  {
    tightenedLimits = JointLimits::Params(jointParams.limits, xClampTighten);
    limits = &tightenedLimits;
  }

  // Convert to limit frame - the limit offset frame is assumed to be the identity (the
  // child frame is the limited frame)
  EPH_ASSERT(jointParams.limits.offset == Quat(Quat::kIdentity));
  Quat qPrevLimitFrame = ~limits->frame * qPrev;
  Quat qNextLimitFrame = ~limits->frame * qNext;

  bool needToConvertBack = false;

  // SOFT LIMIT INFLUENCE
  if (jointParams.applySoftLimits)
  {
    JointLimits::weightBetweenSimple(
      jointParams.limits, qPrevLimitFrame, qNextLimitFrame, jointParams.softLimitSoftness, xLimitSmoothness);
    needToConvertBack = true;
  }

  // HARD LIMIT CLAMP
  if (jointParams.applyHardLimits && jointParams.isLimited)
  {
    char clampedByWhichLimits = 0;

    // Eliminate flip between limit bounds as desired rotation crosses 180 degrees from
    // the centre of the limit frame.
    if (xFlipSoftness > GeomUtils::nTol)
    {
      needToConvertBack = needToConvertBack ||
        JointLimits::softenNearFlippingPointSimple(qPrevLimitFrame, qNextLimitFrame, xFlipSoftness);
    }
    clampedByWhichLimits = JointLimits::clampSimple(*limits, qNextLimitFrame);
    if (clampedByWhichLimits != 0)
    {
      needToConvertBack = true;
    }
  }

  if (needToConvertBack)
  {
    qNext = limits->frame * qNextLimitFrame;
  }
}

//----------------------------------------------------------------------------------------------------------------------
void errorTransform(
  const GeomUtils::PosQuat& joint,
  const GeomUtils::PosQuat& localEndEffector,
  const GeomUtils::PosQuat& localTargetFF,
  const GeomUtils::PosQuat& globalJointTM,
  GeomUtils::PosQuat* errorT)
{
  GeomUtils::PosQuat eeFFW = localEndEffector;
  GeomUtils::rotatePosQuat(joint.q, eeFFW);
  GeomUtils::multiplyPosQuat(eeFFW, globalJointTM);
  *errorT = localTargetFF;
  GeomUtils::multiplyPosQuat(*errorT, globalJointTM);
  GeomUtils::premultiplyInversePosQuat(eeFFW, *errorT);
}

//----------------------------------------------------------------------------------------------------------------------
float positionError(
  const GeomUtils::PosQuat& localEndEffectorFF,
  const GeomUtils::PosQuat& localTargetFF)
{
  return localEndEffectorFF.t.distanceTo(localTargetFF.t);
}

//----------------------------------------------------------------------------------------------------------------------
float orientationError(
  const GeomUtils::PosQuat& localEndEffectorFF,
  const GeomUtils::PosQuat& localTargetFF)
{
  return fabsf(1.0f - fabsf(localEndEffectorFF.q.dot(localTargetFF.q)));
}

//----------------------------------------------------------------------------------------------------------------------
float poleVectorError(
  const GeomUtils::PosQuat& localEndEffectorFF,
  const GeomUtils::PosQuat& localTargetFF,
  const PoleVectorControlParams& poleVectorParams)
{
  return fabsf(1.0f -
    0.5f * (localEndEffectorFF.q.rotateVector(poleVectorParams.controlPoleVector).dot(
      localTargetFF.q.rotateVector(poleVectorParams.referencePoleVector)) + 1.0f));
}

//----------------------------------------------------------------------------------------------------------------------
bool closeEnough(
  const GeomUtils::PosQuat& joint,
  const GeomUtils::PosQuat& localEndEffector,
  const GeomUtils::PosQuat& localTargetFF,
  const Params* params)
{
  // End effector orientation in fixed frame
  GeomUtils::PosQuat eeFF;
  GeomUtils::multiplyPosQuat(eeFF, localEndEffector, joint);

  // Position error
  bool closeEnoughResult = true;
  if (closeEnoughResult && (params->constraints & IKCONSTRAINT_POSITION) &&
      params->targetPositionWeight > 0)
  {
    closeEnoughResult = positionError(eeFF, localTargetFF) <= params->accuracy;
  }

  // Orientation error
  if (closeEnoughResult && (params->constraints & IKCONSTRAINT_ORIENTATION) &&
      params->targetOrientationWeight > 0)
  {
    closeEnoughResult = orientationError(eeFF, localTargetFF) <= params->orientationAccuracy;
  }

  // Pole vector error
  if (closeEnoughResult && (params->constraints & IKCONSTRAINT_POLEVECTOR) &&
      params->endEffectorPoleVectorParams.active &&
      params->endEffectorPoleVectorParams.weight > 0)
  {
    closeEnoughResult = poleVectorError(eeFF, localTargetFF, params->endEffectorPoleVectorParams) <=
                        params->orientationAccuracy;
  }

  return closeEnoughResult;
}

//----------------------------------------------------------------------------------------------------------------------
bool divergence(
  const Quat& qPrev,
  const Quat& qNext,
  const GeomUtils::PosQuat& localEndEffector,
  const GeomUtils::PosQuat& localTargetFF,
  const Params* params)
{
  GeomUtils::PosQuat eePrev = localEndEffector;
  GeomUtils::rotatePosQuat(qPrev, eePrev);
  GeomUtils::PosQuat eeNext = localEndEffector;
  GeomUtils::rotatePosQuat(qNext, eeNext);

  // Position divergence
  if ((params->constraints & IKCONSTRAINT_PRIMARY_POSITION) &&
      eeNext.t.distanceSquaredTo(localTargetFF.t) > (eePrev.t.distanceSquaredTo(localTargetFF.t) + 1e-3f))
  {
    return true;
  }

  // Orientation divergence
  if ((params->constraints & IKCONSTRAINT_PRIMARY_ORIENTATION) &&
      fabsf(eeNext.q.dot(localTargetFF.q)) < (fabsf(eePrev.q.dot(localTargetFF.q)) - 1e-3f))
  {
    return true;
  }

  return false;
}

//----------------------------------------------------------------------------------------------------------------------
void forRotationToTarget(
  const PerJointParams& jointParams,
  const Quat& qPrev,
  Quat& qOut,
  const IKSolverData& solverData)
{
  // Avoid singularities
  if (solverData.localEndEffector.t.magnitudeSquared() > GeomUtils::gTolSq &&
      solverData.localTarget.t.magnitudeSquared() > GeomUtils::gTolSq)
  {
    Vector3 pointerToEndEffector = vNormalise(qPrev.rotateVector(solverData.localEndEffector.t));
    Vector3 pointerToTarget = vNormalise(solverData.localTarget.t);
    if (jointParams.isHinge)
    {
      qOut =
        GeomUtils::forRotationAroundAxisSoft(
          pointerToEndEffector, pointerToTarget, jointParams.hingeAxis, xHingeSoftness, xFlipSoftness) * qPrev;
    }

    // If this isn't a hinge, then rotate around the shortest arc
    else
    {
      qOut = GeomUtils::forRotationSoft(pointerToEndEffector, pointerToTarget, xFlipSoftness);
      qOut *= qPrev;
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void forRotationToTarget(
  const PerJointParams& jointParams,
  const Quat& qPrev,
  Quat& qOut,
  float directionHintsFactor,
  const IKSolverData& solverData)
{
  Vector3 pointerToEndEffectorFF = qPrev.rotateVector(solverData.localEndEffector.t);
  Vector3 pointerToTargetFF = solverData.localTarget.t;

  // Avoid singularities
  // This causes a discontinuity as the target passes through the joint, where it does
  // nothing, but this is unsolvable anyway and dealt with by flip smoothing.
  //  Save non-normalised versions of the pointer vectors
  Vector3 targetVec = pointerToTargetFF;
  float distToEndEffectorSquared = pointerToEndEffectorFF.magnitudeSquared();
  float distToTargetSquared = pointerToTargetFF.magnitudeSquared();
  if (distToEndEffectorSquared > GeomUtils::gTolSq &&
      distToTargetSquared > GeomUtils::gTolSq)
  {
    pointerToEndEffectorFF.normalise();
    pointerToTargetFF.normalise();
    if (jointParams.isHinge)
    {
      qOut =
        GeomUtils::forRotationAroundAxisSoft(
          pointerToEndEffectorFF, pointerToTargetFF, jointParams.hingeAxis, xHingeSoftness, xFlipSoftness);
    }

    // If this isn't a hinge, then rotate around the shortest arc
    else
    {
      qOut = GeomUtils::forRotationSoft(pointerToEndEffectorFF, pointerToTargetFF, xFlipSoftness);
    }
    qOut *= qPrev;
  }

  // DIRECTION HINT MODIFIERS
  // Increase contraction to prevent locking, increase extension to improve convergence
  // speed.
  float distToTarget = fastSqrt(distToTargetSquared);
  float distToEndEffector = fastSqrt(distToEndEffectorSquared);

  // Blend towards the direction hint orientation if contracting, and increase the
  // rotation returned by the IK above (the call to forRotation) when extending the
  // limb, controlled by the user scale factor and the relative distance of end effector
  // and target. Once again, setting the direction hint quat's w-value to greater than 1
  // will disable the direction hints system for this joint.
  if (jointParams.directionHintQuat.w <= 1.0f &&
      (distToEndEffector > GeomUtils::nTol || distToTarget < GeomUtils::nTol))
  {
    float distanceFactor;
    if (distToTarget < GeomUtils::nTol)
    {
      distanceFactor = 0;
    }
    else
    {
      distanceFactor = distToTarget / distToEndEffector;
    }

    // Measure the amount of swing motion since the beginning of the solve (to account
    // for secondaries).
    float scale = distToTarget * distToEndEffector;
    Vector3 originalEEVec = solverData.solveStartQuat.rotateVector(solverData.localEndEffector.t);
    float originalRotationAmount = 1.0f - GeomUtils::safelyDivide(originalEEVec.dot(targetVec), scale);

    // LIMB CONTRACTING - distance factor between 0 and 1
    // When contracting we want to blend from where we are after IK towards the direction
    // hint direction, which presumably the user has set to be near the centre of the
    // joint limits, if they exist.
    Quat blendToQuat = jointParams.directionHintQuat;
    //
    // When contracting the blend weight is set so that we will increase the amount we
    // move towards the hint direction as the distance to the target goes down.
    float alpha = 1.0f - distanceFactor;
    float beta = 1.0f - originalRotationAmount;
    float directionHintImportance = alpha * alpha * beta * beta;

    // LIMB EXTENDING - distance factor greater than 1
    // When extending we are going to increase the amount of rotation calculated by the
    // IK call to forRotation above, i.e. overshoot the target - this helps the speed of
    // limb extension, the rate of convergence. To do this, we simply do a lerp back to
    // the input orientation with a negative blend weight, that is equivalent to a
    // linear extrapolation of the IK rotation. The blend weight is set equal to the
    // user scale factor, so the user can control the amount of overshoot. A factor of 1
    // would typically cause oscillation, but less than 1 should converge correctly,
    // balancing oscillations with speed of convergence.
    if (distanceFactor > 1)
    {
      // We are going to blend back to the original orientation with a negative weight,
      // hence overshoot
      blendToQuat = solverData.solveStartQuat;
      directionHintImportance = -directionHintsFactor;
    }

    // Do the blend using a linear interpolation, since this allows extrapolation as well
    float fromDotTo = qOut.dot(blendToQuat);
    if (fromDotTo < 0)
    {
      blendToQuat = -blendToQuat;
      fromDotTo = -fromDotTo;
    }
    qOut.lerp(blendToQuat, directionHintImportance, fromDotTo);
  }
}

} // namespace HybridIK
} // namespace eph
