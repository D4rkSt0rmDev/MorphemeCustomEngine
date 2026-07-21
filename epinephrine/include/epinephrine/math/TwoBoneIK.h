#pragma once

// Two-bone IK solver: an analytical solver for a root/hinge/end-effector chain,
// used on its own and as a building block of the hybrid CCD/2-bone IK solver.

#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/GeomUtils.h"
#include "epinephrine/math/PosQuat.h"
#include "epinephrine/math/JointLimits.h"
#include "epinephrine/math/HybridIK.h"
#include "epinephrine/math/IKCommon.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// Functions for carrying out two-bone IK.
namespace TwoBoneIK
{

//----------------------------------------------------------------------------------------------------------------------
// Constants that affect the operation of the solver

// Restricts the reach of the limb to slightly under the maximum, which provides
// stability to the algorithm.
static const float xTwoBoneIKReachStabilityFactor = 0.99999f;

//----------------------------------------------------------------------------------------------------------------------
// TwoBoneIK solver parameters.
struct Params
{
  // Default constructor.
  Params();

  // Calculate the hinge-to-child-bone dot product from the geometry. Set at start-up
  // and this will be corrected on every call.
  void initialiseHingeDriftParams(GeomUtils::PosQuat* joints);

  // Axis of rotation of the middle joint.
  Vector3 hingeAxis;

  // Pole vector redundancy control for the middle joint.
  HybridIK::PoleVectorControlParams midJointRedundancyParams;

  // Pole vector control for the end effector.
  HybridIK::PoleVectorControlParams endEffectorPoleVectorParams;

  // Solve for orientation weight for the end joint (only when using solveWithEndJoint()).
  float endJointOrientationWeight;

  // Contribution of swivel towards the orientation of the end effector.
  float swivelOrientationWeight;

  // Amount of swivel around the axis between root and end effector.
  float swivel;

  // Restrict the reach of the limb to this fraction of the maximum, which will prevent
  // undesirable over-straightening. Defaults to slightly under the maximum reach to
  // provide stability to the algorithm.
  float maximumReachFraction;

  // Prevent hinge joint from bending backwards (with reference to the start configuration).
  bool preventBendingBackwards;

  // A pseudo-limit on the hinge rotation: treat the angle between bone 1 and bone 2 as
  // 'backwards' if less than this value. This is different from applying normal limits in
  // that it can make the algorithm 'choose' an alternate configuration. The angle is
  // recorded in tan-half-radians to avoid calls to trig functions at runtime.
  float zeroHingeTanHalfAngle;

  // For scaling down hinge rotation when the hinge axis is ill-conditioned (with respect
  // to the two bones), set this between 0 and 1.
  //
  // Hinge rotation is scaled by the ratio of the condition number to this value, up to a
  // maximum of 1. So if it is 0 (default), there is no scaling and all hinge conditions
  // are allowed without affecting hinge rotation. If 1, only hinge axes that are
  // precisely perpendicular to the two bones will be allowed to rotate fully. Since this
  // parameter results in inaccurate results, it should only be used when 2-bone IK is
  // being used as part of an iterative IK algorithm.
  float hingeConditionLowerBound;

  // Use this to correct for drift when doing 'continuous mode' IK, i.e. never setting the
  // geometry back to a bind pose. Numerical error will cause the child bone's orientation
  // relative to the hinge axis to drift over time, effectively causing rotation around
  // other axes. Setting this value (via initialiseHingeDriftParams()) causes this to be
  // corrected.
  float hingeLocusOffset;

  // Correct hinge drift using the hingeLocusOffset param.
  bool correctHingeDrift;
};

//----------------------------------------------------------------------------------------------------------------------
// Solve - for a two joint system.
// \param joints Array of three PosQuat transforms.
// \param joints[0] The root joint, parented to the same reference frame as the target.
// \param joints[1] The hinge joint, parented to the root.
// \param joints[2] The end effector, parented to the hinge. This will not be modified.
void solve(
  const Params* params,
  GeomUtils::PosQuat* joints,
  const GeomUtils::PosQuat& target);

// Solve - for a three joint system, where orientation is also being solved for. If the
// orientation weight is less than 1, the position accuracy will be compromised if there
// is a translational offset between the end effector and end joint.
// \param joints Array of four PosQuat transforms.
// \param joints[0] The root joint, parented to the same reference frame as the target.
// \param joints[1] The hinge joint, parented to the root.
// \param joints[2] The end joint, parented to the hinge.
// \param joints[3] The end effector, parented to the end joint, to be targeted. Will not
// be modified.
void solveWithEndJoint(
  const Params* params,
  GeomUtils::PosQuat* joints,
  const GeomUtils::PosQuat& target);

// Solve - for a three joint system, where the end joint is fixed. There is a difference
// between this and solveWithEndJoint()! Namely, there can be an offset between the end
// joint and the end effector, and there will be no degrading of the position accuracy in
// the solution.
// \param joints Array of four PosQuat transforms.
// \param joints[0] The root joint, parented to the same reference frame as the target.
// \param joints[1] The hinge joint, parented to the root.
// \param joints[2] The end joint, parented to the hinge. Will not be modified.
// \param joints[3] The end effector, parented to the end joint, to be targeted. Will not
// be modified.
void solveWithFixedEndJoint(
  const Params* params,
  GeomUtils::PosQuat* joints,
  const GeomUtils::PosQuat& target);

// Solve - for a hinge joint only, returning the two angles of rotation around the hinge
// axis that can be used.
// \param hingeAxis Specified in the parent frame (the moving frame of the root joint).
// \param joints Array of three PosQuat transforms, laid out as for solve().
void solveHinge(
  const Vector3& hingeAxis,
  const GeomUtils::PosQuat* joints,
  const GeomUtils::PosQuat& target,
  float& angleOut1,
  float& angleOut2,
  float maximumReachFraction = xTwoBoneIKReachStabilityFactor);

//----------------------------------------------------------------------------------------------------------------------
// Computes the possible hinge rotation angles (as tan-half-angles), used by the main
// solve() and by solveHinge().
bool calculateHingeRotation(
  const Vector3& hingeAxis,
  const Vector3& lowerBoneVector,
  const Vector3& upperBoneVector,
  float targetDistance,
  float maximumReachFraction,
  float& tanHalfAngleOut1,
  float& tanHalfAngleOut2,
  const float* hingeLocusOffset = 0);

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Params::Params() :
  hingeAxis(1.0f, 0.0f, 0.0f),
  endJointOrientationWeight(0),
  swivelOrientationWeight(0),
  swivel(0),
  maximumReachFraction(xTwoBoneIKReachStabilityFactor),
  preventBendingBackwards(true),
  zeroHingeTanHalfAngle(0),
  hingeConditionLowerBound(0),
  hingeLocusOffset(0),
  correctHingeDrift(false)
{
  midJointRedundancyParams.init();
  endEffectorPoleVectorParams.init();
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void Params::initialiseHingeDriftParams(GeomUtils::PosQuat* joints)
{
  hingeLocusOffset = joints[1].q.rotateVector(vNormalise(joints[2].t)).dot(hingeAxis);
  correctHingeDrift = true;
}

} // namespace TwoBoneIK
} // namespace eph
