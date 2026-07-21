#pragma once

// Hybrid CCD/2-bone IK solver: the parameter structures passed to the solver plus the
// solve() entry points. The solver iterates a joint chain (expressed as PosQuat
// geometry) towards position, orientation and pole vector targets under weighted
// combinations of constraints, honouring joint limits and guide (bind) poses.
//
// The solver implementation lives in src/math/HybridIK.cpp; the shared solver data
// package (IKSolverData) and tuning constants live in IKCommon.h.

#include <cstdint>
#include <malloc.h>
#include <new>

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/MathUtils.h"
#include "epinephrine/math/GeomUtils.h"
#include "epinephrine/math/PosQuat.h"
#include "epinephrine/math/JointLimits.h"

namespace eph
{

// Data package shared between IK solver utilities (see IKCommon.h). Forward declared
// here for the helper function declarations below.
struct IKSolverData;

//----------------------------------------------------------------------------------------------------------------------
// Functions for carrying out Hybrid CCD IK.
namespace HybridIK
{

//----------------------------------------------------------------------------------------------------------------------
// Constraint flags - define precedence between IK constraints.
enum ConstraintFlags
{
  IKCONSTRAINT_NONE                   = 0,
  IKCONSTRAINT_PRIMARY_POSITION       = 1 << 0,
  IKCONSTRAINT_SECONDARY_POSITION     = 1 << 1,
  IKCONSTRAINT_PRIMARY_ORIENTATION    = 1 << 2,
  IKCONSTRAINT_SECONDARY_ORIENTATION  = 1 << 3,
  IKCONSTRAINT_TERTIARY_ORIENTATION   = 1 << 4,
  IKCONSTRAINT_PRIMARY_POLEVECTOR     = 1 << 5,
  IKCONSTRAINT_SECONDARY_POLEVECTOR   = 1 << 6,
  IKCONSTRAINT_TERTIARY_POLEVECTOR    = 1 << 7,
  IKCONSTRAINT_PRIMARY_BINDPOSE       = 1 << 8,
  IKCONSTRAINT_SECONDARY_BINDPOSE     = 1 << 9,
  IKCONSTRAINT_TERTIARY_BINDPOSE      = 1 << 10,
  IKCONSTRAINT_POSITION               = IKCONSTRAINT_PRIMARY_POSITION | IKCONSTRAINT_SECONDARY_POSITION,
  IKCONSTRAINT_ORIENTATION            = IKCONSTRAINT_PRIMARY_ORIENTATION | IKCONSTRAINT_SECONDARY_ORIENTATION | IKCONSTRAINT_TERTIARY_ORIENTATION,
  IKCONSTRAINT_POLEVECTOR             = IKCONSTRAINT_PRIMARY_POLEVECTOR | IKCONSTRAINT_SECONDARY_POLEVECTOR | IKCONSTRAINT_TERTIARY_POLEVECTOR,
  IKCONSTRAINT_BINDPOSE               = IKCONSTRAINT_PRIMARY_BINDPOSE | IKCONSTRAINT_SECONDARY_BINDPOSE | IKCONSTRAINT_TERTIARY_BINDPOSE,
  IKCONSTRAINT_PRIMARY_GEN_ORIENT     = IKCONSTRAINT_PRIMARY_ORIENTATION | IKCONSTRAINT_PRIMARY_POLEVECTOR,
  IKCONSTRAINT_SECONDARY_GEN_ORIENT   = IKCONSTRAINT_SECONDARY_ORIENTATION | IKCONSTRAINT_SECONDARY_POLEVECTOR,
  IKCONSTRAINT_TERTIARY_GEN_ORIENT    = IKCONSTRAINT_TERTIARY_ORIENTATION | IKCONSTRAINT_TERTIARY_POLEVECTOR
};

//----------------------------------------------------------------------------------------------------------------------
// Bit set of constraint flags.
class Constraints
{
public:
  Constraints() : m_bits(0) {}

  void set(uint32_t flag) { m_bits |= flag; }
  void clear(uint32_t flag) { m_bits &= ~flag; }
  void clearThenSet(uint32_t flags) { m_bits = flags; }
  uint32_t operator&(uint32_t flag) const { return m_bits & flag; }

private:
  uint32_t m_bits;
};

//----------------------------------------------------------------------------------------------------------------------
// A container for holding typical per-joint solver data for an IK solver.
struct IKJointParams
{
  IKJointParams() { setDefaults(); }

  // Put sensible default values into the object.
  void setDefaults()
  {
    isHinge = false;
    weight = 1.0f;
    redundancyControlWeight = 1.0f;
    isLimited = false;
    applyHardLimits = true;
    applySoftLimits = false;
    hardLimitRepulsionFactor = 0.0f;
    softLimitSoftness = 5.0f;
    limits = JointLimits::Params();
    enabled = true;
  }

  // Based on the hinge limit parameters, choose a hinge axis.
  void setHingeParametersFromLimits(
    const Vector3& parentBone,
    const Vector3& childBone)
  {
    // Using STANDARD limits - this tells us that the twist axis is the x-axis
    EPH_ASSERT(limits.type == JointLimits::STANDARD_JOINTLIMITS);

    // Hinge axis is the x-axis or negative x-axis in the limit frame
    hingeAxis.set(1.0f, 0, 0);

    // Find the orientation when the two bones are parallel in the plane perpendicular
    // to the twist axis. Do calculations in the limit frame.
    Vector3 v1 = limits.frame.inverseRotateVector(parentBone);
    Vector3 v2 = limits.offset.inverseRotateVector(childBone);
    v1.normalise();
    v2.normalise();
    Quat straightQ = GeomUtils::forRotationAroundAxis(v2, v1, hingeAxis);

    // Find the orientation when the joint is on its minimum and maximum twist limit
    Quat lowerTwistLimitQ;
    Quat upperTwistLimitQ;
    GeomUtils::twistSwingToQuat(Vector3(limits.lower.x, 0, 0), lowerTwistLimitQ);
    GeomUtils::twistSwingToQuat(Vector3(limits.upper.x, 0, 0), upperTwistLimitQ);

    // Find whichever of the two is closest to the straight orientation. This is then our
    // 'furthest bent backwards' limit. If it turns out it's the lower limit, the hinge
    // axis needs to be reversed.
    float dotQLower = fabsf(lowerTwistLimitQ.dot(straightQ));
    float dotQUpper = fabsf(upperTwistLimitQ.dot(straightQ));
    // The cosine of an angle is larger the smaller the angle
    if (dotQLower > dotQUpper)
    {
      hingeAxis = -hingeAxis;
    }

    // Rotate hinge axis back into joint frame.
    hingeAxis = limits.frame.rotateVector(hingeAxis);

    hingeAxis.normalise();
  }

  // Axis of rotation of this joint - rotation off this axis will not be allowed.
  Vector3 hingeAxis;

  // This joint is or is not a hinge.
  bool isHinge;

  // A value between 0 and 1 which restricts overall motion at this joint.
  float weight;

  // A value between 0 and 1 which restricts this joint's contribution towards tertiary
  // goals via redundant degrees of freedom.
  float redundancyControlWeight;

  // This joint's limits are defined.
  bool isLimited;
  // Clamp this joint's motion to limits provided.
  bool applyHardLimits;
  // Weight the motion of this joint based on limits.
  bool applySoftLimits;
  // A positive value which defines how easily a joint can approach the limit boundary, where
  // zero means no repulsion (joint will always move onto boundary).
  float hardLimitRepulsionFactor;
  // A positive value which defines how easily a joint will move in relation to the limit
  // boundary. The higher the value, the softer the limit and the less influence the limit
  // has on joint motion. Good values are around 5 to 10.
  float softLimitSoftness;
  // Specification of joint limits for this joint.
  JointLimits::Params limits;

  // Joint enable flag, has the same effect as setting the joint weight to zero except
  // that the original weight setting is not lost. Can be used to identify fixed joints or
  // transforms (such as end effectors) in the rig.
  bool enabled;
};

//----------------------------------------------------------------------------------------------------------------------
// A container for generic pole vector control parameters.
struct PoleVectorControlParams
{
  PoleVectorControlParams() { init(); }

  void init()
  {
    active = false;
    weight = 1.0f;
  }

  // The vector, fixed to the parent frame at this node, to be brought as close as
  // possible to the reference pole vector by using redundant joint rotation.
  Vector3 controlPoleVector;

  // The vector, fixed to the root frame (or another node if specified) that determines
  // where you would like the control pole vector to 'point'.
  Vector3 referencePoleVector;

  // Whether or not to apply redundancy control.
  bool active;

  // How much weight to give redundancy control at this node.
  float weight;
};

//----------------------------------------------------------------------------------------------------------------------
// A container for holding all the per-joint solver data.
struct PerJointParams : public IKJointParams
{
  PerJointParams() { init(); }

  void init()
  {
    IKJointParams::setDefaults();
    bindPose.identity();
    directionHintQuat.setXYZW(0.0f, 0.0f, 0.0f, 2.0f);
    positionWeight = 1.0f;
    endEffectorPoleVectorWeight = 1.0f;
    orientationWeight = 1.0f;
    bindPoseWeight = 0;
    doTwoBoneSolve = false;
    twoBoneRootJointIndex = -1;
    secondaryOnly = false;
  }

  // This joint's bind pose for bind pose constraints. Typically would be fixed.
  Quat bindPose;

  // A desired orientation, the orientation towards which this joint should tend
  // in order to keep it within a particular hemisphere (or within joint limits).
  // To indicate that this quat is not set (and so should not be used), the w value is
  // set to > 1.
  Quat directionHintQuat;

  // A value between 0 and 1 which restricts this joint's contribution towards achieving
  // position goals.
  float positionWeight;
  // A value between 0 and 1 which restricts this joint's contribution towards achieving
  // end effector pole vector targets.
  float endEffectorPoleVectorWeight;
  // A value between 0 and 1 which restricts this joint's contribution towards achieving
  // orientation targets.
  float orientationWeight;
  // A value between 0 and 1 which restricts this joint's contribution towards the
  // bind pose.
  float bindPoseWeight;

  // Use a hybrid CCD/2-bone algorithm at this joint rather than just rotating it on its
  // own. In this algorithm, each joint between the end effector and this one is treated in
  // turn as the hinge in a 2-bone solve, where this joint is the root. Currently, only
  // intermediate joints marked as hinges are considered valid middle joints.
  bool doTwoBoneSolve;

  // If this is a valid joint index (non-negative and between this joint and the root of
  // the IK chain) it marks this joint as a hinge to a two-bone system rooted by the specified
  // joint. This can substitute the doTwoBoneSolve parameter above, specifying the hinge of
  // the two-bone system instead of the root. It is more efficient because it does not require
  // additional limb traversals.
  int32_t twoBoneRootJointIndex;

  // This joint is to ignore primary constraints - use for e.g. wrists so you can turn off
  // the primary position solve and have them concern themselves only with secondary constraints.
  bool secondaryOnly;
};

//----------------------------------------------------------------------------------------------------------------------
// The parameters for passing to the Hybrid IK solver functions.
struct Params
{
  Params(uint32_t numJoints)
  {
    // 16-byte aligned allocation: the joint params contain aligned math types.
    perJointParams = (PerJointParams*) _aligned_malloc(sizeof(PerJointParams) * numJoints, 16);
    for (uint32_t j = 0; j < numJoints; ++j)
    {
      new (&perJointParams[j]) PerJointParams;
    }
    init(numJoints);
  }

  ~Params()
  {
    _aligned_free(perJointParams);
  }

  void init(uint32_t numJoints)
  {
    maxIterations = 10;
    endEffectorPoleVectorParams.init();
    constraints.clearThenSet(IKCONSTRAINT_PRIMARY_POSITION);
    reverseDirectionOfSolve = false;
    traverseOneWayOnly = false;
    directionHintsFactor = 0;
    targetPositionWeight = 1.0f;
    targetOrientationWeight = 1.0f;
    jointBindPoseWeight = 0;
    accuracy = 1e-5f;
    orientationAccuracy = 0.1f;
    for (uint32_t j = 0; j < numJoints; ++j)
    {
      perJointParams[j].init();
    }
  }

  // Maximum allowable solver iterations.
  uint32_t maxIterations;

  // End effector pole vector control.
  PoleVectorControlParams endEffectorPoleVectorParams;

  // Identifies which constraints to resolve, in which order of precedence.
  Constraints constraints;

  // Solve cycle starts from the root joint.
  bool reverseDirectionOfSolve;

  // Don't solve on return loop.
  bool traverseOneWayOnly;

  // How much to use direction hints, generally between 0 and 1 is about right.
  float directionHintsFactor;

  // Weight for position vs other competing constraints.
  float targetPositionWeight;

  // Weight for orientation vs other competing constraints.
  float targetOrientationWeight;

  // Proportion of the bind pose to apply to each joint before constraint resolution.
  float jointBindPoseWeight;

  // When end effector is this close to target, exit early.
  float accuracy;

  // When end effector is this close to target orientation (in units that approximate to
  // cosine-radians), exit early.
  float orientationAccuracy;

  // Array of per-joint solver parameters.
  PerJointParams* perJointParams;

private:
  // Non-copyable: owns the perJointParams array.
  Params(const Params&);
  Params& operator=(const Params&);
};

//----------------------------------------------------------------------------------------------------------------------
// Solve for an IK chain of specified order.
void solve(
  const Params* params,
  GeomUtils::PosQuat* joints,
  uint32_t* jointIndices,
  uint32_t numJoints,
  const GeomUtils::PosQuat& target,
  const GeomUtils::PosQuat* globalTransform = 0);

// Solve for an IK chain of specified order with additional input (solutionEE) to feed the
// solution back to the caller.
void solve(
  const Params* params,
  GeomUtils::PosQuat* joints,
  uint32_t* jointIndices,
  uint32_t numJoints,
  const GeomUtils::PosQuat& target,
  GeomUtils::PosQuat& solutionEE,
  const GeomUtils::PosQuat* globalTransform = 0);

//----------------------------------------------------------------------------------------------------------------------
// Solve for one joint: primary, secondary and tertiary position, orientation, pole
// vector and redundancies.
void solveHybridJoint(
  GeomUtils::PosQuat* joints,
  GeomUtils::PosQuat& localEndEffector,
  const IKSolverData& solverData,
  const Params* params);

// Solve CCD standard method for a single joint.
void solveCCDJoint(
  GeomUtils::PosQuat* joints,
  const IKSolverData& solverData,
  const Params* params);

// Solve 2-bone method for a single joint: treat that joint as the root and iterate over
// child joints for the hinge.
void solveTwoBoneJoint(
  GeomUtils::PosQuat* joints,
  GeomUtils::PosQuat& localEndEffector,
  const IKSolverData& solverData,
  const Params* params);

// Solve for the target distance from a specified root joint, this joint acting as the
// hinge of a two-bone system.
void solveTwoBoneHinge(
  GeomUtils::PosQuat* joints,
  const IKSolverData& solverData,
  const Params* params);

//----------------------------------------------------------------------------------------------------------------------
// Solver helper functions

// Solve for a particular joint and progress to the next joint - helps prevent
// duplication of code in inward and outward loops.
// \return true if the system has been solved to sufficient accuracy.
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
  GeomUtils::PosQuat& globalJointTM);

// Solve for a single pass of position, orientation and pole vector control, each with
// equal precedence.
void solveHybridJointPositionOrientation(
  bool isPrimary,
  GeomUtils::PosQuat* joints,
  GeomUtils::PosQuat& localEndEffector,
  const IKSolverData& solverData,
  const Params* params);

// Solve any joint for orientation and pole vector targets, either directly or around a
// redundant swivel axis depending on settings.
void solveJointOrientations(
  bool isPrimary,
  float& weightOut,
  GeomUtils::PosQuat* joints,
  const IKSolverData& solverData,
  const Params* params);

// Apply the bind pose to this joint with the appropriate weight.
void jointApplyBindPose(
  bool isPrimary,
  GeomUtils::PosQuat* joints,
  const IKSolverData& solverData,
  const Params* params);

// Allows the rig to be clamped to within limit boundaries from the outset, before the IK
// iterations begin. Currently a no-op: the solvers clamp as they go.
void preClampJoints(
  const PerJointParams* jointParams,
  GeomUtils::PosQuat* joints,
  uint32_t numJoints);

// Centralised place to do joint weighting and clamping.
void weightAndClamp(
  const PerJointParams& jointParams,
  const Quat& qPrev,
  Quat& qNext,
  bool overrideClampBetween);

// Calculate the global TM between the end effector and target.
void errorTransform(
  const GeomUtils::PosQuat& joint,
  const GeomUtils::PosQuat& localEndEffector,
  const GeomUtils::PosQuat& localTargetFF,
  const GeomUtils::PosQuat& globalJointTM,
  GeomUtils::PosQuat* errorT);

// Distance between target and end effector position.
float positionError(
  const GeomUtils::PosQuat& localEndEffectorFF,
  const GeomUtils::PosQuat& localTargetFF);

// Distance between target and end effector orientation - units as (1 - cos-half-angle).
float orientationError(
  const GeomUtils::PosQuat& localEndEffectorFF,
  const GeomUtils::PosQuat& localTargetFF);

// Distance between target and end effector pole vector - units as
// (1 - 0.5*(cos-angle + 1)).
float poleVectorError(
  const GeomUtils::PosQuat& localEndEffectorFF,
  const GeomUtils::PosQuat& localTargetFF,
  const PoleVectorControlParams& poleVectorParams);

// Check to see whether the end effector is within required accuracy of target.
bool closeEnough(
  const GeomUtils::PosQuat& joint,
  const GeomUtils::PosQuat& localEndEffector,
  const GeomUtils::PosQuat& localTargetFF,
  const Params* params);

// For testing, returns true if the end effector has moved away from the target.
bool divergence(
  const Quat& qPrev,
  const Quat& qNext,
  const GeomUtils::PosQuat& localEndEffector,
  const GeomUtils::PosQuat& localTargetFF,
  const Params* params);

// Rotate, taking into account any hinge axis provided.
void forRotationToTarget(
  const PerJointParams& jointParams,
  const Quat& qPrev,
  Quat& qOut,
  const IKSolverData& solverData);

// Rotate, taking into account any hinge axis provided, applying the 'direction hints'
// feature as appropriate. This is a separate function in order to provide the simpler
// alternative interface for external use.
void forRotationToTarget(
  const PerJointParams& jointParams,
  const Quat& qPrev,
  Quat& qOut,
  float directionHintsFactor,
  const IKSolverData& solverData);

} // namespace HybridIK
} // namespace eph
