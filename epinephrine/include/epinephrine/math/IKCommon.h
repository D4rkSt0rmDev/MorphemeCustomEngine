#pragma once

// Shared IK solver constants and the small data package passed between solver
// utilities (IKSolverData), used by the hybrid, two-bone and point IK solvers.

#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/GeomUtils.h"
#include "epinephrine/math/PosQuat.h"
#include "epinephrine/math/JointLimits.h"
#include "epinephrine/math/HybridIK.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// Shared IK solver constants

// Limit-tightening factor to ensure clamped orientations are inside limits even after
// numerical manipulation.
const float xClampTighten = 1.0f;

// Smoothness of limit boundaries - smoothing brings the boundary inwards but improves
// convergence and smoothness.
const float xLimitSmoothness = 0.1f;

// Drop-off around hinge rotations and swivels, to prevent large rotations in poorly
// conditioned situations.
const float xHingeSoftness = 0.2f;

// Drop-off around 180 degree rotations, to prevent flipping of joints between rotating
// in one direction and rotating in the other.
const float xFlipSoftness = 0.2f;

//----------------------------------------------------------------------------------------------------------------------
// Parameters encapsulating tertiary constraints: pole vector controllers and quat
// constraints applied through the redundant degrees of freedom of an IK chain. The
// arrays are owned and filled by the caller.
struct TertiaryConstraints
{
  // Array of pole vector controllers.
  HybridIK::PoleVectorControlParams* poleVectorControllers;

  // Array of quat constraints.
  Quat* quatConstraints;

  // Array of joint indices identifying which constraints apply to which joints; aids
  // memory usage when doing multiple end effector IK.
  uint32_t* poleVectorJoints;

  // Array of joint indices identifying which constraints apply to which joints; aids
  // memory usage when doing multiple end effector IK.
  uint32_t* quatJoints;

  // Size of array of pole vector control parameters.
  uint32_t maxNumPoleVectorControllers;

  // Size of array of quat constraints.
  uint32_t maxNumRotations;

  // Number of used pole vector controllers.
  uint32_t numPoleVectorControllers;

  // Number of used quat constraints.
  uint32_t numRotations;
};

//----------------------------------------------------------------------------------------------------------------------
// Persistent (const) data for passing between solver utilities, to package common
// arguments together.
struct IKSolverData
{
  // The end effector frame in the moving frame of the current joint.
  GeomUtils::PosQuat localEndEffector;

  // The target transform in the fixed frame of the current joint.
  GeomUtils::PosQuat localTarget;

  // The fixed frame of the current joint relative to the global frame.
  GeomUtils::PosQuat globalJointTM;

  // The original joint orientation from the start of the solve.
  Quat solveStartQuat;

  // The parameters for tertiary constraints being used for this solve.
  const TertiaryConstraints* tertiaries;

  // The current position on the joint chain, starting from 0 at the root.
  uint32_t jointPosition;

  // The map from joint positions to indices into the hierarchy.
  const uint32_t* jointIndices;

  // The number of joints in this chain.
  uint32_t numJoints;
};

//----------------------------------------------------------------------------------------------------------------------
// Solver utility for tertiary constraints. Tertiary (redundancy) constraints are not
// currently resolved by the solvers, so this is a no-op kept for interface compatibility.
EPH_INLINE void solveJointTertiaries(
  float& EPH_UNUSED(weightOut),
  const HybridIK::IKJointParams* EPH_UNUSED(jointParams),
  GeomUtils::PosQuat* EPH_UNUSED(joints),
  const IKSolverData& EPH_UNUSED(solverData))
{
}

//----------------------------------------------------------------------------------------------------------------------
// Check for joint violation, also taking into account whether the joint actually has
// limits. factor scales the limit extents before testing.
EPH_INLINE char isViolated(
  const HybridIK::IKJointParams& params,
  const Quat& q,
  float factor = xClampTighten)
{
  if (!params.isLimited)
  {
    return 0;
  }
  else if (factor == 1.0f)
  {
    return JointLimits::isViolated(JointLimits::Params(params.limits, xClampTighten), q);
  }
  else
  {
    return JointLimits::isViolated(JointLimits::Params(params.limits, factor), q);
  }
}

} // namespace eph
