#pragma once

// Pointing IK solver (otherwise known as head look IK): rotates an IK chain so that
// a direction fixed to the end effector passes through a target point.

#include <cstdint>
#include <malloc.h>
#include <new>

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
// Functions for carrying out pointing IK.
namespace PointIK
{

//----------------------------------------------------------------------------------------------------------------------
// Constants

// These values control how close the solve needs to be to a singularity in the
// 'keep upright' constraint before the effect is reduced in order to avoid instability.
const float xKeepUprightConditionRangeMin = 0.00f;
const float xKeepUprightConditionRangeMax = 0.04f;

// Determines the required accuracy for early exit, as a fraction of the remaining
// rotation. If set too low, numerical errors will mean that the algorithm thinks it
// never converges and will keep looping and iterating until the maximum iterations are
// reached.
const float xAccuracy = 1e-4f;

//----------------------------------------------------------------------------------------------------------------------
// The parameters for passing to the PointIK solver functions.
struct Params
{
  Params(uint32_t numJointsInChain)
  {
    // 16-byte aligned allocation: the joint params contain aligned math types.
    perJointParams =
      (HybridIK::IKJointParams*) _aligned_malloc(sizeof(HybridIK::IKJointParams) * numJointsInChain, 16);
    for (uint32_t j = 0; j < numJointsInChain; ++j)
    {
      new (&perJointParams[j]) HybridIK::IKJointParams;
    }
    init(numJointsInChain);
  }

  ~Params()
  {
    _aligned_free(perJointParams);
  }

  // This form of init sets attributes to their defaults.
  void init(uint32_t numJointsInChain)
  {
    pointingVector.set(1.0f, 0, 0);
    worldUpAxis.set(0.0f, 1.0f, 0.0f);
    bias = 0.0f;
    minimiseRotation = true;
    keepUpright = false;
    for (uint32_t j = 0; j < numJointsInChain; ++j)
    {
      perJointParams[j].setDefaults();
    }
  }

  // Set joint weights based on a single bias parameter which specifies the slope of a
  // linear bias curve. Takes into account disabled joints.
  // \param fixedEndEffector Ignore the last joint in the chain when doing the calculation.
  void setLinearBiasCurve(uint32_t numJointsInChain, float curveBias, bool fixedEndEffector = true);

  // Direction in frame of end effector which must pass through target.
  Vector3 pointingVector;

  // World up axis - used to implement the 'keep upright' feature.
  Vector3 worldUpAxis;

  // Value between -1 and 1, specifies the distribution of motion along the IK chain.
  float bias;

  // Instead of minimising end effector translation, minimise overall joint rotation.
  // This is the default.
  bool minimiseRotation;

  // Minimise tilt around the pointing vector, relative to the world up.
  bool keepUpright;

  // Array of per-joint solver parameters.
  HybridIK::IKJointParams* perJointParams;

private:
  // Non-copyable: owns the perJointParams array.
  Params(const Params&);
  Params& operator=(const Params&);
};

//----------------------------------------------------------------------------------------------------------------------
// Solve an IK chain.
void solve(
  const Params* params,
  GeomUtils::PosQuat* joints,
  uint32_t* jointIndices,
  uint32_t numJoints,
  const GeomUtils::PosQuat& target,
  const GeomUtils::PosQuat* globalTransform = 0);

// Solve for a single joint.
// \return The actual weight 'used', the fraction of the way towards the target
// orientation moved.
float solveAimJoint(
  const Params* params,
  GeomUtils::PosQuat* joints,
  const IKSolverData& solverData,
  float biasWeight,
  const Vector3* tiltReferenceVector = 0);

//----------------------------------------------------------------------------------------------------------------------
// Solve for a particular joint and progress to the next joint - helps prevent
// duplication of code in inward and outward loops.
// \return true if the system has been solved to sufficient accuracy.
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
  GeomUtils::PosQuat& globalJointTM);

//----------------------------------------------------------------------------------------------------------------------
// Return the standard joint bias weight based on a bias factor.
EPH_INLINE float calcBiasWeight(uint32_t jointPosition, uint32_t numJointsInChain, float bias)
{
  EPH_ASSERT(numJointsInChain >= 1);
  return ((2.0f * bias * GeomUtils::safelyDivide(float(jointPosition), float(numJointsInChain - 1), 1.0f)) + 1.0f - bias) / numJointsInChain;
}

//----------------------------------------------------------------------------------------------------------------------
// Test whether the solution has been reached to within a certain accuracy.
EPH_INLINE bool closeEnough(
  const GeomUtils::PosQuat& joint,
  const GeomUtils::PosQuat& localEndEffector,
  const GeomUtils::PosQuat& localTargetFF,
  const Vector3& pointingVector,
  float accuracy)
{
  // Vector from end effector through target (in moving frame)
  Vector3 directionToTarget = joint.q.inverseRotateVector(localTargetFF.t) - localEndEffector.t;
  directionToTarget.normalise();

  // Pointing vector in moving frame
  Vector3 pointer = localEndEffector.q.rotateVector(pointingVector);

  return fabsf(1.0f - pointer.dot(directionToTarget)) <= accuracy;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void Params::setLinearBiasCurve(
  uint32_t numJointsInChain,
  float curveBias,
  bool fixedEndEffector /* = true */)
{
  float totalWeight = 0;
  uint32_t N = fixedEndEffector ? numJointsInChain - 1 : numJointsInChain;
  for (uint32_t j = 0; j < N; ++j)
  {
    perJointParams[j].weight *= calcBiasWeight(j, N, curveBias);
    if (perJointParams[j].enabled)
    {
      totalWeight += perJointParams[j].weight;
    }
  }
  if (fixedEndEffector)
  {
    perJointParams[N].weight = 0;
  }
  if (totalWeight == 0)
  {
    return;
  }
  // Rescale to take account of fixed joints
  for (uint32_t j = 0; j < N; ++j)
  {
    perJointParams[j].weight /= totalWeight;
  }
}

} // namespace PointIK
} // namespace eph
