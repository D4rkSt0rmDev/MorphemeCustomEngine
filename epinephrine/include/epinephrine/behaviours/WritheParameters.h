#pragma once

// WritheParameters: shared behaviour-network type controlling how the arm/leg/
// spine writhe modules randomly displace a limb from a base pose.

#include "epinephrine/math/Matrix34.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
struct WritheParameters
{
  Matrix34 defaultPoseEndRelativeToRoot = Matrix34(Matrix34::kIdentity); ///< Transform of the end relative to the root
  float amplitudeScale = 0.0f;        ///< Proportion of limb length
  float resetTargetTP = 0.0f;         ///< Time period after which the writhe targets are recalculated
  float stiffnessScale = 0.0f;        ///< Multiplier used to multiply the normalStiffness
  float driveCompensationScale = 0.0f; ///< Multiplier used to multiply the normalDriveCompensation
  bool basedOnDefaultPose = true;     ///< If false will be based on the current endTM
};

} // namespace eph
