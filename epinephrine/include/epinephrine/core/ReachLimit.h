#pragma once

// Reach limit cone: a guideline cone relative to a limb root describing the
// region the end effector can comfortably reach.

#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Matrix34.h"

namespace eph
{

struct ReachLimit
{
  /// Reaching is around the Z axis, with limits determined by rotations around the X/Y axes
  Matrix34 m_transform; // offset from the root part transform in the def (before the locator offset is applied) OR world space transform in the limb
  float m_angle;
  float m_distance;

  Vector3 getReachConeDir() const { return m_transform.zAxis(); }
};

} // namespace eph
