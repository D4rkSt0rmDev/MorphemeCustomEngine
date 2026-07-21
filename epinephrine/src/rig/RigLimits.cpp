#include "epinephrine/rig/Rig.h"

#include "epinephrine/math/GeomUtils.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
SixDOFJointModifiableLimits::SixDOFJointModifiableLimits()
  : m_swing1Limit(0.0f)
  , m_swing2Limit(0.0f)
  , m_twistLimitLow(0.0f)
  , m_twistLimitHigh(0.0f)
{
}

//----------------------------------------------------------------------------------------------------------------------
void SixDOFJointModifiableLimits::clampToLimits(
  Quat&            q,
  float            limitFrac,
  const JointDef&  jointDef,
  const Quat&      origQ) const
{
  // Get the local joint axes in each frame as l0, l1
  // axis = x, normal = y, perp = z
  Quat l0 = jointDef.m_parentPartFrame.toQuat();
  Quat l1 = jointDef.m_childPartFrame.toQuat();

  // now "assuming" the parent is at the origin (since we already have the relative rotation q)
  // we want to calculate rot, the relative rotation of the child local frame from the parent local frame
  Quat l0Inv = ~l0;
  Quat l1Inv = ~l1;

  Quat rot = l0Inv * q * l1;
  Quat origRot = l0Inv * origQ * l1;

  // convert to twist, swing1/2 and limit
  Vector3 tss, origTss;
  GeomUtils::quatToTwistSwing(rot, tss);
  GeomUtils::quatToTwistSwing(origRot, origTss);
  origTss *= limitFrac;

  // swing
  float s1Max = tanf(limitFrac * getSwing1Limit() / 4.0f);
  float s2Max = tanf(limitFrac * getSwing2Limit() / 4.0f);

  if (s1Max > 0.0f && s2Max > 0.0f)
  {
    if (GeomUtils::isPointOutsideEllipse(s2Max, s1Max, tss.y, tss.z))
    {
      if (GeomUtils::isPointOutsideEllipse(s2Max, s1Max, origTss.y, origTss.z))
      {
        // if the destination is outside the ellipse then clamp it - to either the ellipse, or
        // if the original values are also outside the ellipse then clamp to the ellipse that they lie on
        float aSquared = (origTss.y / s2Max) * (origTss.y / s2Max) + (origTss.z / s1Max) * (origTss.z / s1Max);
        float a = sqrtf(aSquared);
        s2Max = a * s2Max;
        s1Max = a * s1Max;

        // clamp if the new value is further out than the old
        if (GeomUtils::isPointOutsideEllipse(s2Max, s1Max, tss.y, tss.z))
        {
          GeomUtils::closestPointOnEllipse_newton(tss.y, tss.z, s2Max, s1Max);
        }
      }
      else
      {
        // destination is outside the ellipse, but original is inside - so clamp to the original
        GeomUtils::closestPointOnEllipse_newton(tss.y, tss.z, s2Max, s1Max);
      }
    }
  }
  else if (s1Max > 0.0f)
  {
    GeomUtils::preventValueDivergingFurtherFromLimits(
      tss.y, -s2Max, s2Max, origTss.y);
    GeomUtils::preventValueDivergingFurtherFromLimits(
      tss.z, -s1Max, s1Max, origTss.z);
  }
  // twist
  // note that the twist limit direction is reversed compared to our calculations
  GeomUtils::preventValueDivergingFurtherFromLimits(
    tss.x,
    -tanf(limitFrac * getTwistLimitHigh() / 4.0f),
    -tanf(limitFrac * getTwistLimitLow() / 4.0f),
    origTss.x);

  // limited - now convert back
  GeomUtils::twistSwingToQuat(tss, rot);
  q = l0 * rot * l1Inv;
}

//----------------------------------------------------------------------------------------------------------------------
void SixDOFJointModifiableLimits::clampToLimits(
  Quat&            q,
  float            limitFrac,
  const JointDef&  jointDef) const
{
  Quat l0 = jointDef.m_parentPartFrame.toQuat();
  Quat l1 = jointDef.m_childPartFrame.toQuat();

  Quat l0Inv = ~l0;
  Quat l1Inv = ~l1;

  Quat rot = l0Inv * q * l1;

  // convert to twist, swing1/2 and limit
  Vector3 tss;
  GeomUtils::quatToTwistSwing(rot, tss);

  // swing
  float s1Max = tanf(limitFrac * getSwing1Limit() / 4.0f);
  float s2Max = tanf(limitFrac * getSwing2Limit() / 4.0f);

  if (s1Max > 0.0f && s2Max > 0.0f)
  {
    if (GeomUtils::isPointOutsideEllipse(s2Max, s1Max, tss.y, tss.z))
    {
      // destination is outside the ellipse, but original is inside - so clamp to the original
      GeomUtils::closestPointOnEllipse_newton(tss.y, tss.z, s2Max, s1Max);
    }
  }
  else
  {
    // Simple clamp if one or both of the ranges is zero
    tss.y = clampValue(tss.y, -s2Max, s2Max);
    tss.z = clampValue(tss.z, -s1Max, s1Max);
  }
  // twist
  // note that the twist limit direction is reversed compared to our calculations
  tss.x = clampValue(
    tss.x,
    -tanf(limitFrac * getTwistLimitHigh() / 4.0f),
    -tanf(limitFrac * getTwistLimitLow() / 4.0f));

  // limited - now convert back
  GeomUtils::twistSwingToQuat(tss, rot);
  q = l0 * rot * l1Inv;
}

//----------------------------------------------------------------------------------------------------------------------
void SixDOFJointModifiableLimits::expand(const Quat& orientation, const JointDef& jointDef)
{
  Quat l0 = jointDef.m_parentPartFrame.toQuat();
  Quat l1 = jointDef.m_childPartFrame.toQuat();

  Quat l0Inv = ~l0;
  Quat rot = l0Inv * orientation * l1;

  // convert to twist, swing1/2 and limit
  Vector3 twistAndSwing;
  GeomUtils::quatToTwistSwing(rot, twistAndSwing);

  // Expand twist limit.
  const float twist(4.0f * atanf(-twistAndSwing.x)); // Map twist out of tan quarter space.

  m_twistLimitLow = (twist < m_twistLimitLow) ? twist : m_twistLimitLow;
  m_twistLimitHigh = (twist > m_twistLimitHigh) ? twist : m_twistLimitHigh;

  // Expand swing
  const float swing1(twistAndSwing.z);
  const float swing2(twistAndSwing.y);

  // Map swing limits into tan quarter space.
  // Zero swing limits are allowed - they're only clamped when written to the physics engine if
  // necessary. We still want to be able to expand hinge axes if necessary, so add just enough to
  // avoid division by zero.
  const float swing1Limit = maximum(tanf(m_swing1Limit / 4.0f), 0.001f);
  const float swing2Limit = maximum(tanf(m_swing2Limit / 4.0f), 0.001f);

  if (GeomUtils::isPointOutsideEllipse(swing1Limit, swing2Limit, swing1, swing2))
  {
    const float swing1Term = (swing1 / swing1Limit);
    const float swing2Term = (swing2 / swing2Limit);

    // Add epsilon to ensure that errors from sqrt don't lead to slightly too small joint limit.
    const float scale = sqrtf((swing1Term * swing1Term) + (swing2Term * swing2Term)) + 0.01f;

    const float swing1LimitExpanded = scale * swing1Limit;
    const float swing2LimitExpanded = scale * swing2Limit;

    EPH_ASSERT(!GeomUtils::isPointOutsideEllipse(swing1LimitExpanded, swing2LimitExpanded, swing1, swing2));

    // Map swing limits out of tan quarter space.
    m_swing1Limit = minimum(4.0f * atanf(swing1LimitExpanded), PI);
    m_swing2Limit = minimum(4.0f * atanf(swing2LimitExpanded), PI);
  }
}

//----------------------------------------------------------------------------------------------------------------------
void SixDOFJointModifiableLimits::scale(float scaleFactor)
{
  EPH_ASSERT(scaleFactor > 0.0f);

  // Scale twist limits (about the centre of range). Note: the reference implementation
  // multiplies the half-range by the factor twice on the high side; kept as-is for fidelity.
  float twistMid = (m_twistLimitHigh + m_twistLimitLow) * 0.5f;
  float scaledTwistHalfRange = (m_twistLimitHigh - m_twistLimitLow) * 0.5f * scaleFactor;
  m_twistLimitLow  = maximum(twistMid - scaledTwistHalfRange, -PI);
  m_twistLimitHigh = minimum(twistMid + scaledTwistHalfRange * scaleFactor, PI);

  // Scale swing limits.
  m_swing1Limit = clampValue(m_swing1Limit * scaleFactor, 0.0f, PI);
  m_swing2Limit = clampValue(m_swing2Limit * scaleFactor, 0.0f, PI);
}

} // namespace eph
