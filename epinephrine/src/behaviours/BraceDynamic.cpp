// BraceDynamic implementation (ported from BraceDynamic.cpp).

#include "epinephrine/behaviours/BraceDynamic.h"

#include "epinephrine/math/MathUtils.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
float BraceDynamic::distanceScale()
{
  return mb / (m + mb);
}

//----------------------------------------------------------------------------------------------------------------------
void BraceDynamic::init(float baseMass, float braceObjectMass, float hazardMass)
{
  m = braceObjectMass;
  mb = baseMass;
  mh = hazardMass;
  maxReachDistance = 10.0f;
}

//----------------------------------------------------------------------------------------------------------------------
void BraceDynamic::setPositions(const Vector3& basePosition, const Vector3& braceObjectPosition, const Vector3& hazardPosition)
{
  centreOfMass = (basePosition * mb + braceObjectPosition * m) / (m + mb);
  P0 = braceObjectPosition - centreOfMass;
  Ph = hazardPosition - centreOfMass;
}

//----------------------------------------------------------------------------------------------------------------------
void BraceDynamic::setVelocities(const Vector3& baseVelocity, const Vector3& braceObjectVelocity, const Vector3& hazardVelocity)
{
  centreOfMassVelocity = (baseVelocity * mb + braceObjectVelocity * m) / (m + mb);
  V0 = braceObjectVelocity - centreOfMassVelocity;
  Vh = hazardVelocity - centreOfMassVelocity;
}

//----------------------------------------------------------------------------------------------------------------------
float BraceDynamic::getBufferStiffnessScale() const
{
  // Scales stiffness to compensate for the body pushing against a bigger mass than just the hand.
  float strengthScale = 1.0f + mb * mh / (m * (mh + mb + m));
  return sqrtf(strengthScale);
}

//----------------------------------------------------------------------------------------------------------------------
float BraceDynamic::getControlMass() const
{
  return mb * m / (mb + m);
}

//----------------------------------------------------------------------------------------------------------------------
float BraceDynamic::getImpactMass() const
{
  return mb * mh / (mb + mh);
}

//----------------------------------------------------------------------------------------------------------------------
float BraceDynamic::findInterceptTime(const Vector3& braceDirection, const Vector3& interceptVel)
{
  const Vector3& Va = interceptVel;
  const float mc = (m + mh) * mb / (m + mh + mb); // combined "effective" mass
  // convert the problem into just the component in the brace direction
  const float ph = Ph.dot(braceDirection);
  const float vh = Vh.dot(braceDirection);
  const float va = Va.dot(braceDirection);
  const float Vsqr = distanceScale() * sqr((m * va + mh * vh) / (m + mh) + m * va / mb);

  // pre-interception: find the best intercept point and velocity
  float t = findBestInterceptTime(braceDirection, mc, Vsqr, 1.0f, Va);
  if (t <= 0.0f || t > -ph / vh)
  {
    t = findBestInterceptTime(braceDirection, mc, Vsqr, -1.0f, Va);
  }
  if (t <= 0.0f || t > -ph / vh)
  {
    t = 0.0f;
  }
  const float p1 = ph + vh * t;
  // if out of range, adjust the time
  if (p1 > maxReachDistance * distanceScale() && vh < 0.0f)
    return (maxReachDistance * distanceScale() - ph) / vh;
  // clamp t to be no smaller than the max time
  const float maxTime = (minReachDistance + P0.dot(braceDirection) * (distanceScale() - 1.0f) - ph) / vh;
  if (t > maxTime)
    t = maximum(maxTime, 0.0f);
  return t;
}

//----------------------------------------------------------------------------------------------------------------------
float BraceDynamic::findBestInterceptTime(const Vector3& braceDir, float mc, float Vsqr, float dir, const Vector3& Va)
{
  const float ph = Ph.dot(braceDir);
  const float vh = Vh.dot(braceDir);

  // formulate a quadratic curve to find the intersection point
  const Vector3 aV = Va * 2.0f + V0 - Vh * 3.0f;
  const Vector3 bV = (Ph - P0) * -3.0f;
  const float grad = aV.magnitude();
  const float minVal = aV.dot(bV) / aV.magnitudeSquared();
  const float a = dir * grad;
  const float height = -bV.magnitude() + grad * minVal;
  const float b = height - dir * grad * minVal;

  // standard Ax^2 + Bx + C = 0 quadratic, x is the intercept time
  const float A = mc * Vsqr * 0.5f + 2.0f * m * a * vh;
  const float B = 2.0f * m * (a * ph + b * vh);
  const float C = 2.0f * m * b * ph;
  if (B * B - 4.0f * A * C < 0.0f)
  {
    return 0.0f;
  }

  // accuracy-friendly version of the quadratic solution formula
  if (B < 0.0f)
  {
    return (-B + sqrtf(B * B - 4.0f * A * C)) / (2.0f * A);
  }
  return 2.0f * C / (-B - sqrtf(B * B - 4.0f * A * C));
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 BraceDynamic::getWorldVel(const Vector3& localVel) const
{
  return localVel + centreOfMassVelocity;
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 BraceDynamic::getLocalVel(const Vector3& worldVel) const
{
  return worldVel - centreOfMassVelocity;
}

} // namespace eph
