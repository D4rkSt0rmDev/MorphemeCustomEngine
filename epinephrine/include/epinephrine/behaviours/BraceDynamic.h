#pragma once

// BraceDynamic: a small 3-body (base/brace-limb/hazard) dynamics helper that
// finds when and where a limb should intercept an incoming hazard, treating
// base+limb as a mass connected to the root and the hazard as a separate
// moving mass (ported from the BraceDynamic type).

#include "epinephrine/math/Vector3.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
class BraceDynamic
{
public:
  float maxReachDistance = 10.0f;
  float minReachDistance = 0.0f;

  void init(float baseMass, float braceObjectMass, float hazardMass);
  void setPositions(const Vector3& basePosition, const Vector3& braceObjectPosition, const Vector3& hazardPosition);
  void setVelocities(const Vector3& baseVelocity, const Vector3& braceObjectVelocity, const Vector3& hazardVelocity);
  /// Finds the time at which the limb should intercept the hazard along braceDirection.
  float findInterceptTime(const Vector3& braceDirection, const Vector3& interceptVel);
  Vector3 getWorldVel(const Vector3& localVel) const;
  Vector3 getLocalVel(const Vector3& worldVel) const;
  /// Scales stiffness to compensate for pushing against a hazard heavier than just the limb.
  float getBufferStiffnessScale() const;
  float getControlMass() const;
  float getImpactMass() const;

private:
  float distanceScale();
  float findBestInterceptTime(const Vector3& braceDir, float mc, float Vsqr, float dir, const Vector3& Va);

  // Positions/velocities stored relative to the centre of mass, for easier calculation.
  Vector3 V0{Vector3::InitZero};
  Vector3 P0{Vector3::InitZero};
  Vector3 Ph{Vector3::InitZero};
  Vector3 Vh{Vector3::InitZero};
  Vector3 centreOfMass{Vector3::InitZero};
  Vector3 centreOfMassVelocity{Vector3::InitZero};

  float m = 0.0f;  ///< brace-limb (hand/foot) mass
  float mh = 0.0f; ///< hazard mass
  float mb = 0.0f; ///< base (body) mass
};

} // namespace eph
