#pragma once

// LimbControl: the control packet produced by behaviour modules to drive a
// limb through the IK/joint-drive layer. Ported from the behaviour library
// type of the same name.
//
// This class has a number of idiosyncrasies, which will hopefully disappear
// eventually, but for now, they are very important to pay attention to:
// 1. the rootTarget and velocities only work if you have an end target or
//    orientation set (with a weight>0)
// 2. The end velocity can be slowed down by rotational damping (which exists
//    even if the orientation weight is 0) if it requires rotation of the end
//    effector
// 3. The end angular velocity can be slowed down by linear damping (which
//    exists even if the position weight is 0) if it requires movement of the
//    end effector
// 4. The VM provides no damping in the normal axis when you specify a normal
//    for the control
// Lastly, there is a weighting system employed in this class so that (for
// example) if you combine an unimportant position (with a weight of 0), and a
// valid position (with a weight of 1), you don't get a random position with a
// weight of half, instead you get the valid position with weight of half.

#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/Junction.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Matrix34.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
/// Class for controlling the rig-independent limb structures
//----------------------------------------------------------------------------------------------------------------------
struct LimbControl
{
  // functions

  LimbControl(float stiffness, float dampingRatio, float driveCompensation);
  void setTargetPos(const Vector3& targetPos, float positionWeight, const Vector3& velocityOfTargetPos = Vector3(0, 0, 0));
  void setTargetNormal(
    const Vector3& targetNormal, float normalWeight,
    const Vector3& angularVelocityOfTargetNormal = Vector3(0, 0, 0),
    const Vector3& localNormalVector = Vector3(1, 0, 0));
  /// Note that only the orientation part of targetOrientation is used.
  void setTargetOrientation(
    const Matrix34& targetOrientation, float orientWeight,
    const Vector3& angularVelocityOfTargetOrientation = Vector3(0, 0, 0));
  void setTargetOrientation(
    const Quat& targetOrientation, float orientWeight,
    const Vector3& angularVelocityOfTargetOrientation = Vector3(0, 0, 0));
  void setExpectedRootPosForTarget(
    const Vector3& rootTargetPos, float rootPositionWeight,
    const Vector3& velocityOfRootTarget = Vector3(0, 0, 0));
  void setExpectedRootOrientationForTarget(
    const Quat& rootTargetOrientation, float rootOrientationWeight,
    const Vector3& angularVelocityOfRootTarget = Vector3(0, 0, 0));
  void setExpectedRootForTarget(
    const Matrix34& rootTarget, float rootTargetWeight,
    const Vector3& velocityOfRootTarget = Vector3(0, 0, 0),
    const Vector3& angularVelocityOfRootTarget = Vector3(0, 0, 0));
  void setEndSupportAmount(float endSupportAmount);
  void setRootSupportedAmount(float rootSupportedAmount);
  /// Implicit stiffness is in 0 to 1 range, 1 is normal/correct implicit stiffness, 0 means there is no
  /// stiffness from the internal drive strength/damping on external impacts
  void setImplicitStiffness(float implicitStiffness);
  /// This sets the skin width of all the parts in the limb to the original authored value plus skinWidthIncrease
  void setSkinWidthIncrease(float skinWidthIncrease);
  /// This scales the gravity compensation clamp
  void setGravityCompensation(float gravityCompensation);
  /// This sets the amount by which the strength should be increased when the limb is marked as supporting.
  /// With a value of 1 (the default), then the strength is increased so that the root will have the same
  /// acceleration control as the end would normally have. With a value of 0 then the strength is not modified.
  void setSupportForceMultiplier(float supportForceMultiplier);
  void setSoftLimitStiffnessScale(float softLimitStiffnessScale);
  void setSwivelAmount(float swivelAmount);
  void setDamping(float damping);
  void setEndFrictionScale(float endFrictionScale);
  /// Small values will fully control the limb. 1.0 will result in zero strength at the last joint.
  /// Larger values will confine strength to just the rootward joints.
  void setStrengthReductionTowardsEnd(float reduction);
  void setUseIncrementalIK(bool useIncrementalIK);
  Vector3 getTargetPos() const;
  Matrix34 getExpectedRootForTarget() const;
  Vector3 getExpectedRootPosForTarget() const;
  Quat getExpectedRootOrientationForTarget() const;
  Quat getTargetOrientation() const;
  Vector3 getTargetNormal() const;
  Vector3 getLocalNormalVector() const;
  Vector3 getTargetsVelocity() const;
  Vector3 getTargetsAngularVelocity() const;
  Vector3 getRootsVelocity() const;
  Vector3 getRootsAngularVelocity() const;
  float getPositionWeight() const;
  float getRootPositionWeight() const;
  float getRootOrientationWeight() const;
  float getNormalWeight() const;
  float getOrientationWeight() const;
  float getStiffness() const;
  float getDampingRatio() const;
  float getStrength() const;
  float getDamping() const;
  float getDriveCompensation() const;
  float getEndSupportAmount() const;
  float getRootSupportedAmount() const;
  bool getStrongFrictionDisabled() const;
  float getEndFrictionScale() const;
  float getImplicitStiffness() const;
  float getSkinWidthIncrease() const;
  float getGravityCompensation() const;
  float getSupportForceMultiplier() const;
  float getSoftLimitStiffnessScale() const;
  float getSwivelAmount() const;
  float getStrengthReductionTowardsEnd() const;
  bool getUseIncrementalIK() const;
  void setTargetDeltaStep(float w);
  float getTargetDeltaStep() const;
  void setCollisionGroupIndex(float index);
  float getCollisionGroupIndex() const;
  void setControlAmount(uint32_t controlType, float amount);
  const LimbControlAmounts* getControlAmounts() const;
  void reinit(float stiffness, float dampingRatio, float driveCompensation);

private:

  Vector3 m_weightedRootTargetPosition;        ///< weighted by m_weightedRootPositionWeight
  Quat m_weightedRootTargetOrientation;        ///< weighted by m_weightedRootOrientationWeight
  Quat m_weightedTargetOrientation;            ///< weighted by m_weightedOrientationWeight
  Vector3 m_weightedTargetPosition;            ///< weighted by m_weightedPositionWeight
  Vector3 m_weightedTargetNormal;              ///< weighted by m_weightedNormalWeight
  Vector3 m_weightedLocalNormal;               ///< weighted by m_weightedNormalWeight
  Vector3 m_weightedRootTargetVelocity;        ///< weighted by m_weightedRootPositionWeight
  Vector3 m_weightedRootTargetAngularVelocity; ///< weighted by m_weightedRootOrientationWeight
  Vector3 m_weightedTargetVelocity;            ///< weighted by m_weightedPositionWeight
  Vector3 m_weightedTargetAngularVelocity;     ///< weighted by m_weightedNormalWeight or m_weightedOrientationWeight depending

  LimbControlAmounts m_debugControlAmounts;

  float m_strength;  // Values weighted by the importance only
  float m_damping;
  float m_driveCompensation;  ///< we store the square value so add/merges act like they do on stiffness
  float m_endSupportAmount;
  float m_rootSupportedAmount;
  float m_implicitStiffness;
  float m_endFrictionScale;
  float m_skinWidthIncrease;  ///< Amount the skin width should be greater than the authored value
  float m_strengthReductionTowardsEnd;
  float m_targetDeltaStep;  // AdvancedIK stepsize between 0 and 1
  float m_useIncrementalIK; // when this value is 0 incremental IK is disabled and the IK solution is reset to the guide pose before each solve.
  float m_swivelAmount;     // Guide pose system swivel weight between -1 and 1
  float m_collisionGroupIndex; // The collision set to enable - note that this will only be valid if the importance
                               // of the result is 1 - i.e. it came from a single output. Float so that it goes
                               // through the blending junctions.
  float m_weightedRootPositionWeight;    // Singly weighted values - weighted by m_strength
  float m_weightedRootOrientationWeight;
  float m_weightedPositionWeight;
  float m_weightedNormalWeight;
  float m_weightedOrientationWeight;
  float m_weightedGravityCompensation;
  float m_weightedSupportForceMultipler;
  float m_softLimitStiffnessScale;

public:

  // Default construction gives a zero-strength ("empty") control. The reference
  // implementation left the memory uninitialised; since these objects are owned
  // by value in the ported modules, we initialise to the empty state instead.
  LimbControl();

public:

  EPH_INLINE void operator*=(const float fVal)
  {
    m_weightedRootTargetPosition *= fVal;
    m_weightedRootTargetOrientation *= fVal;
    m_weightedTargetOrientation *= fVal;
    m_weightedTargetPosition *= fVal;
    m_weightedTargetNormal *= fVal;
    m_weightedLocalNormal *= fVal;
    m_weightedRootTargetVelocity *= fVal;
    m_weightedRootTargetAngularVelocity *= fVal;
    m_weightedTargetVelocity *= fVal;
    m_weightedTargetAngularVelocity *= fVal;
    m_debugControlAmounts *= fVal;
    m_strength *= fVal;
    m_damping *= fVal;
    m_driveCompensation *= fVal;
    m_endSupportAmount *= fVal;
    m_rootSupportedAmount *= fVal;
    m_implicitStiffness *= fVal;
    m_endFrictionScale *= fVal;
    m_skinWidthIncrease *= fVal;
    m_strengthReductionTowardsEnd *= fVal;
    m_targetDeltaStep *= fVal;
    m_useIncrementalIK *= fVal;
    m_swivelAmount *= fVal;
    m_collisionGroupIndex *= fVal;
    m_weightedRootPositionWeight *= fVal;
    m_weightedRootOrientationWeight *= fVal;
    m_weightedPositionWeight *= fVal;
    m_weightedNormalWeight *= fVal;
    m_weightedOrientationWeight *= fVal;
    m_weightedGravityCompensation *= fVal;
    m_weightedSupportForceMultipler *= fVal;
    m_softLimitStiffnessScale *= fVal;
  }

  EPH_INLINE LimbControl operator*(const float fVal) const
  {
    LimbControl result;
    result.m_weightedRootTargetPosition = m_weightedRootTargetPosition * fVal;
    result.m_weightedRootTargetOrientation = m_weightedRootTargetOrientation * fVal;
    result.m_weightedTargetOrientation = m_weightedTargetOrientation * fVal;
    result.m_weightedTargetPosition = m_weightedTargetPosition * fVal;
    result.m_weightedTargetNormal = m_weightedTargetNormal * fVal;
    result.m_weightedLocalNormal = m_weightedLocalNormal * fVal;
    result.m_weightedRootTargetVelocity = m_weightedRootTargetVelocity * fVal;
    result.m_weightedRootTargetAngularVelocity = m_weightedRootTargetAngularVelocity * fVal;
    result.m_weightedTargetVelocity = m_weightedTargetVelocity * fVal;
    result.m_weightedTargetAngularVelocity = m_weightedTargetAngularVelocity * fVal;
    result.m_debugControlAmounts = m_debugControlAmounts * fVal;
    result.m_strength = m_strength * fVal;
    result.m_damping = m_damping * fVal;
    result.m_driveCompensation = m_driveCompensation * fVal;
    result.m_endSupportAmount = m_endSupportAmount * fVal;
    result.m_rootSupportedAmount = m_rootSupportedAmount * fVal;
    result.m_implicitStiffness = m_implicitStiffness * fVal;
    result.m_endFrictionScale = m_endFrictionScale * fVal;
    result.m_skinWidthIncrease = m_skinWidthIncrease * fVal;
    result.m_strengthReductionTowardsEnd = m_strengthReductionTowardsEnd * fVal;
    result.m_targetDeltaStep = m_targetDeltaStep * fVal;
    result.m_useIncrementalIK = m_useIncrementalIK * fVal;
    result.m_swivelAmount = m_swivelAmount * fVal;
    result.m_collisionGroupIndex = m_collisionGroupIndex * fVal;
    result.m_weightedRootPositionWeight = m_weightedRootPositionWeight * fVal;
    result.m_weightedRootOrientationWeight = m_weightedRootOrientationWeight * fVal;
    result.m_weightedPositionWeight = m_weightedPositionWeight * fVal;
    result.m_weightedNormalWeight = m_weightedNormalWeight * fVal;
    result.m_weightedOrientationWeight = m_weightedOrientationWeight * fVal;
    result.m_weightedGravityCompensation = m_weightedGravityCompensation * fVal;
    result.m_weightedSupportForceMultipler = m_weightedSupportForceMultipler * fVal;
    result.m_softLimitStiffnessScale = m_softLimitStiffnessScale * fVal;
    return result;
  }

  EPH_INLINE void operator+=(const LimbControl& rhs)
  {
    m_weightedRootTargetPosition += rhs.m_weightedRootTargetPosition;
    m_weightedRootTargetOrientation += rhs.m_weightedRootTargetOrientation;
    m_weightedTargetOrientation += rhs.m_weightedTargetOrientation;
    m_weightedTargetPosition += rhs.m_weightedTargetPosition;
    m_weightedTargetNormal += rhs.m_weightedTargetNormal;
    m_weightedLocalNormal += rhs.m_weightedLocalNormal;
    m_weightedRootTargetVelocity += rhs.m_weightedRootTargetVelocity;
    m_weightedRootTargetAngularVelocity += rhs.m_weightedRootTargetAngularVelocity;
    m_weightedTargetVelocity += rhs.m_weightedTargetVelocity;
    m_weightedTargetAngularVelocity += rhs.m_weightedTargetAngularVelocity;
    m_debugControlAmounts += rhs.m_debugControlAmounts;
    m_strength += rhs.m_strength;
    m_damping += rhs.m_damping;
    m_driveCompensation += rhs.m_driveCompensation;
    m_endSupportAmount += rhs.m_endSupportAmount;
    m_rootSupportedAmount += rhs.m_rootSupportedAmount;
    m_implicitStiffness += rhs.m_implicitStiffness;
    m_endFrictionScale += rhs.m_endFrictionScale;
    m_skinWidthIncrease += rhs.m_skinWidthIncrease;
    m_strengthReductionTowardsEnd += rhs.m_strengthReductionTowardsEnd;
    m_targetDeltaStep += rhs.m_targetDeltaStep;
    m_useIncrementalIK += rhs.m_useIncrementalIK;
    m_swivelAmount += rhs.m_swivelAmount;
    m_collisionGroupIndex += rhs.m_collisionGroupIndex;
    m_weightedRootPositionWeight += rhs.m_weightedRootPositionWeight;
    m_weightedRootOrientationWeight += rhs.m_weightedRootOrientationWeight;
    m_weightedPositionWeight += rhs.m_weightedPositionWeight;
    m_weightedNormalWeight += rhs.m_weightedNormalWeight;
    m_weightedOrientationWeight += rhs.m_weightedOrientationWeight;
    m_weightedGravityCompensation += rhs.m_weightedGravityCompensation;
    m_weightedSupportForceMultipler += rhs.m_weightedSupportForceMultipler;
    m_softLimitStiffnessScale += rhs.m_softLimitStiffnessScale;
  }

  EPH_INLINE LimbControl operator+(const LimbControl& rhs) const
  {
    LimbControl result;
    result.m_weightedRootTargetPosition = m_weightedRootTargetPosition + rhs.m_weightedRootTargetPosition;
    result.m_weightedRootTargetOrientation = m_weightedRootTargetOrientation + rhs.m_weightedRootTargetOrientation;
    result.m_weightedTargetOrientation = m_weightedTargetOrientation + rhs.m_weightedTargetOrientation;
    result.m_weightedTargetPosition = m_weightedTargetPosition + rhs.m_weightedTargetPosition;
    result.m_weightedTargetNormal = m_weightedTargetNormal + rhs.m_weightedTargetNormal;
    result.m_weightedLocalNormal = m_weightedLocalNormal + rhs.m_weightedLocalNormal;
    result.m_weightedRootTargetVelocity = m_weightedRootTargetVelocity + rhs.m_weightedRootTargetVelocity;
    result.m_weightedRootTargetAngularVelocity = m_weightedRootTargetAngularVelocity + rhs.m_weightedRootTargetAngularVelocity;
    result.m_weightedTargetVelocity = m_weightedTargetVelocity + rhs.m_weightedTargetVelocity;
    result.m_weightedTargetAngularVelocity = m_weightedTargetAngularVelocity + rhs.m_weightedTargetAngularVelocity;
    result.m_debugControlAmounts = m_debugControlAmounts + rhs.m_debugControlAmounts;
    result.m_strength = m_strength + rhs.m_strength;
    result.m_damping = m_damping + rhs.m_damping;
    result.m_driveCompensation = m_driveCompensation + rhs.m_driveCompensation;
    result.m_endSupportAmount = m_endSupportAmount + rhs.m_endSupportAmount;
    result.m_rootSupportedAmount = m_rootSupportedAmount + rhs.m_rootSupportedAmount;
    result.m_implicitStiffness = m_implicitStiffness + rhs.m_implicitStiffness;
    result.m_endFrictionScale = m_endFrictionScale + rhs.m_endFrictionScale;
    result.m_skinWidthIncrease = m_skinWidthIncrease + rhs.m_skinWidthIncrease;
    result.m_strengthReductionTowardsEnd = m_strengthReductionTowardsEnd + rhs.m_strengthReductionTowardsEnd;
    result.m_targetDeltaStep = m_targetDeltaStep + rhs.m_targetDeltaStep;
    result.m_useIncrementalIK = m_useIncrementalIK + rhs.m_useIncrementalIK;
    result.m_swivelAmount = m_swivelAmount + rhs.m_swivelAmount;
    result.m_collisionGroupIndex = m_collisionGroupIndex + rhs.m_collisionGroupIndex;
    result.m_weightedRootPositionWeight = m_weightedRootPositionWeight + rhs.m_weightedRootPositionWeight;
    result.m_weightedRootOrientationWeight = m_weightedRootOrientationWeight + rhs.m_weightedRootOrientationWeight;
    result.m_weightedPositionWeight = m_weightedPositionWeight + rhs.m_weightedPositionWeight;
    result.m_weightedNormalWeight = m_weightedNormalWeight + rhs.m_weightedNormalWeight;
    result.m_weightedOrientationWeight = m_weightedOrientationWeight + rhs.m_weightedOrientationWeight;
    result.m_weightedGravityCompensation = m_weightedGravityCompensation + rhs.m_weightedGravityCompensation;
    result.m_weightedSupportForceMultipler = m_weightedSupportForceMultipler + rhs.m_weightedSupportForceMultipler;
    result.m_softLimitStiffnessScale = m_softLimitStiffnessScale + rhs.m_softLimitStiffnessScale;
    return result;
  }

  EPH_INLINE void doQuatFlip(const LimbControl& acc)
  {
    if (m_weightedRootTargetOrientation.dot(acc.m_weightedRootTargetOrientation) < 0.0f)
      m_weightedRootTargetOrientation.negate();
    if (m_weightedTargetOrientation.dot(acc.m_weightedTargetOrientation) < 0.0f)
      m_weightedTargetOrientation.negate();
  }

}; // struct LimbControl

// choose closest version of quat since there are two quats per attitude
template<>
EPH_INLINE void quatFlip(LimbControl& val, const LimbControl& acc)
{
  val.doQuatFlip(acc);
}

} // namespace eph
