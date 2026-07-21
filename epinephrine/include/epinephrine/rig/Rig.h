#pragma once

// Physics rig abstraction: the interface the behaviour network uses to drive
// and query the character's physical body. The concrete implementation
// (rig/RigPhysX) lives on top of PhysX rigid bodies + D6 joints.
//
// Part/Joint/RigDef/Rig mirror the pieces of a typical physics-rig API:
// parts are rigid bodies, joints connect a child part to its parent and hold
// muscle-drive (strength/damping/target orientation) plus hard limits.

#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Matrix34.h"
#include "epinephrine/math/MathUtils.h"

namespace eph
{

class Rig;
class RigPart;
class RigJoint;
class RigDef;

//----------------------------------------------------------------------------------------------------------------------
// Definition of a six-dof joint connecting a child part to its parent: joint
// frames in each part's local space plus the drive and limit parameters.
class JointDef
{
public:
  Matrix34 m_parentPartFrame;  // joint frame in the parent part's local space
  Matrix34 m_childPartFrame;   // joint frame in the child part's local space
  int32_t  m_parentPartIndex = -1;
  int32_t  m_childPartIndex = -1;
};

//----------------------------------------------------------------------------------------------------------------------
// Modifiable hard limits of a six-dof joint (swing ellipse + twist range).
// clampToLimits operates on the rotation from parent to child joint body.
class SixDOFJointModifiableLimits
{
public:
  SixDOFJointModifiableLimits();

  float getSwing1Limit() const { return m_swing1Limit; }
  float getSwing2Limit() const { return m_swing2Limit; }
  float getTwistLimitLow() const { return m_twistLimitLow; }
  float getTwistLimitHigh() const { return m_twistLimitHigh; }

  void setSwingLimit(float swing1Limit, float swing2Limit)
  {
    m_swing1Limit = swing1Limit;
    m_swing2Limit = swing2Limit;
  }
  void setTwistLimit(float twistLimitLow, float twistLimitHigh)
  {
    EPH_ASSERT(twistLimitLow <= twistLimitHigh);
    m_twistLimitLow  = twistLimitLow;
    m_twistLimitHigh = twistLimitHigh;
  }

  /// Modifies q (rotation from parent to child joint body) to comply with the limits,
  /// multiplied by limitFrac to allow conservative limiting. If origQ is supplied and
  /// found outside the limits, the clamp is done to the ellipse expanded to include it,
  /// so rotations are prevented from going further out without snapping back.
  void clampToLimits(Quat& q, float limitFrac, const JointDef& jointDef, const Quat& origQ) const;
  void clampToLimits(Quat& q, float limitFrac, const JointDef& jointDef) const;

  /// Expand the limits to accommodate the supplied orientation.
  void expand(const Quat& orientation, const JointDef& jointDef);
  /// Scale the limits by the specified amount.
  void scale(float scaleFactor);

protected:
  float m_swing1Limit;    ///< The angular limit of the swing1 axis.
  float m_swing2Limit;    ///< The angular limit of the swing2 axis.
  float m_twistLimitLow;  ///< The lower angular limit of the twist axis.
  float m_twistLimitHigh; ///< The higher angular limit of the twist axis.
};

//----------------------------------------------------------------------------------------------------------------------
// Hard limits of a six-dof joint: modifiable limits plus the contact padding.
class SixDOFJointLimits
{
public:
  float getSwing1Limit() const { return m_modifiableLimits.getSwing1Limit(); }
  float getSwing2Limit() const { return m_modifiableLimits.getSwing2Limit(); }
  float getTwistLimitLow() const { return m_modifiableLimits.getTwistLimitLow(); }
  float getTwistLimitHigh() const { return m_modifiableLimits.getTwistLimitHigh(); }

  float getSwingLimitContactDistance() const { return m_swingLimitContactDistance; }
  float getTwistLimitContactDistance() const { return m_twistLimitContactDistance; }

  void setSwingLimit(float swing1Limit, float swing2Limit, float contactDistance)
  {
    m_modifiableLimits.setSwingLimit(swing1Limit, swing2Limit);
    m_swingLimitContactDistance = minimum(contactDistance, minimum(swing1Limit, swing2Limit));
  }
  void setTwistLimit(float twistLimitLow, float twistLimitHigh, float contactDistance)
  {
    m_modifiableLimits.setTwistLimit(twistLimitLow, twistLimitHigh);
    m_twistLimitContactDistance = minimum(contactDistance, (twistLimitHigh - twistLimitLow) * 0.5f);
  }

  const SixDOFJointModifiableLimits& getModifiableLimits() const { return m_modifiableLimits; }
  SixDOFJointModifiableLimits& getModifiableLimits() { return m_modifiableLimits; }

protected:
  SixDOFJointModifiableLimits m_modifiableLimits;

  float m_swingLimitContactDistance = 0.0f; ///< The padding around the hard swing limit
  float m_twistLimitContactDistance = 0.0f; ///< The padding around the hard twist limit
};

//----------------------------------------------------------------------------------------------------------------------
// Six-dof joint definition: frames + indices + authored limits.
class SixDOFJointDef : public JointDef
{
public:
  // Allowed motion of an angular degree of freedom.
  enum Motion
  {
    MOTION_LIMITED = 0, // range of motion is limited to a specified range
    MOTION_FREE,        // range of motion is completely unlimited
    MOTION_LOCKED       // range of motion is locked
  };

  // A soft joint limit: rather than stopping motion outright (as the hard
  // limits do), the joint is driven back inside the allowed range by the
  // muscle drive itself. The limit is expressed in its own frame pair, which
  // may differ from the hard-limit joint frames.
  struct SoftLimit
  {
    Matrix34 m_parentPartFrame = Matrix34(Matrix34::kIdentity); // limit frame in the parent part's space
    Matrix34 m_childPartFrame  = Matrix34(Matrix34::kIdentity); // limit frame in the child part's space

    Motion m_swing1Motion = MOTION_FREE;
    Motion m_swing2Motion = MOTION_FREE;
    Motion m_twistMotion  = MOTION_FREE;

    float m_swing1Limit    = 0.0f; // angular limit of the swing1 axis (only if swing1 is limited)
    float m_swing2Limit    = 0.0f; // angular limit of the swing2 axis (only if swing2 is limited)
    float m_twistLimitLow  = 0.0f; // lower angular limit of the twist axis (only if twist is limited)
    float m_twistLimitHigh = 0.0f; // upper angular limit of the twist axis (only if twist is limited)

    float m_strengthScale  = 1.0f; // scales the strength of the soft-limit spring
  };

  const SixDOFJointLimits& limits() const { return m_limits; }
  SixDOFJointLimits& limits() { return m_limits; }

  /// The soft-limit data for this joint, or 0 if the joint has none.
  const SoftLimit* getSoftLimit() const { return m_hasSoftLimit ? &m_softLimit : 0; }
  SoftLimit* getSoftLimit() { return m_hasSoftLimit ? &m_softLimit : 0; }
  bool hasSoftLimit() const { return m_hasSoftLimit; }
  void setSoftLimit(const SoftLimit& softLimit) { m_softLimit = softLimit; m_hasSoftLimit = true; }

  /// Orientation of the soft-limit frame in the parent part's space
  /// (identity if the joint has no soft limit).
  Quat getSoftLimitParentLocalQuat() const
  {
    return m_hasSoftLimit ? m_softLimit.m_parentPartFrame.toQuat() : Quat(Quat::kIdentity);
  }

  SixDOFJointLimits m_limits;
  SoftLimit m_softLimit;
  bool m_hasSoftLimit = false;
};

//----------------------------------------------------------------------------------------------------------------------
class RigPart
{
public:
  virtual ~RigPart() {}

  virtual Vector3  getPosition() const = 0;
  virtual Quat     getQuaternion() const = 0;
  virtual Matrix34 getTransform() const = 0;

  /// Get/set the linear velocity of the part CoM.
  virtual Vector3  getVel() const = 0;
  virtual void     setVel(const Vector3& v) = 0;
  /// Get/set the angular velocity of the part.
  virtual Vector3  getAngVel() const = 0;
  virtual void     setAngVel(const Vector3& r) = 0;
  /// Linear velocity of the part at a given world point (differs from CoM velocity
  /// if the part has angular velocity).
  virtual Vector3  getVelocityAtPoint(const Vector3& point) const = 0;

  virtual Vector3  getLinearMomentum() const = 0;
  virtual Vector3  getAngularMomentum() const = 0;
  /// Actual dynamic mass of the part (even if the implementation fakes it for kinematics).
  virtual float    getMass() const = 0;

  /// Mass moment of inertia in the top 3x3 components, CoM position in the translation.
  virtual Matrix34 getGlobalInertiaTensor() const = 0;
  /// Inertia tensor in the principle coordinates of the mass.
  virtual Vector3  getMassSpaceInertiaTensor() const = 0;

  /// COM position in world space.
  virtual Vector3  getCOMPosition() const = 0;
  /// COM offset in local space.
  virtual Matrix34 getCOMOffsetLocal() const = 0;

  /// Makes the part either (effectively) kinematic or dynamic.
  virtual void     makeKinematic(bool kinematic, float massMultiplier, bool enableConstraint) = 0;
  virtual bool     isKinematic() const = 0;

  virtual void     enableCollision(bool enable) = 0;
  virtual bool     getCollisionEnabled() const = 0;

  /// Apply a velocity change at the world space point, with an optional multiplier for the angular amount.
  virtual void     addVelocityChange(const Vector3& velChange, const Vector3& worldPos, float angularMultiplier = 1.0f) = 0;
  /// Apply an impulse: coordinates relative to and with respect to the global frame.
  virtual void     addImpulse(const Vector3& impulse) = 0;
  /// Apply a pure torque impulse (i.e. as if via a couple), global frame.
  virtual void     addTorqueImpulse(const Vector3& torqueImpulse) = 0;
  /// Apply a pure torque (i.e. as if via a couple), global frame.
  virtual void     addTorque(const Vector3& torque) = 0;
  /// Apply a force, global frame.
  virtual void     addForce(const Vector3& force) = 0;
  /// Apply a linear velocity change.
  virtual void     addLinearVelocityChange(const Vector3& velChange) = 0;
  /// Apply an angular acceleration.
  virtual void     addAngularAcceleration(const Vector3& angularAcceleration) = 0;

  /// Calculate the position/orientation of the part in a given time, assuming constant velocity.
  Vector3          getPredictedPosition(float predTime) const;
  Quat             getPredictedQuaternion(float predTime) const;

  /// Extra mass registration (e.g. the part is attached to a heavy object); entities using
  /// getAugmentedMass will compensate.
  virtual void     setExtraMass(float EPH_UNUSED(extraMass), const Vector3& EPH_UNUSED(massCOMPosition)) {}
  /// Part mass including any extra contributions.
  virtual float    getAugmentedMass() const { return getMass(); }
  /// Part COM position including any extra mass contributions.
  virtual Vector3  getAugmentedCOMPosition() const { return getCOMPosition(); }

  Rig*             getOwningRig() { return m_rig; }
  const Rig*       getOwningRig() const { return m_rig; }

  /// Index of the parent part (-1 for the root).
  int32_t          getParentPartIndex() const { return m_parentPartIndex; }
  void             setParentPartIndex(int32_t parentPartIndex) { m_parentPartIndex = parentPartIndex; }

  void*            getUserData() const { return m_userData; }
  void             setUserData(void* userData) { m_userData = userData; }

protected:
  Rig*    m_rig = nullptr;
  int32_t m_parentPartIndex = -1;
  void*   m_userData = nullptr;
};

//----------------------------------------------------------------------------------------------------------------------
class RigJoint
{
public:
  virtual ~RigJoint() {}

  virtual void  setStrength(float strength) = 0;
  virtual float getStrength() const = 0;

  virtual void  setDamping(float damping) = 0;
  virtual float getDamping() const = 0;

  virtual Quat  getTargetOrientation() = 0;
  virtual void  setTargetOrientation(const Quat& orientation) = 0;

  /// Modifies orientation (the rotation from parent to child joint body) to comply with this
  /// joint's hard limits, multiplied by limitFrac to allow conservative limiting. If origQ is
  /// supplied and found outside the limits then they are temporarily expanded to include it
  /// first - this prevents rotations going further out without snapping them back.
  virtual void  clampToLimits(Quat& orientation, float limitFrac, const Quat* origQ) const = 0;

  /// Expands the hard limits so they are at least large enough to include orientation.
  virtual void  expandLimits(const Quat& orientation) = 0;
  /// Scales the hard limits by scaleFactor.
  virtual void  scaleLimits(float scaleFactor) = 0;
  /// Overwrite limit values with those in the joint definition.
  virtual void  resetLimits() = 0;
  /// Write limit values to the underlying physics joint.
  virtual void  writeLimits() = 0;
  /// Enable or disable the joint limit.
  virtual void  enableLimit(bool enable) = 0;

  /// Live modifiable limits (current values; may differ from the authored def).
  virtual SixDOFJointModifiableLimits& getModifiableLimits() = 0;
  virtual const SixDOFJointModifiableLimits& getModifiableLimits() const = 0;

  float getDriveMinDampingScale() const { return m_driveMinDampingScale; }

  // Drive compensation support (compliance of the drive).
  virtual bool  supportsDriveCompensation() { return false; }
  virtual void  setDriveCompensation(float EPH_UNUSED(driveCompensation)) {}
  virtual float getDriveCompensation() const { return 1.0f; }
  virtual float getExternalCompliance() const { return 1.0f; }
  virtual void  setExternalCompliance(float EPH_UNUSED(compliance)) {}

  virtual float getDriveStrengthScale() const { return 1.0f; }
  virtual float getDriveDampingScale() const { return 1.0f; }
  virtual float getDriveCompensationScale() const { return 1.0f; }

protected:
  float m_driveMinDampingScale = 1.0f;
};

//----------------------------------------------------------------------------------------------------------------------
// Definition (topology + authored properties) a rig is instanced from.
class RigDef
{
public:
  virtual ~RigDef() {}
  virtual uint32_t    getNumParts() const = 0;
  virtual uint32_t    getNumJoints() const = 0;
  virtual int32_t     getRootPartIndex() const = 0;
  virtual const char* getPartName(uint32_t index) const = 0;
  virtual int32_t     getJointIndex(int32_t partIndex1, int32_t partIndex2) const = 0;
  /// Authored six-dof joint definition (frames + limits).
  virtual const SixDOFJointDef& getJointDef(uint32_t index) const = 0;
  /// Part transform relative to the root part in bind pose.
  virtual Matrix34    getBindPoseTM(uint32_t partIndex) const = 0;
  /// Dimensions (height etc.) of the bind pose.
  virtual Vector3     getBindPoseDimensions() const = 0;
};

//----------------------------------------------------------------------------------------------------------------------
class Rig
{
public:
  //----------------------------------------------------------------------------------------------------------------------
  // Callback interface used to restrict an operation to a subset of the rig's
  // joints (e.g. the physics output mask produced by the behaviour network).
  class JointChooser
  {
  public:
    virtual ~JointChooser() {}
    virtual bool useJoint(int32_t index) const = 0;
    const RigDef* m_rigDef = nullptr;
  };

  virtual ~Rig() {}

  virtual uint32_t getNumParts() const = 0;
  virtual RigPart* getPart(uint32_t index) = 0;
  virtual const RigPart* getPart(uint32_t index) const = 0;

  virtual uint32_t getNumJoints() const = 0;
  virtual RigJoint* getJoint(uint32_t index) = 0;
  virtual const RigJoint* getJoint(uint32_t index) const = 0;

  virtual const RigDef* getRigDef() const = 0;

  /// The joint index that connects the two parts, or -1 if there is no such joint.
  virtual int32_t  getJointIndex(int32_t partIndex1, int32_t partIndex2) const = 0;
  /// Index of the part marked up as the character root.
  virtual int32_t  getRootPartIndex() const = 0;
  /// Root part transform (includes any markup offset).
  virtual Matrix34 getRootPartTransform() const = 0;

  /// Joint orientation as a quaternion (takes frame 2 to frame 1).
  virtual Quat     getJointQuat(uint32_t jointIndex) = 0;

  /// Total mass / world inertia / centre of mass / centre of mass velocity.
  virtual float    calculateMass() const = 0;
  virtual Matrix34 calculateGlobalInertiaTensor() const = 0;
  virtual Vector3  calculateCentreOfMass() const = 0;
  virtual Vector3  calculateCentreOfMassVelocity() const = 0;

  /// Disables drive strengths and restores damping on all joints.
  virtual void     restoreAllJointDrivesToDefault() = 0;

  /// Sets the friction on a part to the authored value multiplied by frictionScale.
  virtual void     scaleFrictionOnPart(const int32_t partIndex, const float frictionScale) = 0;
  /// Sets the skin width to the maximum of authored value plus skinWidthIncrease and the
  /// current skin width. A -ve value forces the increase to zero (reset to authored).
  virtual void     setSkinWidthIncrease(uint32_t partIndex, float skinWidthIncrease) = 0;

  void expandJointLimits(const uint32_t jointIndex, const Quat& orientation)
  {
    RigJoint* const joint = getJoint(jointIndex);
    EPH_ASSERT(joint);
    joint->expandLimits(orientation);
  }
  void scaleJointLimits(const uint32_t jointIndex, float scaleFactor)
  {
    RigJoint* const joint = getJoint(jointIndex);
    EPH_ASSERT(joint);
    joint->scaleLimits(scaleFactor);
  }

  void* getUserData() const { return m_userData; }
  void  setUserData(void* userData) { m_userData = userData; }

protected:
  void* m_userData = nullptr;
};

//----------------------------------------------------------------------------------------------------------------------
// Inline implementations
//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Vector3 RigPart::getPredictedPosition(float predTime) const
{
  return getPosition() + getVel() * predTime;
}

EPH_INLINE Quat RigPart::getPredictedQuaternion(float predTime) const
{
  Quat q = getQuaternion();
  const Vector3 av = getAngVel() * (0.5f * predTime);
  Quat dq(av.x, av.y, av.z, 0.0f);
  dq = dq * q;
  q.x += dq.x;
  q.y += dq.y;
  q.z += dq.z;
  q.w += dq.w;
  q.normalise();
  return q;
}

} // namespace eph
