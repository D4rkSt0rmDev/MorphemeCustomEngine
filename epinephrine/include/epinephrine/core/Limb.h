#pragma once

// Limb controller: owns the runtime state of one limb of a body (root/end
// locators, centre of mass state, joint drives, guide pose) and drives it
// each frame through its IK solver and the physics rig.

#include "epinephrine/core/LimbInterface.h"
#include "epinephrine/core/EndConstraint.h"
#include "epinephrine/core/LimbDef.h"
#include "epinephrine/core/LimbIK.h"

namespace eph
{

class BodyDef;
class Body;

//----------------------------------------------------------------------------------------------------------------------
/// Limb controller: provides minimal interface needed to control (IK) limbs
//----------------------------------------------------------------------------------------------------------------------
class Limb : public LimbInterface
{

public:

  friend struct EffectorControlParams;

  //--------------------------------------------------------------------------------------------------------------------
  // LimbInterface API
  //--------------------------------------------------------------------------------------------------------------------

  char* getName() const override;
  LimbIK& getIK() override { return m_limbIK; }
  const LimbIK& getIK() const override { return m_limbIK; }
  Body* getBody() const override { return m_body; };
  Rig* getPhysicsRig() const override { return m_physicsRig; };
  LimbDef* getDefinition() const override { return m_definition; };

  ReachLimit getReachLimit() { return m_definition->m_reachLimit; };
  uint32_t getNumPartsInChain() const override;
  uint32_t getTotalNumParts() const override;
  uint32_t getNumJointsInChain() const override;
  uint32_t getRootIndex() const override;
  uint32_t getEndIndex() const override;
  uint32_t getBaseIndex() const override;
  uint32_t getMidIndex() const override;
  uint32_t getNumPartsBeforeBase() const override;
  int getPhysicsRigPartIndex(int limbPartIndex) const override;
  int getPhysicsRigJointIndex(int limbJointIndex) const override;
  RigPart* getPart(int limbPartIndex) override;
  const RigPart* getPart(int limbPartIndex) const override;
  RigJoint* getJoint(int physRigJointIndex) override;

  bool getIsRootLimb() const override { return m_isRootLimb; }
  LimbTypeEnum::Type getType() const override { return m_definition->m_type; }

  const Vector3& getCentreOfMass() const override { return m_COMPosition; }
  const Vector3& getCOMVelocity() const override { return m_COMVelocity; }
  const Vector3& getCOMAngularVelocity() const override { return m_COMAngularVelocity; }
  float getMass() const override { return m_mass; }

  void getLatestJointAngles(Vector3* angles) const override;
  void setLatestJointAngles(const Vector3* angles) override;
  void getLatestJointQuats(Quat* quats) const override;
  void setLatestJointQuats(const Quat* quats) override;

  bool getDebugDrawFlag(DebugDrawId id) const override { return (m_debugDrawFlags & (1u << id)) != 0; };
  void setDebugDrawFlag(DebugDrawId id, bool flag) override { setFlagBit(m_debugDrawFlags, id, flag); };
  bool getFeatureFlag(FeatureId id) const override { return (m_featureFlags & (1u << id)) != 0; };
  void setFeatureFlag(FeatureId id, bool flag) override { setFlagBit(m_featureFlags, id, flag); };

  void setDebugControlAmounts(const LimbControlAmounts& controlAmounts, float stiffnessFraction) override {
    m_controlAmounts = controlAmounts; m_stiffnessFraction = stiffnessFraction;}
  const LimbControlAmounts& getDebugControlAmounts(float& stiffnessFraction) const override {
    stiffnessFraction = m_stiffnessFraction; return m_controlAmounts;}

  //--------------------------------------------------------------------------------------------------------------------

  // API's for driving the class creation, init, update etc.
  //
  // Allocate memory, but you don't have an actual physicalBody to work on
  void create(LimbDef* limbDef, class Body* body);
  // you now know the physical character, but no memory allocating here, this is why we don't need a deinitialise
  void initialise();
  void destroy();
  void prePhysicsStep(float timeDelta, DebugInterface* pDebugDrawInst);
  void postPhysicsStep(float timeDelta);
  void disable();

  //--------------------------------------------------------------------------------------------------------------------

  /// Calculates distance from the base part's parent actor position (which will be its parent
  /// joint) to the end locator
  float calculateBaseToEndLength();

  /// Gets the end relative to the root (including the locator) offsets when in the default pose
  const Matrix34& getDefaultPoseEndRelativeToRoot() const { return m_definition->m_defaultPoseEndRelativeToRoot; }
  /// Gets the end relative to the root (including the locator) offsets when in the default pose
  const Quat& getDefaultPoseEndQuatRelativeToRoot() const { return m_definition->m_defaultPoseEndQuatRelativeToRoot; }
  float getDefaultPoseLimbLength() const { return m_definition->m_defaultPoseLimbLength; }
  /// Gets the end relative to the root (including the locator) offsets when in the zero pose
  const Matrix34& getZeroPoseEndRelativeToRoot() const { return m_definition->m_zeroPoseEndRelativeToRoot; }

  // Access to changing state
  //
  /// Get the end transform after applying the end transform offset
  const Matrix34& getEndTransform() const { return m_endTransform; }
  /// Get the root transform after applying the root transform offset
  const Matrix34& getRootTransform() const { return m_rootTransform; }
  /// get the base transform
  Matrix34 getBaseTransform() const;

  // Interactions between the limb and the environment
  //
  /// Finds the deepest contact in a rough direction
  RigPartUserData* getClosestContactInDirection(const Vector3& direction, float& distance);

  /// Returns true if at least one physics part is in contact with a physics object.
  bool isInContact() const { return m_isInContact; }

  /// Access to whether the limb is deemed to be supported by an external constraint or SK/HK
  bool getRootIsExternallySupported() const { return m_isRootExternallySupported; }
  bool getEndIsExternallySupported() const { return m_isEndExternallySupported; }
  bool getIsAtAllExternallySupported() const { return m_isRootExternallySupported || m_isEndExternallySupported; }

  /// Access to set whether the limb is deemed to be supported by an external constraint or SK/HK
  void setIsRootExternallySupported(bool b) { m_isRootExternallySupported = b; }
  void setIsEndExternallySupported(bool b) { m_isEndExternallySupported = b; }

  /// Access to the current end effector constraint
  EndConstraint& getEndConstraint() { return m_endConstraint; };
  const EndConstraint& getEndConstraint() const { return m_endConstraint; };

  /// Access to whether the limb is live (i.e. under behaviour control)
  bool getIsOutputEnabledOnAnyJoint() { return m_isOutputEnabledOnAnyJoint; }
  /// Access set to whether the limb is live (i.e. under behaviour control)
  void setIsOutputEnabledOnAnyJoint(bool b) { m_isOutputEnabledOnAnyJoint = b; }

  //--------------------------------------------------------------------------------------------------------------------

  // Access to "Effector Control Parameters": input for IK mostly from the behaviour network updated each frame.
  //
  // wholesale version of the various settor/gettor's below
  void setEffectorControlParams(const EffectorControlParams& ecp) { m_ECP = ecp; }

  /// Returns the errors between the IK target and the last IK solution
  const LimbIK::SolverErrorData& getIKSolverErrorData() const { return m_IKSolveData; }

  //--------------------------------------------------------------------------------------------------------------------

  void setForceMultiplier(int index, float forceMultiplier) { m_forceMultiplier[index] = forceMultiplier; }
  float getForceMultiplier(int index) const { return m_forceMultiplier[index]; }

  /// Adjustment must be >= 0 and <= 1 - see Body::m_softLimitAdjustment
  void setSoftLimitAdjustment(float adjustment, float stiffnessScale);

  /// Scale the external compliance requested by behaviours - applied before the implicit stiffness
  /// contribution is applied.
  void setExternalComplianceScale(float compliance) { m_externalCompliance = compliance; }

  /// Scale the friction on the physics part at the end of this limb. The friction value is set to this scale times the
  /// value in the rig def during the pre physics update. The friction value is set back to the one stored in
  /// the rig def in the post physics update.
  void setEndFrictionScale(float scale) { m_endFrictionScale = scale; }
  float getEndFrictionScale() const { return m_endFrictionScale; }

  /// Enables the collision set index (i.e. disables collision between all objects that have this
  /// collision set, which would normally be inactive by default.
  void activateCollisionGroupIndex(int index) { m_collisionGroupIndexToActivate = index; }
  int  getCollisionGroupIndexToActivate() const { return m_collisionGroupIndexToActivate; }

  /// Increases the skin width above the authored value on the parts associated with this limb. They
  /// will get reset after the physics update.
  void applySkinWidthIncrease(float skinWidthIncrease);

  //--------------------------------------------------------------------------------------------------------------------

  // API's relating to procedural swivel/guide pose config
  //

  /// Returns true if a left arm or leg
  bool isLeftLimb() const override;
  /// Returns true if a right arm or leg
  bool isRightLimb() const override;

  /// Returns 1.0 for left arm or leg -1.0 for right and zero otherwise
  // Notes:
  // Swivel sense (determines which way round a limb swivels away from neutral pose, given
  // a certain swivel value in [-1, 1], left and right limbs have opposite swivel sense so
  // that the same swivel value applied for e.g. to both left and right arms will either
  // swivel both elbows in or both elbows out).
  // Heads and Spines don't need "swivel" so swivel-sense is set to 0
  // Arms/Legs ("left-/right-ness" determines +/-ve swivel, which is here
  // determined by left/rightness of limb end wrt it's root in the "default pose")
  // The arm/leg calc depends on a suitable default pose, in particular, one which has the
  // end effectors of "right" limbs to right of root. Also depends on the convention of spine
  // end and roots being setup with z pointing to right.
  float getSwivelSense() const;

  // Swivel scale multipliers appear in the guide pose calculation and potentially provide a means
  // to restrict the effective range of motion (not currently exposed to the user).
  float getPositiveSwivelScale() const { return m_positiveSwivelScale; }
  void setPositiveSwivelScale(float f) { m_positiveSwivelScale = f; }
  float getNegativeSwivelScale() const { return m_negativeSwivelScale; }
  void setNegativeSwivelScale(float f) { m_negativeSwivelScale = f; }

  void setLeafLimitScale(float scale) { m_leafLimitScale = scale; }

  // Returns the sum of the twist in each joint in the limb. The twist of each joint is measured as the rotation between
  // the joint frames about the vector from the previous to the current joint and the vector from the current to the
  // next joint.
  float calculateLimbTwist(DebugInterface* pDebugDrawInst) const;

  // Set the max IK iterations used by default (usually 1).
  void setIncrementalIKIterations(const uint32_t iterationCount) { m_incrementalIKIterations = iterationCount; }

  // Set the number of IK iterations to use when incremental IK is disabled.
  void setNonIncrementalIKIterations(const uint32_t iterations) { m_nonIncrementalIKIterations = iterations; }

  //--------------------------------------------------------------------------------------------------------------------
  // Default Pose

private:
//----------------------------------------------------------------------------------------------------------------------
  /// Writes procedurally generated guide pose into the IK.
  void calculateGuidePose(DebugInterface* pDebugDrawInst);

  /// Blends poses according to swivel amount.
  /// Specified result is fully neg for -1, fully pos for +1 or somewhere in between.
  void blendPoses(float swivelAmount, const Quat* neg, const Quat* zero, const Quat* pos, Quat* result) const;

  // Advanced IK helper
  void calculateIKSubstepTarget(
    Vector3& targetPos, Quat& targetQuat, Vector3& targetNormal,
    const Vector3& localNormal, const Quat& rootQuat, const Vector3& rootPos,
    const Quat* currentJointQuats, float subStep, DebugInterface* pDebugDrawInst);

  // aux for COM state data update
  void updateCentreOfMassState();
  // update the isInContact flag.
  void updateContactState();

  /// Auxiliary function to simplify setting of bits in the flag masks
  static void setFlagBit(uint32_t& mask, uint32_t bit, bool val)
  {
    if (val) mask |= (1u << bit);
    else mask &= ~(1u << bit);
  };

  void debugDraw(float timeDelta, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------

  /// World space transform of the root locator
  Matrix34 m_rootTransform;
  /// World space transform of the end locator
  Matrix34 m_endTransform;

  // limb's dynamic state:
  Vector3 m_COMPosition, m_COMVelocity, m_COMAngularVelocity;

  LimbControlAmounts m_controlAmounts;
  float m_stiffnessFraction;

  // grab constraint
  EndConstraint m_endConstraint;
  friend class EndConstraint;

  /// Flag to say if the limb owns it's root (eg. the spine) or not (eg. it's a leg, head, arm, etc)
  bool m_isRootLimb;

  /// Flag indicating that the end part friction scale should be reset in post physics update
  bool m_shouldResetEndFrictionScale;

  /// The mass of the limb (excluding root part if !m_isRootLimb) - calculated at creation time
  float m_mass;

  //--------------------------------------------------------------------------------------------------------------------

  LimbDef* m_definition;
  Body* m_body;
  Rig* m_physicsRig;
  LimbIK m_limbIK;

  // Joint angles from physics and for physics used in substepping or for initialising the IK when
  // behaviour control is resumed.
  uint32_t   m_numJointsInChain;
  Quat* m_physicsJointQuats; ///< Used for IK sub stepping and initialising from physics
  Quat* m_targetPhysicsJointQuats; ///< The final target angles that get passed to physics
  Quat* m_IKJointQuats; ///< The joints coming out of IK (which may be modified due to IK substep)

  // procedural guide pose swivel
  Quat* m_guidePose;    ///< The swivel-amount blend between zero and appropriate extreme
  float m_lastSwivelAmount;  ///< Cache the last swivel amount so we can avoid calculating the guide pose when possible

  // Temporary class data: procedural guide pose setup vars
  //
  /// m_swivelSense defines which way is positive or negative to cope with mirrored joints
  float m_swivelSense;
  /// Swivel "limits" in [0, 1] specifying extent of maximum swivel available in each dir/sense
  float m_positiveSwivelScale;
  float m_negativeSwivelScale;

  bool m_isRootExternallySupported; ///< root part under external keyframe control (SK or HK, but not AA etc)
  bool m_isEndExternallySupported;  ///< end part under external keyframe control (SK or HK, but not AA etc)
  bool m_isOutputEnabledOnAnyJoint; ///< True if at least one joint in this limb is under behaviour control
  bool m_isInContact;               ///< True if at least one physics part is in contact with a physics object.

  // flag masks indexed by the LimbInterface::DebugDrawId / FeatureId enums
  uint32_t m_debugDrawFlags;
  uint32_t m_featureFlags;

  //--------------------------------------------------------------------------------------------------------------------

  // effector control object, corresponding class members and "override flags"
  EffectorControlParams m_ECP;
  EffectorControlParams m_ECPOverride;

  // value of m_strength in previous frame signals when behaviour control is about to be resumed
  float m_strengthPrev;

  // some per joint force and damping properties
  float* m_forceMultiplier;

  float m_externalCompliance;

  float m_endFrictionScale;

  int m_collisionGroupIndexToActivate;

  uint32_t m_incrementalIKIterations;      // The number of IK iterations used when incremental IK is enabled.
  uint32_t m_nonIncrementalIKIterations;   // The number of IK iterations used when incremental IK is disabled.

  LimbIK::SolverErrorData m_IKSolveData;

  float m_leafLimitScale; // foot/hand limit scale
};

//----------------------------------------------------------------------------------------------------------------------
// Simple inline functions
//----------------------------------------------------------------------------------------------------------------------

//----------------------------------------------------------------------------------------------------------------------
inline char* Limb::getName() const
{
  return m_definition->m_name;
}

//----------------------------------------------------------------------------------------------------------------------
inline uint32_t Limb::getNumPartsInChain() const
{
  return m_definition->m_numPartsInChain;
}

//----------------------------------------------------------------------------------------------------------------------
inline uint32_t Limb::getTotalNumParts() const
{
  return m_definition->m_totalNumParts;
}

//----------------------------------------------------------------------------------------------------------------------
inline uint32_t Limb::getEndIndex() const
{
  return m_definition->m_endIndex;
}

//----------------------------------------------------------------------------------------------------------------------
inline uint32_t Limb::getRootIndex() const
{
  return m_definition->m_rootIndex;
}

//----------------------------------------------------------------------------------------------------------------------
inline uint32_t Limb::getBaseIndex() const
{
  return m_definition->m_baseIndex;
}

//----------------------------------------------------------------------------------------------------------------------
inline uint32_t Limb::getMidIndex() const
{
  return m_definition->m_midIndex > 0 ? m_definition->m_midIndex : PART_INDEX_UNSPECIFIED;
}

//----------------------------------------------------------------------------------------------------------------------
inline uint32_t Limb::getNumPartsBeforeBase() const
{
  return m_definition->m_numPartsBeforeBase;
}

//----------------------------------------------------------------------------------------------------------------------
inline int Limb::getPhysicsRigPartIndex(int limbPartIndex) const
{
  return m_definition->getPhysicsRigPartIndex(limbPartIndex);
}

//----------------------------------------------------------------------------------------------------------------------
inline uint32_t Limb::getNumJointsInChain() const
{
  return m_definition->m_numJointsInChain;
}

//----------------------------------------------------------------------------------------------------------------------
inline int Limb::getPhysicsRigJointIndex(int limbJointIndex) const
{
  return m_definition->getPhysicsRigJointIndex(limbJointIndex);
}

//----------------------------------------------------------------------------------------------------------------------
inline RigPart* Limb::getPart(int limbPartIndex)
{
  return m_physicsRig->getPart(getPhysicsRigPartIndex(limbPartIndex));
}

//----------------------------------------------------------------------------------------------------------------------
inline const RigPart* Limb::getPart(int limbPartIndex) const
{
  return m_physicsRig->getPart(getPhysicsRigPartIndex(limbPartIndex));
}

//----------------------------------------------------------------------------------------------------------------------
inline RigJoint* Limb::getJoint(int limbJointIndex)
{
  return m_physicsRig->getJoint(getPhysicsRigJointIndex(limbJointIndex));
}

} // namespace eph
