#pragma once

// Minimal interface needed to control (drive + IK) limbs: target and control
// parameters set by behaviours each frame, plus read access to the limb's
// solver, body, rig, parts and joints.

#include <cstdint>

#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Matrix34.h"

#include "epinephrine/rig/Rig.h"

#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/LimbIK.h"
#include "epinephrine/core/SharedEnums.h"

namespace eph
{

const uint32_t PART_INDEX_UNSPECIFIED = 0xFFFFFFFF;

class Body;
class Limb;
class LimbDef;
struct ReachLimit;
class EndConstraint;
struct RigPartUserData;

//----------------------------------------------------------------------------------------------------------------------
/// Limb controller: provides minimal interface needed to control (drive + IK) limbs
//----------------------------------------------------------------------------------------------------------------------
class LimbInterface
{
public:

  virtual ~LimbInterface() {}

  //--------------------------------------------------------------------------------------------------------------------
  /// Bundles data set by behaviours
  //--------------------------------------------------------------------------------------------------------------------
  struct EffectorControlParams
  {
    // target and weightings
    Vector3 targetPos;
    Vector3 targetNormal;
    Vector3 localNormal;
    Quat targetOrient;
    Vector3 targetVelocity;
    Vector3 targetAngularVelocity;

    Vector3 rootTargetPos;
    Quat rootTargetOrient;
    Vector3 rootVelocity;
    Vector3 rootAngularVelocity;

    float targetPositionWeight;
    float targetNormalWeight;
    float targetOrientationWeight;
    float rootTargetPositionWeight;
    float rootTargetOrientationWeight;

    // control
    float strength;
    float damping;
    float driveCompensation;
    float externalComplianceScale;
    float implicitStiffness;
    float maxDriveVelocityOffset;

    // IK substepping used to bias the path towards straight lines
    float ikSubStep;
    float ikSwivelWeight;
    // Used to limit control to the root end of the limb
    float strengthReductionTowardsEnd;
    bool  useIncrementalIK;

    // Limb::initialise friendly data zeroing
    void initData();
  };

  /// Specifies parameters that can be accessed through get/setDebugDrawFlag(id)
  enum DebugDrawId
  {
    kDrawEnabled,
    kDrawHamstrings,
    kDrawLimbState,
    kDrawIKSubStepping,
    kDrawLimits,
    kDrawDials,
    kDrawSoftLimits,
    kDrawGuidePoseExtremes,
    kDrawGuidePoseRange,
    kDrawEndConstraint,
    kDrawEndConstraintForces,
    kNumDebugDrawFlags
  };

  /// Specifies parameters that can be accessed through get/setFeatureFlag(id)
  enum FeatureId
  {
    kFeatureDriveCompensation,
    kFeatureAutoGuidePose,
    kFeatureAutoGuidePoseBoneSwivel,
    kFeatureAutoGuidePoseBoneReverseSwivel,
    kFeatureAutoGuidePoseReachSwivel,
    kFeatureHamstrings,
    kNumFeatureFlags
  };

public:
  /// return the name of the limb
  virtual char* getName() const = 0;

  // Access to ik solver, body, rig, parts/joints etc
  //
  /// Returns the limb's ik solver
  virtual LimbIK& getIK() = 0;
  virtual const LimbIK& getIK() const = 0;
  /// Returns a pointer to the body this limb is part of
  virtual Body* getBody() const = 0;
  /// Returns a pointer to the physics rig this limb is part of
  virtual Rig* getPhysicsRig() const = 0;
  /// Returns a pointer to the definition of this limb
  virtual LimbDef* getDefinition() const = 0;

  /// Returns the number of parts in the limb's IK chain
  virtual uint32_t getNumPartsInChain() const = 0;
  /// Returns the number of parts in the limb, the sum of chain parts and parts beyond the end effector
  virtual uint32_t getTotalNumParts() const = 0;
  /// Returns the number of joints in the IK chain
  virtual uint32_t getNumJointsInChain() const = 0;
  /// index into the physics rig list of parts
  virtual uint32_t getRootIndex() const = 0;
  /// index into the physics rig list of parts
  virtual uint32_t getEndIndex() const = 0;
  /// index into the physics rig list of parts
  virtual uint32_t getBaseIndex() const = 0;
  /// returns an physics rig part index if set in the limb definition, or PART_INDEX_UNSPECIFIED otherwise
  virtual uint32_t getMidIndex() const = 0;
  virtual uint32_t getNumPartsBeforeBase() const = 0;
  /// Returns the physics rig index given the limb index
  virtual int getPhysicsRigPartIndex(int limbPartIndex) const = 0;
  /// Returns the physics rig index given the limb index
  virtual int getPhysicsRigJointIndex(int limbJointIndex) const = 0;
  /// Returns a pointer to the indexed part
  virtual RigPart* getPart(int limbPartIndex) = 0;
  /// Returns a pointer to the indexed part
  virtual const RigPart* getPart(int limbPartIndex) const = 0;
  /// Returns a pointer to the indexed joint
  virtual RigJoint* getJoint(int physRigJointIndex) = 0;

  /// The spine is the root limb in that it contains the root parts of all other limbs
  virtual bool getIsRootLimb() const = 0;
  virtual LimbTypeEnum::Type getType() const = 0;

  // Accessors to COM state data
  //
  /// Access to limb COM position
  virtual const Vector3&  getCentreOfMass()        const = 0;
  /// Access to limb COM velocity
  virtual const Vector3&  getCOMVelocity()         const = 0;
  /// Access to limb COM angular velocity
  virtual const Vector3&  getCOMAngularVelocity()  const = 0;
  /// Access to total mass of the limb
  virtual float           getMass()                const = 0;

  /// Copies the guide-pose joint angles from the IK into an array of twist/swing
  /// caller must ensure that angles is large enough
  virtual void getLatestJointAngles(Vector3* angles) const = 0;
  virtual void setLatestJointAngles(const Vector3* angles) = 0;
  /// Quat replacement for getLatestJointAngles()
  virtual void getLatestJointQuats(Quat* quats) const = 0;
  /// Quat replacement for setLatestJointAngles()
  virtual void setLatestJointQuats(const Quat* quats) = 0;

  /// Returns true if a left arm or leg
  virtual bool isLeftLimb() const = 0;
  /// Returns true if a right arm or leg
  virtual bool isRightLimb() const = 0;

  // Access to flags indexed by constants defined in enum above
  virtual bool getDebugDrawFlag(DebugDrawId id) const = 0;
  virtual void setDebugDrawFlag(DebugDrawId id, bool flag) = 0;
  virtual bool getFeatureFlag(FeatureId id) const = 0;
  virtual void setFeatureFlag(FeatureId id, bool flag) = 0;

  virtual void setDebugControlAmounts(const LimbControlAmounts& limbControlAmounts, float stiffnessFraction) = 0;
  virtual const LimbControlAmounts& getDebugControlAmounts(float& stiffnessFraction) const = 0;
};

} // namespace eph
