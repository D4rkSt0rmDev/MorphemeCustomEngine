#pragma once

// PhysX 3.4 implementation of the rig abstraction declared in rig/Rig.h.
//
// RigPhysXDef   - topology + authored properties of the default humanoid rig
//                 (19 parts / 18 six-dof joints).
// RigPhysX      - a built instance: one rigid dynamic actor per part, one D6
//                 constraint per joint (linear axes locked, twist/swing
//                 limited, SLERP acceleration drive).
// RigPartPhysX  - wraps a single rigid dynamic actor.
// RigJointPhysX - wraps a single D6 constraint, its authored joint definition
//                 and its live (modifiable) limits.
//
// Only PhysX types appear as opaque pointers in this header; the .cpp does
// all the work through rig/PhysXConversions.h.

#include <cstdint>
#include <vector>

#include "epinephrine/rig/Rig.h"

namespace physx
{
class PxPhysics;
class PxScene;
class PxMaterial;
class PxRigidDynamic;
class PxD6Joint;
}

namespace eph
{

class RigPhysX;

//----------------------------------------------------------------------------------------------------------------------
// Definition of the default humanoid physics rig: part table (names, parent
// indices, bind poses, shapes, masses, friction) plus one six-dof joint
// definition per non-root part (frames + authored hard limits).
class RigPhysXDef : public RigDef
{
public:

  // Collision shape of a part: a single box, capsule or sphere, offset from
  // the part frame so the volume spans from this joint towards the child
  // joint instead of overlapping the neighbouring parts.
  struct PartShape
  {
    enum Type
    {
      kBox,     // dimensions = half extents (x, y, z)
      kCapsule, // dimensions = (radius, half height, -); capsule lies along local X
      kSphere   // dimensions = (radius, -, -)
    };

    Type     type = kBox;
    Vector3  dimensions = Vector3(Vector3::InitZero);
    Matrix34 localPose = Matrix34(Matrix34::kIdentity); // relative to the part frame
    // False only for secondary shape elements (PartDef::extraShapes) that the asset authors
    // heavily overlapping their neighbours (AnimMan spine_03's upper-chest capsule): they
    // still collide with the environment, but not with the rig's own parts, so they don't
    // disturb the tuned dynamics - matching what such garnish capsules do via UE's own
    // per-asset collision matrix.
    bool     collideWithRigParts = true;
  };

  struct PartDef
  {
    const char* name = "";
    int32_t     parentIndex = -1;                                 // -1 for the root
    Matrix34    localBindPose = Matrix34(Matrix34::kIdentity);    // relative to the parent part
    PartShape   shape;
    // Additional collision shapes attached to the same actor (e.g. bodies whose PhysicsAsset
    // authors more than one shape element - AnimMan's spine_03 has a second, upper-chest
    // capsule). Empty for the common single-shape part; RigPhysX::build attaches them with the
    // same material/filter setup as the primary shape.
    std::vector<PartShape> extraShapes;
    float       mass = 1.0f;
    float       staticFriction = 0.9f;
    float       dynamicFriction = 0.85f;
    float       restitution = 0.05f;
    // Per-body solver properties (RigPhysX.cpp's kLinearDamping/kAngularDamping defaults keep
    // the hand-authored rig's behaviour; data-driven rigs can override them, e.g. from a
    // PhysicsAsset .t3d - see AnimManRig.h).
    float       linearDamping = 0.1f;
    float       angularDamping = 0.2f;
    bool        useCCD = false;
  };

  /// Builds the default humanoid definition.
  RigPhysXDef();

  // RigDef interface.
  uint32_t    getNumParts() const override { return (uint32_t)m_parts.size(); }
  uint32_t    getNumJoints() const override { return (uint32_t)m_joints.size(); }
  int32_t     getRootPartIndex() const override { return m_rootPartIndex; }
  const char* getPartName(uint32_t index) const override;
  int32_t     getJointIndex(int32_t partIndex1, int32_t partIndex2) const override;
  const SixDOFJointDef& getJointDef(uint32_t index) const override;
  Matrix34    getBindPoseTM(uint32_t partIndex) const override;
  Vector3     getBindPoseDimensions() const override { return m_bindPoseDimensions; }

  /// Extra per-part data used by RigPhysX::build (not part of the RigDef interface).
  const PartDef& getPartDef(uint32_t index) const { return m_parts[index]; }

  // Strength -> torque conversion radii used by RigPhysX::build for every joint drive:
  // torque = strength * combinedMass * radius^2 (the equivalence morpheme's gravity
  // compensation uses for its torque clamp). The defaults (spring 0.4 / damping 0.2) are what
  // the default rig's balance was tuned with; rigs with different proportions/mass
  // distribution (e.g. AnimMan, tuned to 0.5 for the spring) can override them. The
  // CE_DRV_RADIUS_K / CE_DRV_RADIUS_D env vars still take precedence over these.
  float driveSpringRadius = 0.4f;
  float driveDampingRadius = 0.2f;

protected:

  void addPart(
    const char*    name,
    int32_t        parentIndex,
    const Vector3& localPos,
    PartShape::Type shapeType,
    const Vector3& shapeDimensions,
    const Vector3& shapeLocalPos,
    const Quat&    shapeLocalRot,
    float          mass,
    float          twistLimitLow,
    float          twistLimitHigh,
    float          swing1Limit,
    float          swing2Limit);

  /// Fills the root-relative bind pose table and the bind pose dimensions.
  void computeBindPoseData();

  std::vector<PartDef>        m_parts;
  std::vector<SixDOFJointDef> m_joints;        // joint j connects part j+1 to its parent
  std::vector<Matrix34>       m_bindPoseTMs;   // part transform relative to the root part in bind pose
  Vector3                     m_bindPoseDimensions = Vector3(Vector3::InitZero);
  int32_t                     m_rootPartIndex = 0;
};

//----------------------------------------------------------------------------------------------------------------------
// A rig part: wraps one rigid dynamic actor.
class RigPartPhysX : public RigPart
{
public:

  RigPartPhysX();

  // RigPart interface.
  Vector3  getPosition() const override;
  Quat     getQuaternion() const override;
  Matrix34 getTransform() const override;

  Vector3  getVel() const override;
  void     setVel(const Vector3& v) override;
  Vector3  getAngVel() const override;
  void     setAngVel(const Vector3& r) override;
  Vector3  getVelocityAtPoint(const Vector3& point) const override;

  Vector3  getLinearMomentum() const override;
  Vector3  getAngularMomentum() const override;
  float    getMass() const override;

  Matrix34 getGlobalInertiaTensor() const override;
  Vector3  getMassSpaceInertiaTensor() const override;

  Vector3  getCOMPosition() const override;
  Matrix34 getCOMOffsetLocal() const override;

  void     makeKinematic(bool kinematic, float massMultiplier, bool enableConstraint) override;
  bool     isKinematic() const override { return m_isKinematic; }

  void     enableCollision(bool enable) override;
  bool     getCollisionEnabled() const override;

  void     addVelocityChange(const Vector3& velChange, const Vector3& worldPos, float angularMultiplier = 1.0f) override;
  void     addImpulse(const Vector3& impulse) override;
  void     addTorqueImpulse(const Vector3& torqueImpulse) override;
  void     addTorque(const Vector3& torque) override;
  void     addForce(const Vector3& force) override;
  void     addLinearVelocityChange(const Vector3& velChange) override;
  void     addAngularAcceleration(const Vector3& angularAcceleration) override;

  physx::PxRigidDynamic* getActor() const { return m_actor; }

protected:

  friend class RigPhysX;

  physx::PxRigidDynamic* m_actor = nullptr;
  physx::PxPhysics*      m_physics = nullptr;   // needed to create the optional pin constraint
  physx::PxD6Joint*      m_pinJoint = nullptr;  // locked constraint to the world (kinematic + enableConstraint)
  float                  m_realMass = 1.0f;     // authored mass; getMass reports it even while kinematic
  bool                   m_isKinematic = false;
};

//----------------------------------------------------------------------------------------------------------------------
// A rig joint: wraps one D6 constraint plus a copy of its authored definition
// and the live modifiable limits.
//
// Drive model: a base SLERP acceleration drive (stiffness, damping) configured
// with setBaseDrive, scaled at runtime by the strength/damping multipliers of
// the RigJoint interface. The drive goal orientation set through
// setTargetOrientation is the rotation that takes the child joint frame to
// the parent joint frame - exactly the space the D6 drive goal is expressed
// in, so it is written to the constraint unmodified.
class RigJointPhysX : public RigJoint
{
public:

  RigJointPhysX();

  // RigJoint interface.
  void  setStrength(float strength) override;
  float getStrength() const override { return m_strength; }

  void  setDamping(float damping) override;
  float getDamping() const override { return m_damping; }

  Quat  getTargetOrientation() override { return m_targetOrientation; }
  void  setTargetOrientation(const Quat& orientation) override;

  void  clampToLimits(Quat& orientation, float limitFrac, const Quat* origQ) const override;
  void  expandLimits(const Quat& orientation) override;
  void  scaleLimits(float scaleFactor) override;
  void  resetLimits() override;
  void  writeLimits() override;
  void  enableLimit(bool enable) override;

  SixDOFJointModifiableLimits& getModifiableLimits() override { return m_limits; }
  const SixDOFJointModifiableLimits& getModifiableLimits() const override { return m_limits; }

  /// Base SLERP acceleration drive (stiffness, damping); the strength/damping
  /// multipliers scale these values.
  void  setBaseDrive(float stiffness, float damping);
  float getBaseStiffness() const { return m_baseStiffness; }
  float getBaseDamping() const { return m_baseDamping; }

  /// Torque per unit of (strength * angle error) and per unit of (damping * angle rate),
  /// see applyDrive.
  void  setDriveTorqueScale(float springScale, float dampingScale)
  {
    m_driveSpringTorqueScale = springScale;
    m_driveDampingTorqueScale = dampingScale;
    applyDrive();
  }
  float getDriveSpringTorqueScale() const { return m_driveSpringTorqueScale; }
  float getDriveDampingTorqueScale() const { return m_driveDampingTorqueScale; }

  physx::PxD6Joint* getJoint() const { return m_joint; }

protected:

  /// Writes the current effective drive (base * multipliers) to the constraint.
  void applyDrive();

  friend class RigPhysX;

  physx::PxD6Joint*            m_joint = nullptr;
  SixDOFJointDef               m_def;                                  // authored frames + limits (copy)
  SixDOFJointModifiableLimits  m_limits;                               // live limits
  float                        m_swingLimitContactDistance = 0.0f;
  float                        m_twistLimitContactDistance = 0.0f;
  Quat                         m_targetOrientation = Quat(Quat::kIdentity);
  bool                         m_targetSet = false;
  float                        m_baseStiffness = 1.0f;                     // base = 1: strength is absolute (framework semantics)
  float                        m_baseDamping = 1.0f;                       // base = 1: damping is absolute
  float                        m_strength = 1.0f;                        // multiplier over the base stiffness
  float                        m_damping = 1.0f;                         // multiplier over the base damping
  float                        m_driveSpringTorqueScale = 1.0f;          // Nm per (strength * rad), set at build
  float                        m_driveDampingTorqueScale = 1.0f;         // Nm per (damping * rad/s), set at build
  bool                         m_limitEnabled = true;
};

//----------------------------------------------------------------------------------------------------------------------
// A rig instance: parts + joints built from a RigPhysXDef. Owns the actors,
// constraints and materials it creates; the physics SDK objects and the
// scene are borrowed.
class RigPhysX : public Rig
{
public:

  RigPhysX();
  ~RigPhysX();

  /// Creates the actors and D6 constraints and adds them to the scene.
  /// The def must outlive the rig (it is referenced, not copied).
  bool build(physx::PxPhysics* physics, physx::PxScene* scene, const RigPhysXDef& def);

  // Rig interface.
  uint32_t getNumParts() const override { return (uint32_t)m_parts.size(); }
  RigPart* getPart(uint32_t index) override { return m_parts[index]; }
  const RigPart* getPart(uint32_t index) const override { return m_parts[index]; }

  uint32_t getNumJoints() const override { return (uint32_t)m_joints.size(); }
  RigJoint* getJoint(uint32_t index) override { return m_joints[index]; }
  const RigJoint* getJoint(uint32_t index) const override { return m_joints[index]; }

  const RigDef* getRigDef() const override { return m_def; }

  int32_t  getJointIndex(int32_t partIndex1, int32_t partIndex2) const override;
  int32_t  getRootPartIndex() const override { return m_rootPartIndex; }
  Matrix34 getRootPartTransform() const override;

  Quat     getJointQuat(uint32_t jointIndex) override;

  float    calculateMass() const override;
  Matrix34 calculateGlobalInertiaTensor() const override;
  Vector3  calculateCentreOfMass() const override;
  Vector3  calculateCentreOfMassVelocity() const override;

  void     restoreAllJointDrivesToDefault() override;

  void     scaleFrictionOnPart(const int32_t partIndex, const float frictionScale) override;
  void     setSkinWidthIncrease(uint32_t partIndex, float skinWidthIncrease) override;

  /// Frame time used by RigPartPhysX::addAngularAcceleration; defaults to 1/60 s.
  void  setFrameDt(float dt) { m_frameDt = dt; }
  float getFrameDt() const { return m_frameDt; }

  RigPartPhysX*  getPartPhysX(uint32_t index) { return m_parts[index]; }
  RigJointPhysX* getJointPhysX(uint32_t index) { return m_joints[index]; }

protected:

  std::vector<RigPartPhysX*>       m_parts;
  std::vector<RigJointPhysX*>      m_joints;
  const RigPhysXDef*               m_def = nullptr;      // borrowed
  physx::PxPhysics*                m_physics = nullptr;  // borrowed
  physx::PxScene*                  m_scene = nullptr;    // borrowed
  std::vector<physx::PxMaterial*>  m_materials;          // owned: one per part, for per-part friction scaling
  std::vector<float>               m_authoredContactOffsets; // per part, for setSkinWidthIncrease
  int32_t                          m_rootPartIndex = -1;
  float                            m_frameDt = 1.0f / 60.0f;
};

} // namespace eph
