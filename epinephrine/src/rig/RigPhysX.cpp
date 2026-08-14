// PhysX 3.4 implementation of the rig abstraction (rig/RigPhysX.h).
//
// Construction mirrors the engine's existing hand-tuned humanoid ragdoll:
// one rigid dynamic actor per part connected with D6 constraints whose linear
// axes are locked and whose twist/swing axes are limited to anatomical
// ranges; constraint projection keeps the chains together under strong
// drives; extra solver iterations and a depenetration velocity cap keep the
// rig stable.

#include "epinephrine/rig/RigPhysX.h"

#include "epinephrine/rig/PhysXConversions.h"

#include "PxPhysicsAPI.h"

namespace eph
{

namespace
{

// A swing range of zero (or nearly zero) makes the constraint solver jitter,
// so written limits are clamped to a small non-zero minimum.
const float kMinSwingLimit = degreesToRadians(3.0f);

// Padding around the hard limits at which they start to act.
const float kLimitContactDistance = 0.02f;

// Solver tuning shared by all parts. Per-part damping lives in RigPhysXDef::PartDef (its
// defaults match the values that used to be hardcoded here: linear 0.1, angular 0.2).
const uint32_t kSolverPositionIterations = 16;
const uint32_t kSolverVelocityIterations = 8;
const float kMaxDepenetrationVelocity = 3.0f;

// Constraint projection tuning (snaps the child part back if the solver lets
// a joint drift apart under load).
const float kProjectionLinearTolerance = 0.02f;
const float kProjectionAngularTolerance = PI_OVER_TWO;

//----------------------------------------------------------------------------------------------------------------------
// Parallel-axis-theorem correction for an inertia tensor of the given mass
// whose reference point is displaced by offset.
Matrix34 inertiaOffsetCorrection(float mass, const Vector3& offset)
{
  const float offsetSq = offset.magnitudeSquared();

  Matrix34 result;
  result.r[0] = Vector3(offsetSq - offset.x * offset.x, -offset.x * offset.y, -offset.x * offset.z);
  result.r[1] = Vector3(-offset.y * offset.x, offsetSq - offset.y * offset.y, -offset.y * offset.z);
  result.r[2] = Vector3(-offset.z * offset.x, -offset.z * offset.y, offsetSq - offset.z * offset.z);
  result.r[3].setToZero();

  result.scale3x3(mass);
  return result;
}

} // anonymous namespace

//----------------------------------------------------------------------------------------------------------------------
// RigPhysXDef
//----------------------------------------------------------------------------------------------------------------------

void RigPhysXDef::addPart(
  const char*     name,
  int32_t         parentIndex,
  const Vector3&  localPos,
  PartShape::Type shapeType,
  const Vector3&  shapeDimensions,
  const Vector3&  shapeLocalPos,
  const Quat&     shapeLocalRot,
  float           mass,
  float           twistLimitLow,
  float           twistLimitHigh,
  float           swing1Limit,
  float           swing2Limit)
{
  PartDef part;
  part.name = name;
  part.parentIndex = parentIndex;
  part.localBindPose = Matrix34(Quat(Quat::kIdentity), localPos);
  part.shape.type = shapeType;
  part.shape.dimensions = shapeDimensions;
  part.shape.localPose = Matrix34(shapeLocalRot, shapeLocalPos);
  part.mass = mass;
  m_parts.push_back(part);

  if (parentIndex >= 0)
  {
    // The joint frame on the parent part sits at the child part's bind-pose
    // origin; the joint frame on the child part is the child part frame
    // itself. All bind rotations are the identity in this rig.
    SixDOFJointDef jointDef;
    jointDef.m_parentPartIndex = parentIndex;
    jointDef.m_childPartIndex = (int32_t)m_parts.size() - 1;
    jointDef.m_parentPartFrame = part.localBindPose;
    jointDef.m_childPartFrame = Matrix34(Matrix34::kIdentity);
    jointDef.limits().setTwistLimit(twistLimitLow, twistLimitHigh, kLimitContactDistance);
    jointDef.limits().setSwingLimit(swing1Limit, swing2Limit, kLimitContactDistance);
    m_joints.push_back(jointDef);
  }
}

//----------------------------------------------------------------------------------------------------------------------
RigPhysXDef::RigPhysXDef()
{
  // Hierarchy: Hips -> Spine chain -> Head, Arms (with clavicles), Legs.
  //
  // Proportions follow a ~1.7 m human: legs 0.84 m (thigh 0.42 + shin 0.42),
  // arm 0.54 m (upper 0.28 + forearm 0.26), chest wider than the waist. Each
  // part's frame origin sits at its joint pivot, so every shape is offset to
  // span from that pivot towards the child joint. Shape sizes are chosen so
  // the volumes do not overlap at the joints.
  //
  // Anatomical angular limits. For arm parts (built along +/-X) twist is the
  // rotation along the limb; for leg parts (built along -Y) twist (X) is the
  // forward/back swing, which lets knees/hips use asymmetric ranges. Swing1
  // is the limit angle about the joint Y axis, swing2 about the Z axis.

  const Quat identityQ(Quat::kIdentity);
  // Capsules lie along local X; leg parts extend along -Y, so their capsules
  // take a 90-degree rotation about Z to stand vertically.
  const Quat legCapsuleRot(Vector3ZAxis(), PI_OVER_TWO);

  addPart("Hips", -1,
          Vector3(0.0f, 0.945f, 0.0f),
          PartShape::kBox, Vector3(0.13f, 0.08f, 0.09f),
          Vector3(0.0f, 0.0f, 0.0f), identityQ,
          12.0f,
          0.0f, 0.0f, 0.0f, 0.0f);

  addPart("Spine", 0,
          Vector3(0.0f, 0.10f, 0.0f),
          PartShape::kBox, Vector3(0.11f, 0.06f, 0.08f),
          Vector3(0.0f, 0.06f, 0.0f), identityQ,
          6.0f,
          -0.30f, 0.30f, 0.30f, 0.30f);

  addPart("Spine1", 1,
          Vector3(0.0f, 0.12f, 0.0f),
          PartShape::kBox, Vector3(0.115f, 0.06f, 0.085f),
          Vector3(0.0f, 0.06f, 0.0f), identityQ,
          6.0f,
          -0.30f, 0.30f, 0.30f, 0.30f);

  addPart("Spine2", 2,
          Vector3(0.0f, 0.12f, 0.0f),
          PartShape::kBox, Vector3(0.13f, 0.07f, 0.09f),
          Vector3(0.0f, 0.07f, 0.0f), identityQ,
          8.0f,
          -0.30f, 0.30f, 0.30f, 0.30f);

  addPart("Head", 3,
          Vector3(0.0f, 0.14f, 0.0f),
          PartShape::kSphere, Vector3(0.105f, 0.0f, 0.0f),
          Vector3(0.0f, 0.10f, 0.0f), identityQ,
          4.5f,
          -0.70f, 0.70f, 0.60f, 0.60f);

  // Arms: built in T-pose along +/-X (clavicle 0.10, upper arm 0.28,
  // forearm 0.26, flat hand boxes).

  addPart("LeftShoulder", 3,
          Vector3(0.12f, 0.10f, 0.0f),
          PartShape::kBox, Vector3(0.05f, 0.035f, 0.035f),
          Vector3(0.05f, 0.0f, 0.0f), identityQ,
          1.5f,
          -0.15f, 0.15f, 0.30f, 0.30f);

  addPart("LeftArm", 5,
          Vector3(0.10f, 0.0f, 0.0f),
          PartShape::kCapsule, Vector3(0.045f, 0.095f, 0.0f),
          Vector3(0.14f, 0.0f, 0.0f), identityQ,
          2.0f,
          -0.90f, 0.90f, 1.50f, 1.50f);

  addPart("LeftForeArm", 6,
          Vector3(0.28f, 0.0f, 0.0f),
          PartShape::kCapsule, Vector3(0.04f, 0.09f, 0.0f),
          Vector3(0.13f, 0.0f, 0.0f), identityQ,
          1.5f,
          -0.50f, 0.50f, 1.90f, 0.15f); // near-hinge about Y

  addPart("LeftHand", 7,
          Vector3(0.26f, 0.0f, 0.0f),
          PartShape::kBox, Vector3(0.05f, 0.015f, 0.04f),
          Vector3(0.05f, 0.0f, 0.0f), identityQ,
          0.6f,
          -0.40f, 0.40f, 0.50f, 0.50f);

  addPart("RightShoulder", 3,
          Vector3(-0.12f, 0.10f, 0.0f),
          PartShape::kBox, Vector3(0.05f, 0.035f, 0.035f),
          Vector3(-0.05f, 0.0f, 0.0f), identityQ,
          1.5f,
          -0.15f, 0.15f, 0.30f, 0.30f);

  addPart("RightArm", 9,
          Vector3(-0.10f, 0.0f, 0.0f),
          PartShape::kCapsule, Vector3(0.045f, 0.095f, 0.0f),
          Vector3(-0.14f, 0.0f, 0.0f), identityQ,
          2.0f,
          -0.90f, 0.90f, 1.50f, 1.50f);

  addPart("RightForeArm", 10,
          Vector3(-0.28f, 0.0f, 0.0f),
          PartShape::kCapsule, Vector3(0.04f, 0.09f, 0.0f),
          Vector3(-0.13f, 0.0f, 0.0f), identityQ,
          1.5f,
          -0.50f, 0.50f, 1.90f, 0.15f);

  addPart("RightHand", 11,
          Vector3(-0.26f, 0.0f, 0.0f),
          PartShape::kBox, Vector3(0.05f, 0.015f, 0.04f),
          Vector3(-0.05f, 0.0f, 0.0f), identityQ,
          0.6f,
          -0.40f, 0.40f, 0.50f, 0.50f);

  // Legs: hip joints at +/-0.09 on the pelvis, thigh and shin 0.42 each,
  // vertical capsules spanning joint to joint, feet pointing forwards (+Z).

  addPart("LeftUpLeg", 0,
          Vector3(0.09f, -0.06f, 0.0f),
          PartShape::kCapsule, Vector3(0.065f, 0.145f, 0.0f),
          Vector3(0.0f, -0.21f, 0.0f), legCapsuleRot,
          7.0f,
          -1.60f, 0.50f, 0.60f, 0.70f); // flexes far forwards, little back

  addPart("LeftLeg", 13,
          Vector3(0.0f, -0.42f, 0.0f),
          PartShape::kCapsule, Vector3(0.05f, 0.16f, 0.0f),
          Vector3(0.0f, -0.21f, 0.0f), legCapsuleRot,
          3.5f,
          -0.05f, 2.20f, 0.15f, 0.10f); // hinge: heel towards the pelvis only

  addPart("LeftFoot", 14,
          Vector3(0.0f, -0.42f, 0.0f),
          PartShape::kBox, Vector3(0.05f, 0.025f, 0.11f),
          Vector3(0.0f, -0.02f, 0.05f), identityQ,
          1.0f,
          -0.60f, 0.60f, 0.30f, 0.30f);

  addPart("RightUpLeg", 0,
          Vector3(-0.09f, -0.06f, 0.0f),
          PartShape::kCapsule, Vector3(0.065f, 0.145f, 0.0f),
          Vector3(0.0f, -0.21f, 0.0f), legCapsuleRot,
          7.0f,
          -1.60f, 0.50f, 0.60f, 0.70f);

  addPart("RightLeg", 16,
          Vector3(0.0f, -0.42f, 0.0f),
          PartShape::kCapsule, Vector3(0.05f, 0.16f, 0.0f),
          Vector3(0.0f, -0.21f, 0.0f), legCapsuleRot,
          3.5f,
          -0.05f, 2.20f, 0.15f, 0.10f);

  addPart("RightFoot", 17,
          Vector3(0.0f, -0.42f, 0.0f),
          PartShape::kBox, Vector3(0.05f, 0.025f, 0.11f),
          Vector3(0.0f, -0.02f, 0.05f), identityQ,
          1.0f,
          -0.60f, 0.60f, 0.30f, 0.30f);

  computeBindPoseData();
}

//----------------------------------------------------------------------------------------------------------------------
void RigPhysXDef::computeBindPoseData()
{
  const uint32_t numParts = (uint32_t)m_parts.size();
  EPH_ASSERT(numParts > 0);
  m_bindPoseTMs.resize(numParts);

  Vector3 aabbMin(Vector3::InitZero);
  Vector3 aabbMax(Vector3::InitZero);

  for (uint32_t i = 0; i < numParts; ++i)
  {
    const PartDef& part = m_parts[i];

    // Root-relative bind pose: apply the local bind pose first, then the
    // parent's root-relative pose.
    if (part.parentIndex >= 0)
      m_bindPoseTMs[i].multiply(part.localBindPose, m_bindPoseTMs[part.parentIndex]);
    else
      m_bindPoseTMs[i] = part.localBindPose;

    // Shape frame in root space.
    const Matrix34 shapeToRoot = part.shape.localPose * m_bindPoseTMs[i];

    // Grow the bind pose AABB by the shape volume.
    Vector3 corners[8];
    uint32_t numCorners = 0;
    float padding = 0.0f;
    switch (part.shape.type)
    {
    case PartShape::kBox:
      for (uint32_t c = 0; c < 8; ++c)
      {
        corners[c].set(
          (c & 1) ? part.shape.dimensions.x : -part.shape.dimensions.x,
          (c & 2) ? part.shape.dimensions.y : -part.shape.dimensions.y,
          (c & 4) ? part.shape.dimensions.z : -part.shape.dimensions.z);
      }
      numCorners = 8;
      break;
    case PartShape::kCapsule:
      // The capsule lies along local X; bound it by its two segment end
      // points padded by the radius.
      corners[0].set(part.shape.dimensions.y, 0.0f, 0.0f);
      corners[1].set(-part.shape.dimensions.y, 0.0f, 0.0f);
      numCorners = 2;
      padding = part.shape.dimensions.x;
      break;
    case PartShape::kSphere:
      corners[0].setToZero();
      numCorners = 1;
      padding = part.shape.dimensions.x;
      break;
    }

    for (uint32_t c = 0; c < numCorners; ++c)
    {
      const Vector3 p = shapeToRoot.getTransformedVector(corners[c]);
      if (i == 0 && c == 0)
      {
        aabbMin.set(p.x - padding, p.y - padding, p.z - padding);
        aabbMax.set(p.x + padding, p.y + padding, p.z + padding);
      }
      else
      {
        aabbMin.x = minimum(aabbMin.x, p.x - padding);
        aabbMin.y = minimum(aabbMin.y, p.y - padding);
        aabbMin.z = minimum(aabbMin.z, p.z - padding);
        aabbMax.x = maximum(aabbMax.x, p.x + padding);
        aabbMax.y = maximum(aabbMax.y, p.y + padding);
        aabbMax.z = maximum(aabbMax.z, p.z + padding);
      }
    }
  }

  m_bindPoseDimensions = aabbMax - aabbMin;
}

//----------------------------------------------------------------------------------------------------------------------
const char* RigPhysXDef::getPartName(uint32_t index) const
{
  EPH_ASSERT(index < m_parts.size());
  return m_parts[index].name;
}

//----------------------------------------------------------------------------------------------------------------------
int32_t RigPhysXDef::getJointIndex(int32_t partIndex1, int32_t partIndex2) const
{
  for (uint32_t i = 0; i < m_joints.size(); ++i)
  {
    const SixDOFJointDef& jointDef = m_joints[i];
    if ((jointDef.m_parentPartIndex == partIndex1 && jointDef.m_childPartIndex == partIndex2) ||
        (jointDef.m_parentPartIndex == partIndex2 && jointDef.m_childPartIndex == partIndex1))
    {
      return (int32_t)i;
    }
  }
  return -1;
}

//----------------------------------------------------------------------------------------------------------------------
const SixDOFJointDef& RigPhysXDef::getJointDef(uint32_t index) const
{
  EPH_ASSERT(index < m_joints.size());
  return m_joints[index];
}

//----------------------------------------------------------------------------------------------------------------------
Matrix34 RigPhysXDef::getBindPoseTM(uint32_t partIndex) const
{
  EPH_ASSERT(partIndex < m_bindPoseTMs.size());
  return m_bindPoseTMs[partIndex];
}

//----------------------------------------------------------------------------------------------------------------------
// RigPartPhysX
//----------------------------------------------------------------------------------------------------------------------

RigPartPhysX::RigPartPhysX()
{
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 RigPartPhysX::getPosition() const
{
  return fromPxVec3(m_actor->getGlobalPose().p);
}

//----------------------------------------------------------------------------------------------------------------------
Quat RigPartPhysX::getQuaternion() const
{
  return fromPxQuat(m_actor->getGlobalPose().q);
}

//----------------------------------------------------------------------------------------------------------------------
Matrix34 RigPartPhysX::getTransform() const
{
  return fromPxTransform(m_actor->getGlobalPose());
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 RigPartPhysX::getVel() const
{
  return fromPxVec3(m_actor->getLinearVelocity());
}

//----------------------------------------------------------------------------------------------------------------------
void RigPartPhysX::setVel(const Vector3& v)
{
  EPH_ASSERT(v.isValid());
  m_actor->setLinearVelocity(toPxVec3(v));
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 RigPartPhysX::getAngVel() const
{
  return fromPxVec3(m_actor->getAngularVelocity());
}

//----------------------------------------------------------------------------------------------------------------------
void RigPartPhysX::setAngVel(const Vector3& r)
{
  EPH_ASSERT(r.isValid());
  m_actor->setAngularVelocity(toPxVec3(r));
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 RigPartPhysX::getVelocityAtPoint(const Vector3& point) const
{
  return fromPxVec3(physx::PxRigidBodyExt::getVelocityAtPos(*m_actor, toPxVec3(point)));
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 RigPartPhysX::getLinearMomentum() const
{
  return getVel() * getMass();
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 RigPartPhysX::getAngularMomentum() const
{
  return getGlobalInertiaTensor().getRotatedVector(getAngVel());
}

//----------------------------------------------------------------------------------------------------------------------
float RigPartPhysX::getMass() const
{
  // Always the authored mass, even while the actor is flagged kinematic.
  return m_realMass;
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 RigPartPhysX::getMassSpaceInertiaTensor() const
{
  return fromPxVec3(m_actor->getMassSpaceInertiaTensor());
}

//----------------------------------------------------------------------------------------------------------------------
Matrix34 RigPartPhysX::getCOMOffsetLocal() const
{
  return fromPxTransform(m_actor->getCMassLocalPose());
}

//----------------------------------------------------------------------------------------------------------------------
Matrix34 RigPartPhysX::getGlobalInertiaTensor() const
{
  // Diagonal mass-space inertia carried into world space through the CoM
  // frame: diag(I) * comOffsetLocal * globalPose. The 3x3 part holds the
  // inertia, the translation holds the (mass-space transformed) CoM offset,
  // matching the interface contract.
  Matrix34 massSpaceInertia(Matrix34::kIdentity);
  massSpaceInertia.scale3x3(getMassSpaceInertiaTensor());
  Matrix34 result = massSpaceInertia * getCOMOffsetLocal() * getTransform();
  return result;
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 RigPartPhysX::getCOMPosition() const
{
  return fromPxVec3(m_actor->getGlobalPose().transform(m_actor->getCMassLocalPose().p));
}

//----------------------------------------------------------------------------------------------------------------------
void RigPartPhysX::makeKinematic(bool kinematic, float massMultiplier, bool enableConstraint)
{
  if (!kinematic)
  {
    // Making a part dynamic always restores the plain dynamic state.
    massMultiplier = 1.0f;
    enableConstraint = false;
  }

  m_isKinematic = kinematic;
  m_actor->setRigidBodyFlag(physx::PxRigidBodyFlag::eKINEMATIC, kinematic);

  // The solver-side mass can be inflated while kinematic (heavier kinematic
  // parts push dynamic ones out of the way more firmly); getMass keeps
  // reporting the authored mass regardless.
  m_actor->setMass(m_realMass * massMultiplier);

  if (enableConstraint && !m_pinJoint)
  {
    // Pin the part to the world with a fully locked constraint.
    m_pinJoint = physx::PxD6JointCreate(
      *m_physics,
      nullptr, physx::PxTransform(physx::PxIdentity),
      m_actor, physx::PxTransform(physx::PxIdentity));
    m_pinJoint->setMotion(physx::PxD6Axis::eX, physx::PxD6Motion::eLOCKED);
    m_pinJoint->setMotion(physx::PxD6Axis::eY, physx::PxD6Motion::eLOCKED);
    m_pinJoint->setMotion(physx::PxD6Axis::eZ, physx::PxD6Motion::eLOCKED);
    m_pinJoint->setMotion(physx::PxD6Axis::eTWIST, physx::PxD6Motion::eLOCKED);
    m_pinJoint->setMotion(physx::PxD6Axis::eSWING1, physx::PxD6Motion::eLOCKED);
    m_pinJoint->setMotion(physx::PxD6Axis::eSWING2, physx::PxD6Motion::eLOCKED);
  }
  else if (!enableConstraint && m_pinJoint)
  {
    m_pinJoint->release();
    m_pinJoint = nullptr;
  }
}

//----------------------------------------------------------------------------------------------------------------------
void RigPartPhysX::enableCollision(bool enable)
{
  physx::PxShape* shapes[8];
  const physx::PxU32 numShapes = m_actor->getShapes(shapes, 8);
  for (physx::PxU32 i = 0; i < numShapes; ++i)
  {
    shapes[i]->setFlag(physx::PxShapeFlag::eSIMULATION_SHAPE, enable);
    shapes[i]->setFlag(physx::PxShapeFlag::eSCENE_QUERY_SHAPE, enable);
  }
}

//----------------------------------------------------------------------------------------------------------------------
bool RigPartPhysX::getCollisionEnabled() const
{
  // Assume all shapes share the same collision status.
  physx::PxShape* shape = nullptr;
  m_actor->getShapes(&shape, 1);
  EPH_ASSERT(shape);
  return shape->getFlags().isSet(physx::PxShapeFlag::eSIMULATION_SHAPE);
}

//----------------------------------------------------------------------------------------------------------------------
void RigPartPhysX::addVelocityChange(const Vector3& velChange, const Vector3& worldPos, float angularMultiplier)
{
  EPH_ASSERT(velChange.isValid());

  // Linear component: the whole requested change goes into the CoM velocity.
  setVel(getVel() + velChange);

  // Angular component: an impulse of mass * velChange applied at worldPos
  // adds angular momentum r x (mass * velChange) about the CoM; converted to
  // an angular velocity change through the inverse global inertia tensor.
  if (angularMultiplier != 0.0f)
  {
    const Vector3 angularMomentum = vCross(worldPos - getCOMPosition(), velChange * getMass());
    Matrix34 invInertia = getGlobalInertiaTensor();
    invInertia.invert3x3();
    setAngVel(getAngVel() + invInertia.getRotatedVector(angularMomentum) * angularMultiplier);
  }
}

//----------------------------------------------------------------------------------------------------------------------
void RigPartPhysX::addImpulse(const Vector3& impulse)
{
  EPH_ASSERT(impulse.isValid());
  setVel(getVel() + impulse / getMass());
}

//----------------------------------------------------------------------------------------------------------------------
void RigPartPhysX::addTorqueImpulse(const Vector3& torqueImpulse)
{
  EPH_ASSERT(torqueImpulse.isValid());
  Matrix34 invInertia = getGlobalInertiaTensor();
  invInertia.invert3x3();
  setAngVel(getAngVel() + invInertia.getRotatedVector(torqueImpulse));
}

//----------------------------------------------------------------------------------------------------------------------
void RigPartPhysX::addTorque(const Vector3& torque)
{
  EPH_ASSERT(torque.isValid());
  m_actor->addTorque(toPxVec3(torque));
}

//----------------------------------------------------------------------------------------------------------------------
void RigPartPhysX::addForce(const Vector3& force)
{
  EPH_ASSERT(force.isValid());
  m_actor->addForce(toPxVec3(force));
}

//----------------------------------------------------------------------------------------------------------------------
void RigPartPhysX::addLinearVelocityChange(const Vector3& velChange)
{
  EPH_ASSERT(velChange.isValid());
  setVel(getVel() + velChange);
}

//----------------------------------------------------------------------------------------------------------------------
void RigPartPhysX::addAngularAcceleration(const Vector3& angularAcceleration)
{
  EPH_ASSERT(angularAcceleration.isValid());
  // Integrated over the rig's frame time (RigPhysX::setFrameDt; 1/60 s by
  // default). There is no per-call timestep in the interface, so the rig
  // carries one.
  const float dt = m_rig ? static_cast<RigPhysX*>(m_rig)->getFrameDt() : (1.0f / 60.0f);
  setAngVel(getAngVel() + angularAcceleration * dt);
}

//----------------------------------------------------------------------------------------------------------------------
// RigJointPhysX
//----------------------------------------------------------------------------------------------------------------------

RigJointPhysX::RigJointPhysX()
{
}

//----------------------------------------------------------------------------------------------------------------------
void RigJointPhysX::applyDrive()
{
  if (!m_joint)
    return;
  // Force (torque) drive with no force limit. The framework's strength/damping values carry
  // morpheme's articulation-drive semantics: an angular acceleration per radian of error,
  // where the acceleration is understood against the inertia of the articulated chain the
  // joint supports - NOT against the inertia of the two attached parts (which is what a
  // PhysX D6 acceleration drive would use; on light end parts like the feet that produces
  // torques far too weak to support the body). The conversion to a torque-per-radian spring
  // uses the same equivalence morpheme's gravity compensation uses for its torque clamp:
  //   torque = strength * combinedMass * (0.2 m)^2
  // with combinedMass = mBelow * (mTotal - mBelow) / mTotal; the rig bakes that factor into
  // m_driveTorqueScale at build time.
  physx::PxD6JointDrive drive(
    m_baseStiffness * m_strength * m_driveSpringTorqueScale,
    m_baseDamping * m_damping * m_driveDampingTorqueScale,
    PX_MAX_F32,
    false);
  m_joint->setDrive(physx::PxD6Drive::eSLERP, drive);
}

//----------------------------------------------------------------------------------------------------------------------
void RigJointPhysX::setStrength(float strength)
{
  EPH_ASSERT(strength >= 0.0f);
  m_strength = strength;
  applyDrive();
}

//----------------------------------------------------------------------------------------------------------------------
void RigJointPhysX::setDamping(float damping)
{
  EPH_ASSERT(damping >= 0.0f);
  m_damping = damping;
  applyDrive();
}

//----------------------------------------------------------------------------------------------------------------------
void RigJointPhysX::setBaseDrive(float stiffness, float damping)
{
  EPH_ASSERT(stiffness >= 0.0f && damping >= 0.0f);
  m_baseStiffness = stiffness;
  m_baseDamping = damping;
  applyDrive();
}

//----------------------------------------------------------------------------------------------------------------------
void RigJointPhysX::setTargetOrientation(const Quat& orientation)
{
  EPH_ASSERT(orientation.isValid());
  // The D6 drive goal pose is expressed in the parent (actor0) joint
  // constraint frame, and "orientation" is the rotation that takes the child
  // joint frame (frame 2) to the parent joint frame (frame 1) - the same
  // space - so it is written through unchanged. The goal translation is
  // irrelevant because the linear axes are locked; use zero.
  //
  // Skipping redundant writes lets the bodies stay asleep when a constant
  // target is being passed in, since setDrivePosition wakes the actors up.
  if (!m_targetSet || orientation != m_targetOrientation)
  {
    m_joint->setDrivePosition(physx::PxTransform(physx::PxVec3(0.0f, 0.0f, 0.0f), toPxQuat(orientation)));
  }
  m_targetOrientation = orientation;
  m_targetSet = true;
}

//----------------------------------------------------------------------------------------------------------------------
void RigJointPhysX::clampToLimits(Quat& orientation, float limitFrac, const Quat* origQ) const
{
  if (origQ)
    m_limits.clampToLimits(orientation, limitFrac, m_def, *origQ);
  else
    m_limits.clampToLimits(orientation, limitFrac, m_def);
}

//----------------------------------------------------------------------------------------------------------------------
void RigJointPhysX::expandLimits(const Quat& orientation)
{
  m_limits.expand(orientation, m_def);
}

//----------------------------------------------------------------------------------------------------------------------
void RigJointPhysX::scaleLimits(float scaleFactor)
{
  m_limits.scale(scaleFactor);
}

//----------------------------------------------------------------------------------------------------------------------
void RigJointPhysX::resetLimits()
{
  m_limits = m_def.limits().getModifiableLimits();
  m_swingLimitContactDistance = m_def.limits().getSwingLimitContactDistance();
  m_twistLimitContactDistance = m_def.limits().getTwistLimitContactDistance();
}

//----------------------------------------------------------------------------------------------------------------------
void RigJointPhysX::writeLimits()
{
  // Clamp the swing range to a small non-zero minimum: a zero range makes
  // the solver jitter.
  const float swing1 = maximum(m_limits.getSwing1Limit(), kMinSwingLimit);
  const float swing2 = maximum(m_limits.getSwing2Limit(), kMinSwingLimit);

  // Keep the contact padding inside the (possibly shrunk) live ranges.
  const float swingContactDistance = minimum(m_swingLimitContactDistance, minimum(swing1, swing2));
  const float twistContactDistance = minimum(
    m_twistLimitContactDistance,
    (m_limits.getTwistLimitHigh() - m_limits.getTwistLimitLow()) * 0.5f);

  m_joint->setSwingLimit(physx::PxJointLimitCone(swing1, swing2, swingContactDistance));
  m_joint->setTwistLimit(physx::PxJointAngularLimitPair(
    m_limits.getTwistLimitLow(), m_limits.getTwistLimitHigh(), twistContactDistance));
}

//----------------------------------------------------------------------------------------------------------------------
void RigJointPhysX::enableLimit(bool enable)
{
  m_limitEnabled = enable;
  const physx::PxD6Motion::Enum angularMotion = enable ? physx::PxD6Motion::eLIMITED : physx::PxD6Motion::eFREE;
  m_joint->setMotion(physx::PxD6Axis::eTWIST, angularMotion);
  m_joint->setMotion(physx::PxD6Axis::eSWING1, angularMotion);
  m_joint->setMotion(physx::PxD6Axis::eSWING2, angularMotion);
}

//----------------------------------------------------------------------------------------------------------------------
// RigPhysX
//----------------------------------------------------------------------------------------------------------------------

RigPhysX::RigPhysX()
{
}

//----------------------------------------------------------------------------------------------------------------------
RigPhysX::~RigPhysX()
{
  // Release the constraints before the actors they connect.
  for (uint32_t i = 0; i < m_joints.size(); ++i)
  {
    if (m_joints[i]->getJoint())
      m_joints[i]->getJoint()->release();
    delete m_joints[i];
  }
  m_joints.clear();

  for (uint32_t i = 0; i < m_parts.size(); ++i)
  {
    RigPartPhysX* part = m_parts[i];
    if (part->m_pinJoint)
    {
      part->m_pinJoint->release();
      part->m_pinJoint = nullptr;
    }
    if (part->getActor())
    {
      if (m_scene)
        m_scene->removeActor(*part->getActor());
      part->getActor()->release();
    }
    delete part;
  }
  m_parts.clear();

  for (uint32_t i = 0; i < m_materials.size(); ++i)
  {
    if (m_materials[i])
      m_materials[i]->release();
  }
  m_materials.clear();
}

//----------------------------------------------------------------------------------------------------------------------
bool RigPhysX::build(physx::PxPhysics* physics, physx::PxScene* scene, const RigPhysXDef& def)
{
  EPH_ASSERT(physics && scene);
  EPH_ASSERT_MSG(!m_def, "RigPhysX::build called twice on the same rig");
  if (!physics || !scene || m_def)
    return false;

  m_physics = physics;
  m_scene = scene;
  m_def = &def;
  m_rootPartIndex = def.getRootPartIndex();

  const uint32_t numParts = def.getNumParts();
  m_parts.resize(numParts);
  m_materials.resize(numParts);
  m_authoredContactOffsets.resize(numParts);

  // The def lists parents before their children, so world bind poses can be
  // accumulated in a single pass.
  std::vector<physx::PxTransform> worldBindPoses(numParts);

  for (uint32_t i = 0; i < numParts; ++i)
  {
    const RigPhysXDef::PartDef& partDef = def.getPartDef(i);

    const physx::PxTransform localTm = toPxTransform(partDef.localBindPose);
    const physx::PxTransform worldTm =
      (partDef.parentIndex >= 0) ? (worldBindPoses[partDef.parentIndex] * localTm) : localTm;
    worldBindPoses[i] = worldTm;

    physx::PxRigidDynamic* actor = physics->createRigidDynamic(worldTm);

    // One material per part so friction can be scaled per part.
    physx::PxMaterial* material = physics->createMaterial(
      partDef.staticFriction, partDef.dynamicFriction, partDef.restitution);

    physx::PxShape* shape = nullptr;
    switch (partDef.shape.type)
    {
    case RigPhysXDef::PartShape::kBox:
      shape = physics->createShape(
        physx::PxBoxGeometry(partDef.shape.dimensions.x, partDef.shape.dimensions.y, partDef.shape.dimensions.z),
        *material);
      break;
    case RigPhysXDef::PartShape::kCapsule:
      shape = physics->createShape(
        physx::PxCapsuleGeometry(partDef.shape.dimensions.x, partDef.shape.dimensions.y),
        *material);
      break;
    case RigPhysXDef::PartShape::kSphere:
      shape = physics->createShape(
        physx::PxSphereGeometry(partDef.shape.dimensions.x),
        *material);
      break;
    }
    EPH_ASSERT(shape);
    shape->setLocalPose(toPxTransform(partDef.shape.localPose));
    actor->attachShape(*shape);
    m_authoredContactOffsets[i] = shape->getContactOffset();
    shape->release();

    // partDef.mass is the authored part mass in kg. Note updateMassAndInertia takes a
    // *density*; setMassAndUpdateInertia sets the actual mass and derives a consistent
    // inertia tensor from the shape geometry. Done BEFORE attaching any extraShapes so the
    // mass/inertia stay exactly as tuned (garnish shapes don't move the dynamics).
    physx::PxRigidBodyExt::setMassAndUpdateInertia(*actor, partDef.mass);

    // Bodies with more than one authored shape element (see PartDef::extraShapes).
    for (const RigPhysXDef::PartShape& extra : partDef.extraShapes)
    {
      physx::PxShape* extraShape = nullptr;
      switch (extra.type)
      {
      case RigPhysXDef::PartShape::kBox:
        extraShape = physics->createShape(
          physx::PxBoxGeometry(extra.dimensions.x, extra.dimensions.y, extra.dimensions.z),
          *material);
        break;
      case RigPhysXDef::PartShape::kCapsule:
        extraShape = physics->createShape(
          physx::PxCapsuleGeometry(extra.dimensions.x, extra.dimensions.y), *material);
        break;
      case RigPhysXDef::PartShape::kSphere:
        extraShape = physics->createShape(
          physx::PxSphereGeometry(extra.dimensions.x), *material);
        break;
      }
      EPH_ASSERT(extraShape);
      extraShape->setLocalPose(toPxTransform(extra.localPose));
      actor->attachShape(*extraShape);
      extraShape->release();
    }

    actor->setLinearDamping(partDef.linearDamping);
    actor->setAngularDamping(partDef.angularDamping);
    if (partDef.useCCD)
      actor->setRigidBodyFlag(physx::PxRigidBodyFlag::eENABLE_CCD, true);
    actor->setSolverIterationCounts(kSolverPositionIterations, kSolverVelocityIterations);
    actor->setMaxDepenetrationVelocity(kMaxDepenetrationVelocity);

    scene->addActor(*actor);

    RigPartPhysX* part = new RigPartPhysX();
    part->m_actor = actor;
    part->m_physics = physics;
    part->m_realMass = partDef.mass;
    part->m_rig = this;
    part->setParentPartIndex(partDef.parentIndex);

    m_parts[i] = part;
    m_materials[i] = material;
  }

  const uint32_t numJoints = def.getNumJoints();
  m_joints.resize(numJoints);

  // Per-part subtree masses (part + all descendants), used to convert the framework's
  // articulation-style drive strengths into D6 torque springs (see applyDrive).
  const uint32_t numPartsTotal = def.getNumParts();
  std::vector<float> subtreeMass(numPartsTotal);
  float rigTotalMass = 0.0f;
  for (uint32_t i = 0; i < numPartsTotal; ++i)
  {
    subtreeMass[i] = def.getPartDef(i).mass;
    rigTotalMass += subtreeMass[i];
  }
  // Parts are ordered parent-before-child, so accumulate from the leaves up.
  for (int32_t i = (int32_t)numPartsTotal - 1; i > 0; --i)
  {
    const int32_t parent = def.getPartDef((uint32_t)i).parentIndex;
    if (parent >= 0)
      subtreeMass[parent] += subtreeMass[i];
  }

  for (uint32_t j = 0; j < numJoints; ++j)
  {
    const SixDOFJointDef& jointDef = def.getJointDef(j);

    physx::PxD6Joint* joint = physx::PxD6JointCreate(
      *physics,
      m_parts[jointDef.m_parentPartIndex]->getActor(), toPxTransform(jointDef.m_parentPartFrame),
      m_parts[jointDef.m_childPartIndex]->getActor(), toPxTransform(jointDef.m_childPartFrame));

    // Lock linear motion.
    joint->setMotion(physx::PxD6Axis::eX, physx::PxD6Motion::eLOCKED);
    joint->setMotion(physx::PxD6Axis::eY, physx::PxD6Motion::eLOCKED);
    joint->setMotion(physx::PxD6Axis::eZ, physx::PxD6Motion::eLOCKED);

    // Limited angular motion: muscle drives still work through the limits,
    // but the limbs cannot fold into impossible poses.
    joint->setMotion(physx::PxD6Axis::eTWIST, physx::PxD6Motion::eLIMITED);
    joint->setMotion(physx::PxD6Axis::eSWING1, physx::PxD6Motion::eLIMITED);
    joint->setMotion(physx::PxD6Axis::eSWING2, physx::PxD6Motion::eLIMITED);

    // Projection snaps the child part back if the solver lets the joint
    // drift apart under load.
    joint->setConstraintFlag(physx::PxConstraintFlag::ePROJECTION, true);
    joint->setProjectionLinearTolerance(kProjectionLinearTolerance);
    joint->setProjectionAngularTolerance(kProjectionAngularTolerance);

    RigJointPhysX* rigJoint = new RigJointPhysX();
    rigJoint->m_joint = joint;
    rigJoint->m_def = jointDef;
    // Strength (an angular acceleration) -> torque conversion, morpheme's GC equivalence:
    // torque = strength * combinedMass * radius^2, with the reduced mass of the two
    // half-bodies the joint couples. radius = 0.2 m matches GC's torque-clamp heuristic.
    // Spring and damping use separate radii: the springs need enough authority to hold
    // single-leg support (stance knee/ankle), while raising the damping the same amount
    // makes the swing leg too slow to step. CE_DRV_RADIUS_K / CE_DRV_RADIUS_D override
    // them for tuning.
    {
      // Defaults come from the rig def (the default rig's 0.4/0.2 were tuned with the
      // CE_BALANCE_TEST push sweep 2026-07-19: holds pushes up to CE_PUSH=2.5 and staggers
      // with recovery steps at 3.0; raising the damping radius alongside the spring makes the
      // swing leg too slow to step). CE_DRV_RADIUS_K / CE_DRV_RADIUS_D override them.
      float springRadius = def.driveSpringRadius;
      float dampingRadius = def.driveDampingRadius;
      if (const char* env = ::getenv("CE_DRV_RADIUS_K"))
      {
        const float v = (float)atof(env);
        if (v > 0.0f)
          springRadius = v;
      }
      if (const char* env = ::getenv("CE_DRV_RADIUS_D"))
      {
        const float v = (float)atof(env);
        if (v > 0.0f)
          dampingRadius = v;
      }
      const float mChild = subtreeMass[jointDef.m_childPartIndex];
      const float combinedMass = mChild * (rigTotalMass - mChild) / rigTotalMass;
      rigJoint->m_driveSpringTorqueScale = combinedMass * springRadius * springRadius;
      rigJoint->m_driveDampingTorqueScale = combinedMass * dampingRadius * dampingRadius;
    }
    rigJoint->resetLimits();  // live limits + contact distances from the authored def
    rigJoint->writeLimits();  // push them into the constraint
    rigJoint->applyDrive();   // SLERP drive, off until a base drive is configured

    m_joints[j] = rigJoint;
  }

  return true;
}

//----------------------------------------------------------------------------------------------------------------------
int32_t RigPhysX::getJointIndex(int32_t partIndex1, int32_t partIndex2) const
{
  return m_def ? m_def->getJointIndex(partIndex1, partIndex2) : -1;
}

//----------------------------------------------------------------------------------------------------------------------
Matrix34 RigPhysX::getRootPartTransform() const
{
  EPH_ASSERT(m_rootPartIndex >= 0 && (uint32_t)m_rootPartIndex < m_parts.size());
  return m_parts[m_rootPartIndex]->getTransform();
}

//----------------------------------------------------------------------------------------------------------------------
Quat RigPhysX::getJointQuat(uint32_t jointIndex)
{
  EPH_ASSERT(jointIndex < m_joints.size());
  const SixDOFJointDef& jointDef = m_joints[jointIndex]->m_def;

  // Rotation that takes the child joint frame (frame 2) to the parent joint
  // frame (frame 1): the child joint frame expressed in parent joint frame
  // coordinates.
  const Quat parentQ = m_parts[jointDef.m_parentPartIndex]->getQuaternion();
  const Quat childQ = m_parts[jointDef.m_childPartIndex]->getQuaternion();
  const Quat parentFrameQ = jointDef.m_parentPartFrame.toQuat();
  const Quat childFrameQ = jointDef.m_childPartFrame.toQuat();

  return ~(parentQ * parentFrameQ) * (childQ * childFrameQ);
}

//----------------------------------------------------------------------------------------------------------------------
float RigPhysX::calculateMass() const
{
  float totalMass = 0.0f;
  for (uint32_t i = 0; i < m_parts.size(); ++i)
    totalMass += m_parts[i]->getMass();
  return totalMass;
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 RigPhysX::calculateCentreOfMass() const
{
  Vector3 totalPos(Vector3::InitZero);
  float totalMass = 0.0f;
  for (uint32_t i = 0; i < m_parts.size(); ++i)
  {
    const float mass = m_parts[i]->getMass();
    totalMass += mass;
    totalPos += m_parts[i]->getCOMPosition() * mass;
  }
  EPH_ASSERT(totalMass > 0.0f);
  return totalPos / totalMass;
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 RigPhysX::calculateCentreOfMassVelocity() const
{
  Vector3 totalVel(Vector3::InitZero);
  float totalMass = 0.0f;
  for (uint32_t i = 0; i < m_parts.size(); ++i)
  {
    const float mass = m_parts[i]->getMass();
    totalMass += mass;
    totalVel += m_parts[i]->getVel() * mass;
  }
  EPH_ASSERT(totalMass > 0.0f);
  return totalVel / totalMass;
}

//----------------------------------------------------------------------------------------------------------------------
Matrix34 RigPhysX::calculateGlobalInertiaTensor() const
{
  const Vector3 comPosition = calculateCentreOfMass();

  Matrix34 globalInertiaTensor(Matrix34::kZero);
  for (uint32_t i = 0; i < m_parts.size(); ++i)
  {
    Matrix34 partInertiaTensor = m_parts[i]->getGlobalInertiaTensor();
    // Shift each part's inertia to the rig CoM with the parallel axis theorem.
    const Vector3 offset = m_parts[i]->getCOMPosition() - comPosition;
    partInertiaTensor.add3x3(inertiaOffsetCorrection(m_parts[i]->getMass(), offset));
    globalInertiaTensor.add3x3(partInertiaTensor);
  }
  return globalInertiaTensor;
}

//----------------------------------------------------------------------------------------------------------------------
void RigPhysX::restoreAllJointDrivesToDefault()
{
  // Disable drive strengths (multiplier to zero) and restore the damping
  // multiplier to unity on all joints.
  for (uint32_t i = 0; i < m_joints.size(); ++i)
  {
    m_joints[i]->setStrength(0.0f);
    m_joints[i]->setDamping(1.0f);
  }
}

//----------------------------------------------------------------------------------------------------------------------
void RigPhysX::scaleFrictionOnPart(const int32_t partIndex, const float frictionScale)
{
  if (partIndex < 0 || (uint32_t)partIndex >= m_parts.size())
    return;

  const RigPhysXDef::PartDef& partDef = m_def->getPartDef((uint32_t)partIndex);
  physx::PxMaterial* material = m_materials[partIndex];
  material->setStaticFriction(partDef.staticFriction * frictionScale);
  material->setDynamicFriction(partDef.dynamicFriction * frictionScale);
}

//----------------------------------------------------------------------------------------------------------------------
void RigPhysX::setSkinWidthIncrease(uint32_t partIndex, float skinWidthIncrease)
{
  EPH_ASSERT(partIndex < m_parts.size());
  if (partIndex >= m_parts.size())
    return;

  physx::PxShape* shape = nullptr;
  m_parts[partIndex]->getActor()->getShapes(&shape, 1);
  EPH_ASSERT(shape);

  const float authoredOffset = m_authoredContactOffsets[partIndex];
  if (skinWidthIncrease < 0.0f)
  {
    // Negative: force the increase to zero (reset to the authored offset).
    shape->setContactOffset(authoredOffset);
  }
  else
  {
    // Only ever increase the contact offset above its current value.
    const float newOffset = authoredOffset + skinWidthIncrease;
    if (newOffset > shape->getContactOffset())
      shape->setContactOffset(newOffset);
  }
}

} // namespace eph
