// EndConstraint implementation: proximity/hysteresis-driven creation and
// update of the six-dof constraint that holds a hand or foot on a target
// object or on the world, plus the helper forces that guide the limb towards
// the hold pose.

#include "epinephrine/core/EndConstraint.h"

#include <cfloat>

#include "PxPhysicsAPI.h"

#include "epinephrine/core/Limb.h"
#include "epinephrine/core/Body.h"
#include "epinephrine/core/RigPartUserData.h"
#include "epinephrine/math/MathUtils.h"
#include "epinephrine/rig/RigPhysX.h"
#include "epinephrine/rig/PhysXConversions.h"

#define SCALING_SOURCE Body::getFromPhysicsRig(m_limb->m_physicsRig)->getDimensionalScaling()
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

namespace
{

// Multiplier applied to the mass-space inertia of the last limb parts while
// holding, to damp jitter fed back from the constraint.
const float kHoldInertiaMultiplier = 10.0f;

// Debug-draw toggles.
const bool kDebugDrawConstraint = true;
const bool kDebugDrawForces = false;

//----------------------------------------------------------------------------------------------------------------------
Matrix34 getActorTransform(physx::PxRigidActor* actor)
{
  EPH_ASSERT(actor);
  return fromPxTransform(actor->getGlobalPose());
}

//----------------------------------------------------------------------------------------------------------------------
physx::PxRigidActor* getActorFromShapeId(int64_t shapeID)
{
  // The shape ID is an opaque handle (a shape pointer) handed out by the
  // contact query API. There is no live-shape registry in this engine to
  // validate the handle against, so the caller must pass IDs of shapes that
  // still exist.
  physx::PxShape* shape = (physx::PxShape*)(size_t)shapeID;
  if (shapeID > 0)
    return shape->getActor();

  return 0;
};

//----------------------------------------------------------------------------------------------------------------------
bool actorIsDynamic(physx::PxRigidActor* actor)
{
  return actor && actor->is<physx::PxRigidDynamic>();
};

// Transform world space TM to local.
//----------------------------------------------------------------------------------------------------------------------
HandFootTransform getLocalTM(const Matrix34& wsTM, physx::PxRigidActor* actor)
{
  if (actor)
  {
    Matrix34 actorInvTM = getActorTransform(actor);
    actorInvTM.invert();
    return wsTM * actorInvTM;
  }
  else
  {
    return wsTM;
  }
}

// Velocity of a world-space point fixed on the actor (zero on non-dynamic actors).
//----------------------------------------------------------------------------------------------------------------------
Vector3 getPointVelocity(const physx::PxRigidActor& actor, const Vector3& point)
{
  const physx::PxRigidBody* body = actor.is<physx::PxRigidBody>();
  if (!body)
  {
    return Vector3(Vector3::InitZero);
  }

  const Vector3 comGlobal = fromPxVec3((body->getGlobalPose() * body->getCMassLocalPose()).p);
  const Vector3 rpoint = point - comGlobal;
  return fromPxVec3(body->getLinearVelocity()) + vCross(fromPxVec3(body->getAngularVelocity()), rpoint);
}

} // anonymous namespace

//----------------------------------------------------------------------------------------------------------------------
void EndConstraint::initialize(Limb* limb)
{
  m_limb = limb;
  m_up = -vNormalise(fromPxVec3(m_limb->m_body->m_physicsScene->getGravity()));
  m_constraint = 0;
  m_constrainedActor = 0;
  m_targetShapeID = 0;
  m_doConstrain = false;
  m_constrainOnContact = false;
  m_desiredHandTM = Matrix34Identity();
  m_disableCollisions = true;
  m_useCheatForces = false;
  m_createDistance = SCALE_DIST(0.1f);
  m_destroyDistance = SCALE_DIST(0.2f);
  m_startOrientationAngle = degreesToRadians(120.0f);
  m_stopOrientationAngle = degreesToRadians(150.0f);
  m_posConstrainedDuration = 0.0f;
  m_rotConstrainedDuration = 0.0f;
  m_collisionsWereModified = false;
  m_originalCollisionFlag = true;
  m_originalCollisionPairFlag = 0;

  // Can possibly expose to the outside.
  m_moveToJointPosFraction = 0.5f;

  m_lockedLinearDofs = 1 | 1<<1 | 1<<2; // All dofs locked.
  m_lockedAngularDofs = 0;              // No dofs locked.

  m_originalEndInertia = Vector3(Vector3::InitZero);
  m_originalSecondLastInertia = Vector3(Vector3::InitZero);
  m_holdInertiaActive = false;
}

//----------------------------------------------------------------------------------------------------------------------
RigPart* EndConstraint::getRootPart()
{
  return m_limb->getPart(0);
}

//----------------------------------------------------------------------------------------------------------------------
RigPart* EndConstraint::getEndPart()
{
  return m_limb->getPart(m_limb->getNumPartsInChain() - 1);
}

//----------------------------------------------------------------------------------------------------------------------
void EndConstraint::setDesiredTransformWs(const HandFootTransform& desiredTM, int64_t shapeID)
{
  m_targetShapeID = shapeID;

  // Check if desired TM is local to an explicitly specified actor. If the actor is a dynamic one,
  // make TM local, so that constraint is on the body rather than in world space
  physx::PxRigidActor* objectActor = getActorFromShapeId(m_targetShapeID);
  if (actorIsDynamic(objectActor))
  {
    // We don't allow changing position if already constrained. Hence overwrite with previous
    // position: without it, the constraint can't keep hold of dynamic objects, because the
    // desired hand position stays constant whilst the constraint moves. This is because the
    // incoming position is always in world space, yet sometimes it comes from a cached desired
    // transform (e.g. when holding onto an edge that is no longer suitable for grabbing), so a
    // real change can't be distinguished from a frame conversion.
    Vector3 prevPos(Vector3::InitZero);
    if (m_constraint)
    {
      prevPos = m_desiredHandTM.translation();
    }

    m_desiredHandTM = getLocalTM(desiredTM, objectActor);

    if (m_constraint)
    {
      m_desiredHandTM.translation() = prevPos;
    }
  }
  else
  {
    m_desiredHandTM = desiredTM;
  }
}

// Disabling end part collisions and resetting to original state.
//----------------------------------------------------------------------------------------------------------------------
void EndConstraint::disableCollisions()
{
  // Early out if we already disabled collisions.
  if (m_collisionsWereModified)
  {
    return;
  }

  // All collisions with end part.
  RigPart* endPart = getEndPart();
  m_originalCollisionFlag = endPart->getCollisionEnabled();
  endPart->enableCollision(false);

  m_collisionsWereModified = true;
}

// Reset collision flag to original state.
//----------------------------------------------------------------------------------------------------------------------
void EndConstraint::resetCollisions()
{
  // Don't change when not necessary.
  if (m_collisionsWereModified)
  {
    getEndPart()->enableCollision(m_originalCollisionFlag);
    m_collisionsWereModified = false;
  }
}

// Wrapper for hiding dynamic/static objects from the update function.
// The solver is more stable when the static actor is the first actor passed to joint creation.
//----------------------------------------------------------------------------------------------------------------------
void EndConstraint::createConstraint(
  physx::PxRigidActor* endPartActor,
  const Matrix34& constraintInEndPartFrame,
  physx::PxRigidActor* objectActor,
  const Matrix34& constraintInObjectFrame)
{
  // For static objects, constrain with world.
  physx::PxRigidActor* constraineeActor = actorIsDynamic(objectActor) ? objectActor : 0;
  m_constraint = createJoint(constraineeActor, endPartActor, constraintInObjectFrame, constraintInEndPartFrame,
    m_lockedLinearDofs, m_lockedAngularDofs);

  // Store pointer to constrainee.
  m_constrainedActor = objectActor;
}

//----------------------------------------------------------------------------------------------------------------------
void EndConstraint::removeConstraint()
{
  EPH_ASSERT(m_constraint != 0);

  m_constraint->release();
  m_constraint = 0;
  m_posConstrainedDuration = 0.0f;
  m_rotConstrainedDuration = 0.0f;

  // Nothing else restores the per-part inertia each frame, so write the cached
  // authored values back here: the net effect is that the hold multiplier only
  // ever applies while the constraint exists.
  if (m_holdInertiaActive)
  {
    RigPartPhysX* endPart = static_cast<RigPartPhysX*>(getEndPart());
    endPart->getActor()->setMassSpaceInertiaTensor(toPxVec3(m_originalEndInertia));
    if (m_limb->getNumPartsInChain() >= 2)
    {
      RigPartPhysX* secondLastPart =
        static_cast<RigPartPhysX*>(m_limb->getPart(m_limb->getNumPartsInChain() - 2));
      secondLastPart->getActor()->setMassSpaceInertiaTensor(toPxVec3(m_originalSecondLastInertia));
    }
    m_holdInertiaActive = false;
  }
}

//----------------------------------------------------------------------------------------------------------------------
physx::PxRigidActor* EndConstraint::getContactedActor()
{
  RigPart* endPart = getEndPart();
  RigPartUserData* endPartUserData = RigPartUserData::getFromPart(endPart);
  bool inContact = endPartUserData && endPartUserData->getNumContacts() != 0;

  if (inContact)
  {
    // Just return the first contact
    return endPartUserData->getContactedShape(0).getActor();
  }
  return 0;
}

// Returns the shortest arc distance in radians between the current end effector TM and the desired TM This is achieved
// by representing the end effector TM in the local space of the desired. The resulting TM, in effect a rotational
// offset, is then converted into a rotationVector whose magnitude gives the desired rotation error.
//----------------------------------------------------------------------------------------------------------------------
void EndConstraint::getConstraintDistance(
  float& positionErr,
  float& rotationErr,
  bool   objectActorIsDynamic,
  float  timeDelta,
  Vector3& closestPointOffset)
{
  // Get end effector in desired TM local space.
  Matrix34 desInv = m_desiredHandTM;
  Vector3 positionDelta = m_limb->getPart(m_limb->getNumPartsInChain() - 1)->getVel() * timeDelta;
  // If dynamic object, convert to world space first. Note that if this flag is true there really
  // will be an actor. There will already have been a check to see if it's a deleted shape, so can
  // safely assume that if dynamic, we can get the actor.
  if (objectActorIsDynamic)
  {
    physx::PxRigidActor* actor = getActorFromShapeId(m_targetShapeID);
    EPH_ASSERT(actor);
    desInv *= getActorTransform(actor);
    positionDelta -= getPointVelocity(*actor, desInv.translation()) * timeDelta;
  }
  const Vector3 toEnd = m_limb->getEndTransform().translation() - desInv.translation();

  float t = -positionDelta.dot(toEnd) / (1e-10f + positionDelta.magnitudeSquared());
  if (t > 1.0f) // The thinking here is that if t = 1 then we don't have to constrain yet, the next frame it will get closer, so constrain then.
  {
    t = 0.0f;
  }
  closestPointOffset = positionDelta * maximum(t, 0.0f);
  const Vector3 closestPointRelativeToConstraint = toEnd + closestPointOffset;

  // Positional error finds distance to closest point of the path covered by the hand relative to the constraint in the timeDelta.
  positionErr = closestPointRelativeToConstraint.magnitude();
  desInv.invert();
  Matrix34 endInDesTM = m_limb->getEndTransform() * desInv;

  // Rotational error is magnitude of rotation vector.
  Vector3 rotVec = endInDesTM.toRotationVector();
  rotationErr = rotVec.magnitude();
}

//----------------------------------------------------------------------------------------------------------------------
// Applies a force that helps the limb end part reach the desired position and orientation.
// Applies a torque that helps orienting limb root part towards the edge.
void EndConstraint::applyHelperForce(
  bool isInActorSpace,
  float angErr,
  DebugInterface* pDebugDrawInst)
{
  (void)pDebugDrawInst; // Only used when the force debug drawing is compiled in.

  if (m_constraint && m_useCheatForces)
  {
    RigPart* limbRootPart = getRootPart();
    RigPart* limbEndPart = getEndPart();

    {
      // The following cheat forces are applied to the limb root, calculated so that they will help to
      // orientate the end parts with the desired end orientation.
      const LimbTransform limbRootTM(m_limb->getRootTransform());
      const Vector3 limbRootAngVel = getRootPart()->getAngVel();

      // The torques are acceleration based (not force based), so they have units of
      // [angle/time^2] (an angular acceleration), not [distance * [mass * distance / time^2]].
      const float strength = SCALE_STRENGTH(20.0f); // [1/time^2]
      const float damping = SCALE_DAMPING(1.0f);  // [1/time]

      Vector3 desLimbRootFwd = -m_desiredHandTM.normalDirection();
      desLimbRootFwd -= ((desLimbRootFwd.dot(m_up)) * m_up);
      Quat q; q.forRotation(limbRootTM.frontDirection(), desLimbRootFwd);
      // Only around vertical axis.
      Vector3 yawSpringAccel = (q.toRotationVector().dot(limbRootTM.upDirection())) * limbRootTM.upDirection();
      yawSpringAccel *= strength; // [angle/time^2] = [angle] * [1/time^2]
      // Velocity around vertical axis.
      Vector3 yawDampingAccel = -(limbRootAngVel.dot(limbRootTM.upDirection())) * limbRootTM.upDirection(); // Angular velocity [angle/time].
      yawDampingAccel *= damping; // [angle/time^2] = [angle/time] * [1/time]

      // Apply acceleration based torques [angle/time^2].
      limbRootPart->addAngularAcceleration(yawSpringAccel + yawDampingAccel);

      Vector3 limbRootSidewaysDirection = -limbRootTM.rightDirection();
      Vector3 desiredLimbRootSidewaysDirection = limbRootSidewaysDirection;
      desiredLimbRootSidewaysDirection -= ((desiredLimbRootSidewaysDirection.dot(m_up)) * m_up);
      q.forRotation(limbRootSidewaysDirection, desiredLimbRootSidewaysDirection);
      // Only around forward axis.
      Vector3 rollSpringAccel = (q.toRotationVector().dot(limbRootTM.frontDirection())) * limbRootTM.frontDirection();
      rollSpringAccel *= strength;
      // Velocity around forward axis.
      Vector3 rollDampingAccel = -(limbRootAngVel.dot(limbRootTM.frontDirection())) * limbRootTM.frontDirection();
      rollDampingAccel *= damping;

      // Apply acceleration based torques [angle/time^2].
      limbRootPart->addAngularAcceleration(rollSpringAccel + rollDampingAccel);

      if (kDebugDrawForces && pDebugDrawInst)
      {
        pDebugDrawInst->drawVector(limbRootTM.translation(), yawSpringAccel, Vector3(1.0f, 0.0f, 0.0f));
        pDebugDrawInst->drawVector(limbRootTM.translation(), yawDampingAccel, Vector3(0.0f, 1.0f, 0.0f));
        pDebugDrawInst->drawVector(limbRootTM.translation(), rollSpringAccel, Vector3(1.0f, 0.0f, 0.0f));
        pDebugDrawInst->drawVector(limbRootTM.translation(), rollDampingAccel, Vector3(0.0f, 1.0f, 0.0f));
      }
    }

    // Only use cheat forces on the limb end part if the angular error is above a threshold. The
    // angular constraint is only enabled (elsewhere) if the angle error is less than some other
    // threshold. It's easier here to just always drive with an explicit spring.
    const float handAngErrThreshold = degreesToRadians(10.0f);
    if (angErr > handAngErrThreshold)
    {
      // Use an angular acceleration based spring/damper
      const float P = SCALE_STRENGTH(4.1f);
      const float D = SCALE_DAMPING(0.02f);
      HandFootTransform desInv = m_desiredHandTM;
      if (isInActorSpace)
      {
        // If dynamic object, convert to world space first.
        desInv *= getActorTransform(getActorFromShapeId(m_targetShapeID));
      }
      desInv.invert();
      Matrix34 endInDesTM = desInv * m_limb->getEndTransform();
      Vector3 rotVec = -endInDesTM.toRotationVector();
      Vector3 helperAngAccel = (P * rotVec) - (D * getEndPart()->getAngVel());

      // Apply acceleration based torque
      limbEndPart->addAngularAcceleration(helperAngAccel);

      if (kDebugDrawForces && pDebugDrawInst)
      {
        pDebugDrawInst->drawVector(m_limb->getEndTransform().translation(), helperAngAccel, Vector3(1.0f, 1.0f, 1.0f));
      }
    }
  } // End for test if the constraint has been enabled and we should use cheat forces
}

//----------------------------------------------------------------------------------------------------------------------
bool EndConstraint::checkConstrainability(float posErr)
{
  // Check whether in sufficient proximity.
  const float maxLinErr = isConstrained() ? m_destroyDistance : m_createDistance;
  if (posErr > maxLinErr)
  {
    return false;
  }

  // Check orientation is approx. right (don't constrain palm up e.g.).
  const HandFootTransform limbEndTM(m_limb->getEndTransform());
  const Vector3 currentNormal = limbEndTM.normalDirection();
  const Vector3 desiredNormal = m_desiredHandTM.normalDirection();
  const float currentDotDesired = clampValue(currentNormal.dot(desiredNormal), -1.0f, 1.0f);
  const float angError = fastArccos(currentDotDesired);
  if (angError > m_stopOrientationAngle)
  {
    return false;
  }

  return true;
}

//----------------------------------------------------------------------------------------------------------------------
void EndConstraint::blendToDesiredOrientation(float dt, Matrix34& blendTM)
{
  // Update timer for time-based blending of target constraint orientation.
  m_rotConstrainedDuration += dt;

  // Blend based on time.
  const float blendPeriod = SCALE_TIME(0.5f); // Seconds.
  float blendWeight = m_rotConstrainedDuration / blendPeriod;
  blendWeight = minimum(blendWeight, 1.0f);

  // 2nd: do the actual blend. At this point both m_desiredHandTM and objectJointFrame are either both in world space (for
  // static objects or world space constraints) or both in the local space of the other actor.
  // We don't need to check whether blendWeight == 1 for efficiency, interpolate does that internally.
  blendTM.interpolate(m_desiredHandTM, blendWeight);
}

//----------------------------------------------------------------------------------------------------------------------
void EndConstraint::blendToDesiredPosition(float dt, Matrix34& blendTM)
{
  m_posConstrainedDuration += dt;
  const float blendPeriod = SCALE_TIME(0.5f); // Seconds
  float blendWeight = m_posConstrainedDuration / blendPeriod;
  blendWeight = minimum(blendWeight, 1.0f);
  // Could check whether blendWeight == 1, but probably as expensive as the following operation itself.
  blendTM.r[3] += blendWeight * (m_desiredHandTM.r[3] - blendTM.r[3]);
}

//----------------------------------------------------------------------------------------------------------------------
void EndConstraint::update(float dt, DebugInterface* pDebugDrawInst)
{
  EPH_ASSERT(m_limb != 0);

  // Check whether we're allowed to create constraint.
  bool doConstrain = m_doConstrain || m_constrainOnContact;
  bool constrained = isConstrained();

  // Early out if nothing to do here.
  if (!doConstrain)
  {
    if (constrained)
    {
      removeConstraint();
      // Re-enable collisions if not colliding.
      resetCollisions();
    }
    return;
  }

  // From here on we know we're allowed to constrain.
  // -----------------------------------------------

  // Turn off limb end part collisions when trying to grab. But not when grabbing on contact, as contacts are not
  // reported when collisions are off.
  if (m_disableCollisions && !m_constrainOnContact)
  {
    disableCollisions();
  }

  // Decide who to try constraining to:
  // targetShape id >=  0: specific dynamic or static actor
  // targetShape id == -1: constrain with "virtual" edge, i.e. world.
  // First see if specified target (actor) is constrainable (in reach).
  // 0 if m_targetShape < 0.
  physx::PxRigidActor* objectActor = getActorFromShapeId(m_targetShapeID);

  // The following will be false if objectActor == 0 or static object.
  bool objectActorIsDynamic = actorIsDynamic(objectActor);

  // Check for a deleted shape
  if (objectActorIsDynamic && !getActorFromShapeId(m_targetShapeID))
  {
    if (constrained)
    {
      removeConstraint();
      resetCollisions();
    }
    return;
  }

  // Check whether chosen actor is within range.
  float posErr = FLT_MAX;
  float rotErr = FLT_MAX; // in radians
  Vector3 closestPointOffset(0.0f, 0.0f, 0.0f);
  getConstraintDistance(posErr, rotErr, objectActorIsDynamic, dt, closestPointOffset);
  bool constrainable = checkConstrainability(posErr);

  // If we can't constrain to the target, check if we can constrain to any contacted object.
  // Needs to be world constraint, as contacts currently don't return static actor IDs.
  if (!constrainable && m_constrainOnContact)
  {
    RigPartUserData* data = RigPartUserData::getFromPart(getEndPart());
    constrainable = data && data->getNumContacts() > 0;
    if (constrainable)
    {
      // Artificial errors that lead to no blending of position or orientation.
      posErr = 0.0f;
      rotErr = 3.0f;
      setDesiredTransformWs(HandFootTransform(m_limb->getEndTransform()), -1);
    }
  }

  // Cheat forces to help limb end reach targets and limb root to orient appropriately.
  applyHelperForce(objectActorIsDynamic, rotErr, pDebugDrawInst);

  // Break joint when separation reaches a threshold.
  if (constrained && (!constrainable))
  {
    removeConstraint();
    resetCollisions();
    return;
  }

  // Create or update already existing constraint.
  //-------------------------------------------------------------------------------------------------------
  if (constrained || constrainable)
  {
    // Build up necessary matrices for constraint: parent frame first. The constraint needs the parent joint frame in
    // the end part's local space. We want to control the end transform, therefore we calculate the end transform in the
    // endPart's local space.
    physx::PxRigidActor* endPartActor = static_cast<RigPartPhysX*>(getEndPart())->getActor();

    Matrix34 constraintTM = m_limb->getEndTransform();
    if (m_moveToJointPosFraction > 0.0f)
    {
      // For stability reasons, move the attachment point towards the joint position by a certain fraction.
      Vector3 jointPos = getActorTransform(endPartActor).translation(); // By convention same as joint position.
      constraintTM.translation() += m_moveToJointPosFraction * (jointPos - constraintTM.translation());
    }

    // To local space.
    Matrix34 endPartJointFrameInv = getActorTransform(endPartActor);
    endPartJointFrameInv.invert();
    Matrix34 constraintInEndPartFrame = constraintTM * endPartJointFrameInv;

    // Now the object frame (desired): we always start from current and may later blend to desired.
    // Move constraintTM to the closestPoint first.
    constraintTM.translation() += closestPointOffset;
    Matrix34 constraintInObjectFrame = objectActorIsDynamic ? (Matrix34)getLocalTM(constraintTM, objectActor) : constraintTM;

    // Remove existing constraint first when switching from one grabbed object to another.
    if (constrained && (objectActor != m_constrainedActor))
    {
      removeConstraint();
      constrained = false;
    }

    // Either create a new constraint...
    //---------------------------------------------------
    if (!constrained)
    {
      // No blending needed at first frame of constraint. We start constraining at initial pose.
      constraintInEndPartFrame.orthonormalise();
      constraintInObjectFrame.orthonormalise();
      createConstraint(endPartActor, constraintInEndPartFrame, objectActor, constraintInObjectFrame);
    }
    // ... or update an already existing constraint.
    //---------------------------------------------------
    else
    {
      // We start and stop the orientation constraint at different levels of angular error (hysteresis).
      float angThreshold = m_rotConstrainedDuration > 0.0f ? m_stopOrientationAngle : m_startOrientationAngle;
      bool constrainOrientation = (rotErr < angThreshold) && (m_lockedAngularDofs > 0);
      if (constrainOrientation)
      {
        // Set rotational dofs from bitmask (will have been unconstrained initially).
        blendToDesiredOrientation(dt, constraintInObjectFrame);
        lockJointAngularDofs(m_lockedAngularDofs);
      }
      else
      {
        // Free up rotation if orientation error is too large.
        lockJointAngularDofs(0);
        m_rotConstrainedDuration = 0.0f; // Reset timer for smooth orientation blend.
      }

      // Blend position always, right from the beginning.
      blendToDesiredPosition(dt, constraintInObjectFrame);

      // Update desired transform (i.e. the object we're constraining to).
      constraintInObjectFrame.orthonormalise();
      m_constraint->setLocalPose(physx::PxJointActorIndex::eACTOR0, toPxTransform(constraintInObjectFrame));
    }

    // Reduce jitter coming from the constraint by increasing the inertia tensor of the limb end
    // part. The rig interface does not track the authored inertia per part, so the values read on
    // the first held frame are cached on this object and restored in removeConstraint().
    RigPartPhysX* endPart = static_cast<RigPartPhysX*>(getEndPart());
    if (!m_holdInertiaActive)
    {
      m_originalEndInertia = fromPxVec3(endPart->getActor()->getMassSpaceInertiaTensor());
      if (m_limb->getNumPartsInChain() >= 2)
      {
        RigPartPhysX* secondLastPart =
          static_cast<RigPartPhysX*>(m_limb->getPart(m_limb->getNumPartsInChain() - 2));
        m_originalSecondLastInertia = fromPxVec3(secondLastPart->getActor()->getMassSpaceInertiaTensor());
      }
      m_holdInertiaActive = true;
    }
    endPart->getActor()->setMassSpaceInertiaTensor(toPxVec3(m_originalEndInertia * kHoldInertiaMultiplier));
    // If the limb has more than 1 part then also increase the inertia on the 2nd last part in the limb.
    if (m_limb->getNumPartsInChain() >= 2)
    {
      RigPartPhysX* secondLastPart =
        static_cast<RigPartPhysX*>(m_limb->getPart(m_limb->getNumPartsInChain() - 2));
      secondLastPart->getActor()->setMassSpaceInertiaTensor(toPxVec3(m_originalSecondLastInertia * kHoldInertiaMultiplier));
    }

    if (kDebugDrawConstraint && pDebugDrawInst)
    {
      debugDraw(
        constraintTM,
        constraintInObjectFrame,
        objectActorIsDynamic ? objectActor : 0,
        pDebugDrawInst,
        Body::getFromPhysicsRig(m_limb->m_physicsRig)->getDimensionalScaling());
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void EndConstraint::debugDraw(
  const Matrix34& constraintTM,
  const Matrix34& objectJointFrame,
  physx::PxRigidActor* objectActor,
  DebugInterface* pDebugDrawInst,
  const DimensionalScaling& dimensionalScaling)
{
  // Early out if the instance interface is null
  if (pDebugDrawInst == 0)
  {
    return;
  }
  pDebugDrawInst->drawMatrix(constraintTM, dimensionalScaling.scaleDist(0.1f));
  if (objectActor)
  {
    // Transform desired back to world for drawing.
    Matrix34 otherTM = getActorTransform(objectActor);
    Matrix34 currentDesiredWs = objectJointFrame * otherTM;
    Matrix34 desiredWs = m_desiredHandTM * otherTM;
    pDebugDrawInst->drawMatrix(currentDesiredWs, dimensionalScaling.scaleDist(0.5f));
    pDebugDrawInst->drawMatrix(desiredWs, dimensionalScaling.scaleDist(0.25f));
  }
  else
  {
    pDebugDrawInst->drawMatrix(m_desiredHandTM, dimensionalScaling.scaleDist(0.5f));
    pDebugDrawInst->drawMatrix(objectJointFrame, dimensionalScaling.scaleDist(0.25f));
  }
}

//----------------------------------------------------------------------------------------------------------------------
physx::PxD6Joint* EndConstraint::createJoint(
  physx::PxRigidActor* actor1,
  physx::PxRigidActor* actor2,
  const Matrix34& pose1,
  const Matrix34& pose2,
  uint16_t lockedLinearDofs,
  uint16_t lockedAngularDofs)
{
  // The solver is more stable when the static actor is the first actor passed to joint creation.
  physx::PxD6Joint* joint = PxD6JointCreate(
    PxGetPhysics(),
    actor1,
    toPxTransform(pose1),
    actor2,
    toPxTransform(pose2));

  for (int i = 0; i < 3; i++)
  {
    // Translational and rotational dofs.
    joint->setMotion((physx::PxD6Axis::Enum)(physx::PxD6Axis::eX + i), lockedLinearDofs & (1 << i) ? physx::PxD6Motion::eLOCKED : physx::PxD6Motion::eFREE);
    joint->setMotion((physx::PxD6Axis::Enum)(physx::PxD6Axis::eTWIST + i), lockedAngularDofs & (1 << i) ? physx::PxD6Motion::eLOCKED : physx::PxD6Motion::eFREE);
  }

  return joint;
}

// Set rotational dofs from bitmask (will have been unconstrained initially).
//----------------------------------------------------------------------------------------------------------------------
void EndConstraint::lockJointAngularDofs(uint16_t angDofs)
{
  m_constraint->setMotion(physx::PxD6Axis::eTWIST,  angDofs & (1 << 0) ? physx::PxD6Motion::eLOCKED : physx::PxD6Motion::eFREE);
  m_constraint->setMotion(physx::PxD6Axis::eSWING1, angDofs & (1 << 1) ? physx::PxD6Motion::eLOCKED : physx::PxD6Motion::eFREE);
  m_constraint->setMotion(physx::PxD6Axis::eSWING2, angDofs & (1 << 2) ? physx::PxD6Motion::eLOCKED : physx::PxD6Motion::eFREE);
}

} // namespace eph
