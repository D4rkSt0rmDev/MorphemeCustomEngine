#pragma once

// End constraint: constrains a hand or foot to another object or the world
// through a six-dof constraint. Creation and destruction are driven by
// proximity and orientation thresholds with hysteresis; while held, the
// constraint frame blends from the current pose towards the desired one and
// the inertia of the limb end parts is temporarily increased to reduce
// jitter.

#include <cstdint>

#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/LimbTransforms.h"

namespace physx
{
class PxRigidActor;
class PxD6Joint;
}

namespace eph
{

class Limb;
class RigPart;
class DimensionalScaling;

//----------------------------------------------------------------------------------------------------------------------
/// Constrains a hand or foot to another object or the world.
//----------------------------------------------------------------------------------------------------------------------
class EndConstraint
{
  friend class Limb;

public:

  enum GrabBlendMode
  {
    GC_BLEND_TIMED,       // Always blend over a fixed amount of time.
    GC_BLEND_PROPORTION   // Always blend halfway towards target.
  };

  void update(float dt, DebugInterface* pDebugDrawInst);
  void disable();

  // Configuring the constraint.
  // shape id >=  0: specific dynamic or static actor
  // shape id <= -1: constrain with "virtual" edge, i.e. world.
  void setDesiredTransformWs(const HandFootTransform& desTM, int64_t shapeID);
  void setSeparationThresholds(float posMin, float posMax, float angMin, float angMax);
  void setLockedDofs(uint16_t linearDofs, uint16_t angularDofs) { m_lockedLinearDofs = linearDofs; m_lockedAngularDofs = angularDofs; };
  void disableCollisions(bool collide) { m_disableCollisions = collide; };
  void doConstrain(bool constrain) { m_doConstrain = constrain; };
  void constrainOnContact(bool constrain) { m_constrainOnContact = constrain; };
  void useCheatForces(bool doUse) { m_useCheatForces = doUse; };

  // Getters.
  bool isConstrained() const { return m_constraint != 0; };

protected:

  void initialize(Limb* limb);

  void createConstraint(
    physx::PxRigidActor* endPartActor,
    const Matrix34& constraintInEndPartFrame,
    physx::PxRigidActor* objectActor,
    const Matrix34& constraintInObjectFrame);

  physx::PxD6Joint* createJoint(
    physx::PxRigidActor* actor1,
    physx::PxRigidActor* actor2,
    const Matrix34& pose1,
    const Matrix34& pose2,
    uint16_t lockedLinearDofs,
    uint16_t lockedAngularDofs);

  void lockJointAngularDofs(uint16_t lockedAngularDofs);

  void removeConstraint();
  void disableCollisions();
  void resetCollisions();

  physx::PxRigidActor* getContactedActor();
  RigPart* getRootPart();
  RigPart* getEndPart();

  // Return positional and rotational error between end part and desired TM (meters and radians respectively).
  void getConstraintDistance(
    float& positionErr,
    float& rotationErr,
    bool   objectActorIsDynamic,
    float  timeDelta,
    Vector3& closestPointOffset);

  // Checks whether target actor is in range for making constraint.
  bool checkConstrainability(float positionErr);

  // For blending constraint TM from current pose to target pose.
  void blendToDesiredOrientation(float dt, Matrix34& blendTM);
  void blendToDesiredPosition(float dt, Matrix34& blendTM);

  void applyHelperForce(
    bool  desiredInActorSpace,
    float angErr,
    DebugInterface* pDebugDrawInst);

  void debugDraw(
    const Matrix34& controlledTM,
    const Matrix34& currentDesired,
    physx::PxRigidActor* otherActor,
    DebugInterface* pDebugDrawInst,
    const DimensionalScaling& dimensionalScaling);

  // Put Vector3 etc etc for alignment.
  Vector3 m_up;                         // Opposite to gravity.
  HandFootTransform m_desiredHandTM;    // Joint will enforce this hand orientation (assuming other actor is "fixed").

  int64_t m_targetShapeID;              // A shape to try connecting to.
  physx::PxD6Joint* m_constraint;       // The actual underlying physics constraint.

  bool m_collisionsWereModified;        // For resetting the collisions if they were disabled at joint creation.
  bool m_originalCollisionFlag;
  uint32_t m_originalCollisionPairFlag; // 0 means there was no explicit pairFlag defined when collisions were disabled.

  physx::PxRigidActor* m_constrainedActor; // The other actor when joint has been created (0 otherwise).
  Limb* m_limb;                         // Stored pointer to limb, wants access to private members, hence declared friend in limb.

  float m_posConstrainedDuration;
  float m_rotConstrainedDuration;
  float m_moveToJointPosFraction;

  // Authored inertia of the two last limb parts, cached the first time the hold
  // multiplier is applied so it can be restored when the constraint is removed.
  Vector3 m_originalEndInertia;
  Vector3 m_originalSecondLastInertia;
  bool m_holdInertiaActive;

  // Constraint parameters, passed in through API.
  float m_createDistance;
  float m_destroyDistance;
  float m_startOrientationAngle;
  float m_stopOrientationAngle;
  bool m_constrainOnContact;
  uint16_t m_lockedLinearDofs;   // Bitmask toggling individual dofs.
  uint16_t m_lockedAngularDofs;  // Bitmask toggling individual dofs.
  bool m_doConstrain;            // Toggle constraint creation.
  bool m_disableCollisions;      // Collisions between constrained actors.
  bool m_useCheatForces;
}; // EndConstraint

//----------------------------------------------------------------------------------------------------------------------
// Inline implementations
//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void EndConstraint::setSeparationThresholds(float posMin, float posMax, float angMin, float angMax)
{
  m_createDistance = posMin;
  m_destroyDistance = posMax;
  m_startOrientationAngle = angMin;
  m_stopOrientationAngle = angMax;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void EndConstraint::disable()
{
  if (m_constraint != 0)
  {
    removeConstraint();
    resetCollisions();
  }
};

} // namespace eph
