#pragma once

// Shared POD types used by the behaviour network modules (ported from the
// behaviour library's Types). These are plain data structs with the blending
// operators the junction combiners need. The debug control amounts are kept
// unconditionally (the reference only compiled them in debug builds).

#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/DimensionalScaling.h"
#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Matrix34.h"
#include "epinephrine/math/MathUtils.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// Network-wide constants (from the network definition).
struct NetworkConstants
{
  enum
  {
    rigMaxNumPartsPerLimb = 10,
    networkMaxNumLimbs = 6,
    networkMaxNumLegs = 2,
    networkMaxNumSpines = 1,
    networkMaxNumHeads = 1,
    networkMaxNumArms = 2,
  };
};

//----------------------------------------------------------------------------------------------------------------------
// Low memory structure containing the most important features of the state of a
// (roughly spherical) body.
struct DynamicState
{
  Vector3 positionTimesMass;
  Vector3 momentum;
  Vector3 angularMomentum; ///< approximate since it scales by mass, so assumes fixed width
  float mass;

  DynamicState(float mass = 1.0f);
  void setPosition(const Vector3& position);
  void setVelocity(const Vector3& velocity);
  void setAngularVelocity(const Vector3& angularVelocity);
  Vector3 getPosition() const;
  Vector3 getVelocity() const;
  Vector3 getAngularVelocity() const;

  EPH_INLINE void operator*=(const float fVal)
  {
    positionTimesMass *= fVal;
    momentum *= fVal;
    angularMomentum *= fVal;
    mass *= fVal;
  }

  EPH_INLINE DynamicState operator*(const float fVal) const
  {
    DynamicState result;
    result.positionTimesMass = positionTimesMass * fVal;
    result.momentum = momentum * fVal;
    result.angularMomentum = angularMomentum * fVal;
    result.mass = mass * fVal;
    return result;
  }

  EPH_INLINE void operator+=(const DynamicState& rhs)
  {
    positionTimesMass += rhs.positionTimesMass;
    momentum += rhs.momentum;
    angularMomentum += rhs.angularMomentum;
    mass += rhs.mass;
  }

  EPH_INLINE DynamicState operator+(const DynamicState& rhs) const
  {
    DynamicState result;
    result.positionTimesMass = positionTimesMass + rhs.positionTimesMass;
    result.momentum = momentum + rhs.momentum;
    result.angularMomentum = angularMomentum + rhs.angularMomentum;
    result.mass = mass + rhs.mass;
    return result;
  }
};

//----------------------------------------------------------------------------------------------------------------------
// Used for each limb handle, e.g. the end, the root and the base (eg shoulder).
struct LimbHandleData
{
  Vector3 velocity;
  Vector3 angularVelocity;
  int64_t lastCollisionID;  ///< Cast from pointer
  bool isCollidingWithWorld;

  LimbHandleData() :
    velocity(Vector3::InitZero),
    angularVelocity(Vector3::InitZero),
    lastCollisionID(0),
    isCollidingWithWorld(0)
  {
  }

  LimbHandleData(const Vector3& v, const Vector3& angVel, bool colliding, int64_t collisionId) :
    velocity(v),
    angularVelocity(angVel),
    lastCollisionID(collisionId),
    isCollidingWithWorld(colliding)
  {
  }
};

//----------------------------------------------------------------------------------------------------------------------
struct ContactInfo
{
  Vector3 lastVelocity;  ///< velocity of contacted part at contact, last observed velocity if contact has parted
  Vector3 lastPosition;  ///< position of contacted part at contact, last observed position if contact has parted
  Vector3 lastNormal;    ///< normal of contacted part at contact, last observed normal if contact has parted
  Vector3 lastForce;     ///< relative force at contact, last observed if contact has parted
  bool inContact;        ///< True if currently in contact

  EPH_INLINE void postCombine()
  {
    lastNormal.normalise();
  }
};

//----------------------------------------------------------------------------------------------------------------------
struct BodyState
{
  Vector3 position;
  Vector3 velocity;
  Vector3 acceleration;
  float mass;
  float accSqr;

  EPH_INLINE void operator*=(const float fVal)
  {
    position *= fVal;
    velocity *= fVal;
    acceleration *= fVal;
    mass *= fVal;
    accSqr *= fVal;
  }

  EPH_INLINE BodyState operator*(const float fVal) const
  {
    BodyState result;
    result.position = position * fVal;
    result.velocity = velocity * fVal;
    result.acceleration = acceleration * fVal;
    result.mass = mass * fVal;
    result.accSqr = accSqr * fVal;
    return result;
  }

  EPH_INLINE void operator+=(const BodyState& rhs)
  {
    position += rhs.position;
    velocity += rhs.velocity;
    acceleration += rhs.acceleration;
    mass += rhs.mass;
    accSqr += rhs.accSqr;
  }

  EPH_INLINE BodyState operator+(const BodyState& rhs) const
  {
    BodyState result;
    result.position = position + rhs.position;
    result.velocity = velocity + rhs.velocity;
    result.acceleration = acceleration + rhs.acceleration;
    result.mass = mass + rhs.mass;
    result.accSqr = accSqr + rhs.accSqr;
    return result;
  }
};

//----------------------------------------------------------------------------------------------------------------------
// A quite pure meaning of the state of a rigid body, ie its position, orientation
// and their differentials.
struct State
{
  Matrix34 matrix;
  Vector3 velocity;
  Vector3 angularVelocity;

  EPH_INLINE void operator*=(const float fVal)
  {
    matrix *= fVal;
    velocity *= fVal;
    angularVelocity *= fVal;
  }

  EPH_INLINE State operator*(const float fVal) const
  {
    State result;
    result.matrix = matrix * fVal;
    result.velocity = velocity * fVal;
    result.angularVelocity = angularVelocity * fVal;
    return result;
  }

  EPH_INLINE void operator+=(const State& rhs)
  {
    matrix += rhs.matrix;
    velocity += rhs.velocity;
    angularVelocity += rhs.angularVelocity;
  }

  EPH_INLINE State operator+(const State& rhs) const
  {
    State result;
    result.matrix = matrix + rhs.matrix;
    result.velocity = velocity + rhs.velocity;
    result.angularVelocity = angularVelocity + rhs.angularVelocity;
    return result;
  }
};

//----------------------------------------------------------------------------------------------------------------------
struct PoseData
{
  Matrix34 poseEndRelativeToRoot;           ///< Transform of the end relative to the root
  Vector3 poseEndRelativeToRootVelocity;    ///< velocity of the end minus the velocity of the root
  Vector3 poseEndRelativeToRootAngularVelocity; ///< Angular velocity of the end minus the angular velocity of the root
  float stiffnessScale;                     ///< Multiplier used to scale normalStiffness.
  float dampingRatioScale;                  ///< Multiplier used to scale dampingRatio.
  float driveCompensationScale;             ///< Multiplier used to scale normalDriveCompensation.
  float gravityCompensation;                ///< Gravity compensation (defaults to 1)
  float strengthReductionTowardsEnd;        ///< Small values result in the end joint being as strong as the base joint.

  /// Constructor will set everything to sensible defaults or zero
  PoseData();

  EPH_INLINE void operator*=(const float fVal)
  {
    poseEndRelativeToRoot *= fVal;
    poseEndRelativeToRootVelocity *= fVal;
    poseEndRelativeToRootAngularVelocity *= fVal;
    stiffnessScale *= fVal;
    dampingRatioScale *= fVal;
    driveCompensationScale *= fVal;
    gravityCompensation *= fVal;
    strengthReductionTowardsEnd *= fVal;
  }

  EPH_INLINE PoseData operator*(const float fVal) const
  {
    PoseData result;
    result.poseEndRelativeToRoot = poseEndRelativeToRoot * fVal;
    result.poseEndRelativeToRootVelocity = poseEndRelativeToRootVelocity * fVal;
    result.poseEndRelativeToRootAngularVelocity = poseEndRelativeToRootAngularVelocity * fVal;
    result.stiffnessScale = stiffnessScale * fVal;
    result.dampingRatioScale = dampingRatioScale * fVal;
    result.driveCompensationScale = driveCompensationScale * fVal;
    result.gravityCompensation = gravityCompensation * fVal;
    result.strengthReductionTowardsEnd = strengthReductionTowardsEnd * fVal;
    return result;
  }

  EPH_INLINE void operator+=(const PoseData& rhs)
  {
    poseEndRelativeToRoot += rhs.poseEndRelativeToRoot;
    poseEndRelativeToRootVelocity += rhs.poseEndRelativeToRootVelocity;
    poseEndRelativeToRootAngularVelocity += rhs.poseEndRelativeToRootAngularVelocity;
    stiffnessScale += rhs.stiffnessScale;
    dampingRatioScale += rhs.dampingRatioScale;
    driveCompensationScale += rhs.driveCompensationScale;
    gravityCompensation += rhs.gravityCompensation;
    strengthReductionTowardsEnd += rhs.strengthReductionTowardsEnd;
  }

  EPH_INLINE PoseData operator+(const PoseData& rhs) const
  {
    PoseData result;
    result.poseEndRelativeToRoot = poseEndRelativeToRoot + rhs.poseEndRelativeToRoot;
    result.poseEndRelativeToRootVelocity = poseEndRelativeToRootVelocity + rhs.poseEndRelativeToRootVelocity;
    result.poseEndRelativeToRootAngularVelocity =
      poseEndRelativeToRootAngularVelocity + rhs.poseEndRelativeToRootAngularVelocity;
    result.stiffnessScale = stiffnessScale + rhs.stiffnessScale;
    result.dampingRatioScale = dampingRatioScale + rhs.dampingRatioScale;
    result.driveCompensationScale = driveCompensationScale + rhs.driveCompensationScale;
    result.gravityCompensation = gravityCompensation + rhs.gravityCompensation;
    result.strengthReductionTowardsEnd = strengthReductionTowardsEnd + rhs.strengthReductionTowardsEnd;
    return result;
  }

  EPH_INLINE void postCombine()
  {
    poseEndRelativeToRoot.orthonormalise();
  }
};

//----------------------------------------------------------------------------------------------------------------------
// Request for a rotation (ie a delta from the current orientation), with an optional
// imminence. The imminence is the reciprocal of the time period in which the request
// needs to get done, and affects where the motion occurs, high is higher in the body.
struct RotationRequest
{
  Vector3 rotation;  ///< Rotation (length is radians) is in world space

  LimbControlAmounts debugControlAmounts;

  float imminence;
  float stiffnessScale;
  float passOnAmount;  ///< 0 means receiver passes none further, 1 means pass default amount down, inf means pass all down

  /// Note that the imminence must be set prior to use
  RotationRequest();
  RotationRequest(const Vector3& rotation, const DimensionalScaling dimensionalScaling);

  EPH_INLINE void operator*=(const float fVal)
  {
    rotation *= fVal;
    debugControlAmounts *= fVal;
    imminence *= fVal;
    stiffnessScale *= fVal;
    passOnAmount *= fVal;
  }

  EPH_INLINE RotationRequest operator*(const float fVal) const
  {
    RotationRequest result;
    result.rotation = rotation * fVal;
    result.debugControlAmounts = debugControlAmounts * fVal;
    result.imminence = imminence * fVal;
    result.stiffnessScale = stiffnessScale * fVal;
    result.passOnAmount = passOnAmount * fVal;
    return result;
  }

  EPH_INLINE void operator+=(const RotationRequest& rhs)
  {
    rotation += rhs.rotation;
    debugControlAmounts += rhs.debugControlAmounts;
    imminence += rhs.imminence;
    stiffnessScale += rhs.stiffnessScale;
    passOnAmount += rhs.passOnAmount;
  }

  EPH_INLINE RotationRequest operator+(const RotationRequest& rhs) const
  {
    RotationRequest result;
    result.rotation = rotation + rhs.rotation;
    result.debugControlAmounts = debugControlAmounts + rhs.debugControlAmounts;
    result.imminence = imminence + rhs.imminence;
    result.stiffnessScale = stiffnessScale + rhs.stiffnessScale;
    result.passOnAmount = passOnAmount + rhs.passOnAmount;
    return result;
  }
};

//----------------------------------------------------------------------------------------------------------------------
// Request for a translation (ie a delta from the current position), with an optional
// imminence. The imminence is the reciprocal of the time period in which the request
// needs to get done, and affects where the motion occurs, high is higher in the body.
struct TranslationRequest
{
  Vector3 translation;  ///< the change from current position of the area you are requesting (e.g. the upper body)

  LimbControlAmounts debugControlAmounts;

  float imminence;    ///< 1 divided by the time period in which the request needs to be fulfilled
  float stiffnessScale;
  float passOnAmount; ///< 0 means receiver passes none further, 1 means pass default amount down, inf means pass all down

  /// Note that the imminence must be set prior to use
  TranslationRequest();
  TranslationRequest(const Vector3& translation, const DimensionalScaling dimensionalScaling);

  EPH_INLINE void operator*=(const float fVal)
  {
    translation *= fVal;
    debugControlAmounts *= fVal;
    imminence *= fVal;
    stiffnessScale *= fVal;
    passOnAmount *= fVal;
  }

  EPH_INLINE TranslationRequest operator*(const float fVal) const
  {
    TranslationRequest result;
    result.translation = translation * fVal;
    result.debugControlAmounts = debugControlAmounts * fVal;
    result.imminence = imminence * fVal;
    result.stiffnessScale = stiffnessScale * fVal;
    result.passOnAmount = passOnAmount * fVal;
    return result;
  }

  EPH_INLINE void operator+=(const TranslationRequest& rhs)
  {
    translation += rhs.translation;
    debugControlAmounts += rhs.debugControlAmounts;
    imminence += rhs.imminence;
    stiffnessScale += rhs.stiffnessScale;
    passOnAmount += rhs.passOnAmount;
  }

  EPH_INLINE TranslationRequest operator+(const TranslationRequest& rhs) const
  {
    TranslationRequest result;
    result.translation = translation + rhs.translation;
    result.debugControlAmounts = debugControlAmounts + rhs.debugControlAmounts;
    result.imminence = imminence + rhs.imminence;
    result.stiffnessScale = stiffnessScale + rhs.stiffnessScale;
    result.passOnAmount = passOnAmount + rhs.passOnAmount;
    return result;
  }
};

//----------------------------------------------------------------------------------------------------------------------
// Used for choosing the weight to apply requests.
struct ProcessRequest
{
  float imminence;      ///< same as input imminence, to be passed into any motion requests
  float importance;     ///< importance of any motion requests
  float stiffnessScale; ///< scalar to optionally apply to the control stiffness for imminent targets

  // Stores values to optionally use and returns importance for this controller
  // importance:       importance of inbound request, or 1 when generating new control
  // imminence:        imminence of constraint (1/time to event)
  // controlStiffness: stiffness of control if controller used fully
  // passOnAmount:     0 means receiver passes none further, 1 means pass default amount down, inf means pass all down
  // minStiffness:     minimum stiffness, any constraint that requires less than this does nothing
  // maxStiffness:     maximum stiffness, any constraint that requires more won't be fully met
  float processRequest(
    float importance, float imminence, float controlStiffness,
    float passOnAmount = 1.0f, float minStiffness = 0.0f, float maxStiffness = 10000000.0f);

  EPH_INLINE void operator*=(const float fVal)
  {
    imminence *= fVal;
    importance *= fVal;
    stiffnessScale *= fVal;
  }

  EPH_INLINE ProcessRequest operator*(const float fVal) const
  {
    ProcessRequest result;
    result.imminence = imminence * fVal;
    result.importance = importance * fVal;
    result.stiffnessScale = stiffnessScale * fVal;
    return result;
  }

  EPH_INLINE void operator+=(const ProcessRequest& rhs)
  {
    imminence += rhs.imminence;
    importance += rhs.importance;
    stiffnessScale += rhs.stiffnessScale;
  }

  EPH_INLINE ProcessRequest operator+(const ProcessRequest& rhs) const
  {
    ProcessRequest result;
    result.imminence = imminence + rhs.imminence;
    result.importance = importance + rhs.importance;
    result.stiffnessScale = stiffnessScale + rhs.stiffnessScale;
    return result;
  }
};

//----------------------------------------------------------------------------------------------------------------------
// Request an orientation change towards a (look) target, and an optional imminence.
// The imminence is the reciprocal of the time period in which the request needs to get done,
// and affects where the motion occurs, high is higher in the body.
struct TargetRequest
{
  Vector3 target;  /// the target position for the area you are requesting (e.g. to the head point)

  LimbControlAmounts debugControlAmounts;

  float imminence;    /// 1 divided by the time period in which the request needs to be fulfilled
  float stiffnessScale;
  float passOnAmount; ///< 0 means receiver passes none further, 1 means pass default amount down, inf means pass all down
  float lookOutOfRangeWeight; ///< 0 means he won't try and look at targets out of range, 1 means full range

  /// Note that the imminence must be set prior to use
  TargetRequest();
  TargetRequest(const Vector3& target, const DimensionalScaling dimensionalScaling);

  EPH_INLINE void operator*=(const float fVal)
  {
    target *= fVal;
    debugControlAmounts *= fVal;
    imminence *= fVal;
    stiffnessScale *= fVal;
    passOnAmount *= fVal;
    lookOutOfRangeWeight *= fVal;
  }

  EPH_INLINE TargetRequest operator*(const float fVal) const
  {
    TargetRequest result;
    result.target = target * fVal;
    result.debugControlAmounts = debugControlAmounts * fVal;
    result.imminence = imminence * fVal;
    result.stiffnessScale = stiffnessScale * fVal;
    result.passOnAmount = passOnAmount * fVal;
    result.lookOutOfRangeWeight = lookOutOfRangeWeight * fVal;
    return result;
  }

  EPH_INLINE void operator+=(const TargetRequest& rhs)
  {
    target += rhs.target;
    debugControlAmounts += rhs.debugControlAmounts;
    imminence += rhs.imminence;
    stiffnessScale += rhs.stiffnessScale;
    passOnAmount += rhs.passOnAmount;
    lookOutOfRangeWeight += rhs.lookOutOfRangeWeight;
  }

  EPH_INLINE TargetRequest operator+(const TargetRequest& rhs) const
  {
    TargetRequest result;
    result.target = target + rhs.target;
    result.debugControlAmounts = debugControlAmounts + rhs.debugControlAmounts;
    result.imminence = imminence + rhs.imminence;
    result.stiffnessScale = stiffnessScale + rhs.stiffnessScale;
    result.passOnAmount = passOnAmount + rhs.passOnAmount;
    result.lookOutOfRangeWeight = lookOutOfRangeWeight + rhs.lookOutOfRangeWeight;
    return result;
  }
};

//----------------------------------------------------------------------------------------------------------------------
// Request for a direction change that would align a reference direction with a world space
// direction, and an optional imminence. The imminence is the reciprocal of the time period in
// which the request needs to get done, and affects where the motion occurs, high is higher in
// the body.
struct DirectionRequest
{
  Vector3 controlDirLocal;  /// the direction in local coordinates of the body to be orienting
  Vector3 referenceDirWorld;  /// the direction to be orienting to, wrt the frame that the body matrix is expressed in

  LimbControlAmounts debugControlAmounts;

  float imminence;    /// 1 divided by the time period in which the request needs to be fulfilled
  float stiffnessScale;
  float passOnAmount; ///< 0 means receiver passes none further, 1 means pass default amount down, inf means pass all down

  /// Note that the imminence must be set prior to use
  DirectionRequest();
  DirectionRequest(
    const Vector3& controlLocal, const Vector3& referenceWorld, const DimensionalScaling dimensionalScaling);

  EPH_INLINE void operator*=(const float fVal)
  {
    controlDirLocal *= fVal;
    referenceDirWorld *= fVal;
    debugControlAmounts *= fVal;
    imminence *= fVal;
    stiffnessScale *= fVal;
    passOnAmount *= fVal;
  }

  EPH_INLINE DirectionRequest operator*(const float fVal) const
  {
    DirectionRequest result;
    result.controlDirLocal = controlDirLocal * fVal;
    result.referenceDirWorld = referenceDirWorld * fVal;
    result.debugControlAmounts = debugControlAmounts * fVal;
    result.imminence = imminence * fVal;
    result.stiffnessScale = stiffnessScale * fVal;
    result.passOnAmount = passOnAmount * fVal;
    return result;
  }

  EPH_INLINE void operator+=(const DirectionRequest& rhs)
  {
    controlDirLocal += rhs.controlDirLocal;
    referenceDirWorld += rhs.referenceDirWorld;
    debugControlAmounts += rhs.debugControlAmounts;
    imminence += rhs.imminence;
    stiffnessScale += rhs.stiffnessScale;
    passOnAmount += rhs.passOnAmount;
  }

  EPH_INLINE DirectionRequest operator+(const DirectionRequest& rhs) const
  {
    DirectionRequest result;
    result.controlDirLocal = controlDirLocal + rhs.controlDirLocal;
    result.referenceDirWorld = referenceDirWorld + rhs.referenceDirWorld;
    result.debugControlAmounts = debugControlAmounts + rhs.debugControlAmounts;
    result.imminence = imminence + rhs.imminence;
    result.stiffnessScale = stiffnessScale + rhs.stiffnessScale;
    result.passOnAmount = passOnAmount + rhs.passOnAmount;
    return result;
  }
};

//----------------------------------------------------------------------------------------------------------------------
// Describes how the constraint between an end-effector and a physics actor behaves.
struct EndConstraintControl
{
  HandFootTransform desiredTM;  ///< Desired pose of the end-effector in world space.

  int64_t targetShapeID;  ///< Cast from pointer to physics actor.

  float createDistance;         ///< Distance between endEff and target at which constraint is created.
  float destroyDistance;        ///< Distance between endEff and target at which constraint is destroyed.
  float startOrientationAngle;  ///< Angular distance between endEff and target orientation to start locking orientation.
  float stopOrientationAngle;   ///< Angular distance between endEff and target orientation to stop locking orientation.

  uint16_t lockedLinearDofs;    ///< Bitmask specifying linear dofs locked by constraint.
  uint16_t lockedAngularDofs;   ///< Bitmask specifying angular dofs locked by constraint.

  bool disableCollisions;       ///< Toggle collisions between end-effector and constrainee.
  bool constrainOnContact;      ///< Allow constraining of end-effector to any physical actor it is in contact with.
  bool useCheatForces;          ///< Assist hand positioning and chest orientation with helper forces.
  bool disableAngularDofsUntilHanging; ///< Wait until hanging vertically before locking the angular dofs

  /// Default construction initialises to the authored defaults (unit dimensional scaling).
  EndConstraintControl();

  void initialise(const DimensionalScaling& scaling);
  /// Set the desired orientation of the end-effector in world space.
  void setDesiredOrientation(Matrix34& desTM);
  /// Provide a pointer (cast to int) to the object to constrain to.
  void setTargetShapeID(int64_t shapeID);
  /// Disable collisions between end-effector and constrainee.
  void setDisableCollisions(bool disable);
};

//----------------------------------------------------------------------------------------------------------------------
// A moving point (position + velocity), optionally with a surface normal (e.g. a contact/aim
// point on a hazard). Ported from the SpatialTarget type.
struct SpatialTarget
{
  Vector3 position{Vector3::InitZero};
  Vector3 velocity{Vector3::InitZero};
  Vector3 normal{Vector3::InitZero};

  SpatialTarget() = default;
  SpatialTarget(const Vector3& pos, const Vector3& vel) : position(pos), velocity(vel) {}
};

//----------------------------------------------------------------------------------------------------------------------
// Per-leg state fed up to BraceChooser to decide which leg(s) should brace (ported from the
// BraceState type).
struct BraceState
{
  Vector3 error{Vector3::InitZero}; ///< how far the leg's current placement is from where it wants to brace
  float mass = 0.0f;
};

} // namespace eph
