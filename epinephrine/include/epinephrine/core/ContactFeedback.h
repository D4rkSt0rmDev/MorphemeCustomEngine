#pragma once

// Physics contact feedback: a PhysX simulation-event callback that routes
// solver contacts into the per-part user data (core/RigPartUserData.h) so
// limbs can query what they hit during the last physics step.
//
// Wiring:
//  - initialise() installs a single shared callback instance on the scene
//    (a no-op if one is already installed for that client).
//  - registerRig() marks a rig's parts as contact-tracked: it stores the
//    part pointer in each part actor's user data (actor->userData is unused
//    anywhere else in this codebase) and attaches a RigPartUserData to every
//    part that lacks one. deregisterRig() reverses both and must be called
//    before the rig is torn down.
//  - During the simulation step, onContact() extracts every contact point
//    with a non-zero impulse and feeds RigPartUserData::processData() on
//    each tracked part involved (both parts for inter-rig contacts),
//    skipping contacts between parts of the same rig.
//
// The scene must request contact reports for the callback to fire: the
// filter shader pair flags need PxPairFlag::eNOTIFY_TOUCH_FOUND |
// PxPairFlag::eNOTIFY_TOUCH_PERSISTS | PxPairFlag::eNOTIFY_CONTACT_POINTS on
// top of PxPairFlag::eCONTACT_DEFAULT (which already enables contact solving,
// so extracted contact points carry impulses).
//
// An optional UserContactHandler can be installed so the application also
// receives the raw contact stream, and an optional DebugInterface plus the
// draw flags visualises contact points, normals and impulses.

#include "PxClient.h"
#include "PxSimulationEventCallback.h"

namespace physx
{
class PxScene;
}

namespace eph
{

class DebugInterface;
class RigPart;
class RigPhysX;

//----------------------------------------------------------------------------------------------------------------------
/// Interface so the application can register its own handler for the
/// collisions that are reported to the physics contact feedback.
class UserContactHandler
{
public:

  virtual ~UserContactHandler() {}

  /// Called when there is an active contact (raw pass-through of the solver report).
  virtual void onContact(
    const physx::PxContactPairHeader& pairHeader,
    const physx::PxContactPair*       pairs,
    physx::PxU32                      nbPairs) = 0;
};

//----------------------------------------------------------------------------------------------------------------------
// Simulation-event callback that feeds solver contacts into the per-part
// user data of registered rigs.
class ContactFeedback : public physx::PxSimulationEventCallback
{
public:
  /// Installs the shared callback instance on the scene if none is installed
  /// yet. See the PhysX documentation for ownerClientID/client behaviour bits.
  static void initialise(physx::PxScene* physicsScene, physx::PxClientID ownerClientID);
  /// Removes the callback from the scene.
  static void deinitialise(physx::PxScene* physicsScene);

  /// Installs the application-level contact handler (0 to clear).
  static void setUserContactHandler(UserContactHandler* handler);

  /// Marks every part of the rig as contact-tracked: stores the part in its
  /// actor's user data and attaches a RigPartUserData to parts that lack one.
  /// Call before the rig starts colliding.
  static void registerRig(RigPhysX* rig);
  /// Undoes registerRig(): clears the actor user data of the rig's parts and
  /// frees the RigPartUserData attached to them. Call before rig teardown.
  static void deregisterRig(RigPhysX* rig);

  /// Returns the registered rig part that owns the actor, or 0 if the actor
  /// is not a registered part actor.
  static RigPart* getPartFromActor(const physx::PxActor* actor);

  // Debug draw.
  static bool getDrawContactsFlag();
  static void setDrawContactsFlag(bool drawEnabled);
  static bool getDrawDetailedContactsFlag();
  static void setDrawDetailedContactsFlag(bool drawEnabled);
  /// Debug geometry output used when the draw flags are set (no drawing if 0).
  static void setDebugInterface(DebugInterface* debugInterface);

protected:
  UserContactHandler* m_userContactHandler = nullptr;
  static physx::PxClientID m_ownerClientID;

  void onContact(
    const physx::PxContactPairHeader& pairHeader,
    const physx::PxContactPair* pairs,
    physx::PxU32 nbPairs) override;

  void onConstraintBreak(physx::PxConstraintInfo*, physx::PxU32) override {}
  void onWake(physx::PxActor**, physx::PxU32) override {}
  void onSleep(physx::PxActor**, physx::PxU32) override {}
  void onTrigger(physx::PxTriggerPair*, physx::PxU32) override {}
  void onAdvance(const physx::PxRigidBody* const*, const physx::PxTransform*, physx::PxU32) override {}
};

} // namespace eph
