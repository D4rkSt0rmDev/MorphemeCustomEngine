// Physics contact feedback: implementation of core/ContactFeedback.h.

#include "epinephrine/core/ContactFeedback.h"

#include "PxPhysicsAPI.h"

#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/RigPartUserData.h"
#include "epinephrine/rig/PhysXConversions.h"
#include "epinephrine/rig/RigPhysX.h"

namespace
{

bool s_debugDrawContacts = false;
bool s_debugDrawDetailedContacts = false;
eph::DebugInterface* s_debugInterface = 0;
eph::ContactFeedback s_contactFeedback;

// Debug-draw colours.
const eph::Vector3 kColourWhite(1.0f, 1.0f, 1.0f);
const eph::Vector3 kColourRed(1.0f, 0.0f, 0.0f);
const eph::Vector3 kColourDarkRed(0.5f, 0.0f, 0.0f);
const eph::Vector3 kColourBlue(0.0f, 0.0f, 1.0f);

// Contact points are extracted in batches of this size.
const physx::PxU32 kMaxContactPairPoints = 16;
physx::PxContactPairPoint s_contactPairPoints[kMaxContactPairPoints];

} // anonymous namespace

physx::PxClientID eph::ContactFeedback::m_ownerClientID = physx::PX_DEFAULT_CLIENT;

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// Install the callback if it isn't already installed: setting a simulation
// event callback is a per-scene global operation, so it only needs doing once
// no matter how many rigs are registered.
void ContactFeedback::initialise(physx::PxScene* physicsScene, physx::PxClientID ownerClientID)
{
  EPH_ASSERT(physicsScene);
  m_ownerClientID = ownerClientID;
  if (physicsScene->getSimulationEventCallback(ownerClientID) == 0)
  {
    physicsScene->setSimulationEventCallback(&s_contactFeedback, ownerClientID);
  }
}

//----------------------------------------------------------------------------------------------------------------------
void ContactFeedback::deinitialise(physx::PxScene* physicsScene)
{
  EPH_ASSERT(physicsScene);
  physicsScene->setSimulationEventCallback(0, m_ownerClientID);
}

//----------------------------------------------------------------------------------------------------------------------
void ContactFeedback::setUserContactHandler(UserContactHandler* handler)
{
  s_contactFeedback.m_userContactHandler = handler;
}

//----------------------------------------------------------------------------------------------------------------------
void ContactFeedback::registerRig(RigPhysX* rig)
{
  EPH_ASSERT(rig);
  const uint32_t numParts = rig->getNumParts();
  for (uint32_t i = 0; i < numParts; ++i)
  {
    RigPartPhysX* part = rig->getPartPhysX(i);
    physx::PxRigidDynamic* actor = part->getActor();
    EPH_ASSERT(actor);
    EPH_ASSERT(actor->userData == 0 || actor->userData == part);
    actor->userData = part;

    if (RigPartUserData::getFromPart(part) == 0)
    {
      RigPartUserData::create(part);
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void ContactFeedback::deregisterRig(RigPhysX* rig)
{
  EPH_ASSERT(rig);
  const uint32_t numParts = rig->getNumParts();
  for (uint32_t i = 0; i < numParts; ++i)
  {
    RigPartPhysX* part = rig->getPartPhysX(i);
    physx::PxRigidDynamic* actor = part->getActor();
    if (actor && actor->userData == part)
    {
      actor->userData = 0;
    }

    RigPartUserData* data = RigPartUserData::getFromPart(part);
    if (data)
    {
      RigPartUserData::destroy(data, part);
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
RigPart* ContactFeedback::getPartFromActor(const physx::PxActor* actor)
{
  return actor ? static_cast<RigPart*>(actor->userData) : 0;
}

//----------------------------------------------------------------------------------------------------------------------
bool ContactFeedback::getDrawContactsFlag()
{
  return s_debugDrawContacts;
}

//----------------------------------------------------------------------------------------------------------------------
void ContactFeedback::setDrawContactsFlag(bool drawEnabled)
{
  s_debugDrawContacts = drawEnabled;
}

//----------------------------------------------------------------------------------------------------------------------
bool ContactFeedback::getDrawDetailedContactsFlag()
{
  return s_debugDrawDetailedContacts;
}

//----------------------------------------------------------------------------------------------------------------------
void ContactFeedback::setDrawDetailedContactsFlag(bool drawEnabled)
{
  s_debugDrawDetailedContacts = drawEnabled;
}

//----------------------------------------------------------------------------------------------------------------------
void ContactFeedback::setDebugInterface(DebugInterface* debugInterface)
{
  s_debugInterface = debugInterface;
}

//----------------------------------------------------------------------------------------------------------------------
static void setActorsInContact(
  RigPart* part0,
  RigPart* part1,
  physx::PxRigidActor* actor0,
  physx::PxRigidActor* actor1,
  physx::PxShape* shape0,
  physx::PxShape* shape1,
  const Vector3& point,
  const Vector3& normal,
  const float impulseMagnitude)
{
  if (s_debugInterface)
  {
    const Vector3 impulse = normal * impulseMagnitude;

    if (s_debugDrawContacts)
    {
      // Contacts with no impulse are drawn in a different colour.
      s_debugInterface->drawPoint(point, 0.01f, impulseMagnitude > 0.0f ? kColourWhite : kColourRed);
    }

    if (s_debugDrawDetailedContacts && impulseMagnitude > 0.0f)
    {
      s_debugInterface->drawVector(point, normal * 0.03f, kColourWhite);
      s_debugInterface->drawVector(point, fromPxVec3(actor0->getGlobalPose().p) - point, kColourDarkRed);
      s_debugInterface->drawVector(point, fromPxVec3(actor1->getGlobalPose().p) - point, kColourDarkRed);
      s_debugInterface->drawVector(point, impulse, kColourBlue);
    }
  }

  // Only interested in active contacts; zero-impulse contacts are only passed
  // through for the debug drawing above.
  if (impulseMagnitude <= 0.0f)
  {
    return;
  }

  // Only interested in registered rig parts.
  EPH_ASSERT(part0 || part1);

  // Don't register self collision.
  if (part0 && part1 && part0->getOwningRig() == part1->getOwningRig())
  {
    return;
  }

  if (part0)
  {
    RigPartUserData* data = RigPartUserData::getFromPart(part0);
    if (data)
    {
      data->processData(actor1, shape1, point, normal, impulseMagnitude);
    }
  }
  if (part1)
  {
    RigPartUserData* data = RigPartUserData::getFromPart(part1);
    if (data)
    {
      data->processData(actor0, shape0, point, -normal, impulseMagnitude);
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void ContactFeedback::onContact(
  const physx::PxContactPairHeader& pairHeader,
  const physx::PxContactPair* pairs,
  physx::PxU32 nbPairs)
{
  if (m_userContactHandler)
  {
    m_userContactHandler->onContact(pairHeader, pairs, nbPairs);
  }

  if (pairHeader.flags &
      (physx::PxContactPairHeaderFlag::eREMOVED_ACTOR_0 | physx::PxContactPairHeaderFlag::eREMOVED_ACTOR_1))
  {
    return;
  }

  physx::PxRigidActor* actor0 = pairHeader.actors[0];
  physx::PxRigidActor* actor1 = pairHeader.actors[1];

  // Resolve the owning rig parts once: they are constant for the whole header.
  RigPart* part0 = getPartFromActor(actor0);
  RigPart* part1 = getPartFromActor(actor1);

  // Don't do the loop unless we would do something.
  if (!part0 && !part1 && !m_userContactHandler)
  {
    return;
  }

  const bool drawingZeroImpulseContacts =
    s_debugInterface && (s_debugDrawContacts || s_debugDrawDetailedContacts);

  for (physx::PxU32 iPair = 0; iPair != nbPairs; ++iPair)
  {
    const physx::PxContactPair& pair = pairs[iPair];
    // Skip deleted shapes.
    if (pair.flags & (physx::PxContactPairFlag::eREMOVED_SHAPE_0 | physx::PxContactPairFlag::eREMOVED_SHAPE_1))
    {
      continue;
    }

    const physx::PxU32 numPairPoints = pair.extractContacts(s_contactPairPoints, kMaxContactPairPoints);

    for (physx::PxU32 iContact = 0; iContact != numPairPoints; ++iContact)
    {
      const physx::PxContactPairPoint& contactPairPoint = s_contactPairPoints[iContact];
      const Vector3 normal = fromPxVec3(contactPairPoint.normal);
      const float impulseMagnitude = contactPairPoint.impulse.magnitude();
      // Zero-impulse contacts are only used for drawing, so avoid the call
      // overhead when debug drawing is off.
      if (impulseMagnitude == 0.0f && !drawingZeroImpulseContacts)
      {
        continue;
      }
      EPH_ASSERT(impulseMagnitude >= 0.0f);
      const Vector3 point = fromPxVec3(contactPairPoint.position);
      physx::PxShape* shape0 = pair.shapes[0];
      physx::PxShape* shape1 = pair.shapes[1];

      if (part0 || part1)
      {
        setActorsInContact(part0, part1, actor0, actor1, shape0, shape1, point, normal, impulseMagnitude);
      }
    }
  }
}

} // namespace eph
