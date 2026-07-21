#pragma once

// Per-part user data hung off a physics-rig part. Tracks the contacts the part
// accumulated during the last physics step so that behaviours can query contact
// state (contact count, impulse-weighted average normal/position/velocity,
// total impulse, collision ID), plus an application user-data pointer.
//
// Lifetime: create() attaches the data to the part through
// RigPart::setUserData (the part's user-data slot is reserved for this) and
// destroy() detaches and frees it; getFromPart() just reads the slot back, so
// it is cheap and needs no global registry.
//
// Contact feeding: a physics contact-feedback callback (not yet ported) is
// expected to call processData() once per solver contact with a non-zero
// impulse, passing the other actor/shape, the world-space contact point and
// normal and the impulse magnitude. The per-step accumulation is cleared by
// reset(), which Character already calls every frame before physics
// (Character::prePhysicsStep / disableBehaviourEffects). Until that callback
// exists, getNumContacts() always returns 0 and the "last contact" accessors
// return their initialised defaults.

#include <cstddef>
#include <cstdint>
#include <malloc.h>

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/rig/Rig.h"

namespace physx
{
class PxActor;
class PxShape;
}

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
/// User data attached to a rig part (via RigPart::setUserData).
struct RigPartUserData
{
  /// Creates the data and attaches it to the part (which must not already have one).
  static RigPartUserData* create(RigPart* part)
  {
    EPH_ASSERT(part);
    return new RigPartUserData(part);
  }

  /// Detaches the data from the part (if still attached) and frees it.
  static void destroy(RigPartUserData* data, RigPart* part)
  {
    if (!data)
      return;
    if (part && part->getUserData() == data)
    {
      part->setUserData(0);
    }
    delete data;
  }

  /// Returns the data attached to the part, or 0 if there is none.
  static RigPartUserData* getFromPart(const RigPart* part)
  {
    return part ? static_cast<RigPartUserData*>(part->getUserData()) : 0;
  }

  /// Returns the impulse-scaled average position of the last non-zero contact
  Vector3 getLastAveragePosition() const { return m_lastTotalPositionScaled / m_lastTotalImpulseMagnitude; }
  /// Returns the impulse-scaled average velocity of the last non-zero contact
  Vector3 getLastAverageVelocity() const { return m_lastTotalVelocityScaled / m_lastTotalImpulseMagnitude; }
  /// Returns the impulse-scaled average normal of the last non-zero contact
  Vector3 getLastAverageNormal() const { return m_lastTotalNormalScaled.getNormalised(); }
  /// Returns the last total impulse applied at the last non-zero contact
  const Vector3& getLastTotalImpulse() const { return m_lastTotalImpulse; }
  /// Returns the last total impulse magnitude applied at the last non-zero contact
  float getLastTotalImpulseMagnitude() const { return m_lastTotalImpulseMagnitude; }
  /// Returns the last collision ID (which persists until the next contact), which just cast from
  /// the last contacted actor. -1 if there is no info available.
  int64_t getLastCollisionID() const { return m_lastCollisionID; }
  /// Returns the number of contacts that have been recorded in the last physics step
  uint16_t getNumContacts() const { return m_numContacts; }
  /// Returns the shape for the specified contact
  physx::PxShape& getContactedShape(uint16_t contactIndex) const
  {
    EPH_ASSERT(contactIndex < m_numContacts);
    EPH_ASSERT(m_contactedShapes[contactIndex]);
    return *m_contactedShapes[contactIndex];
  }
  /// Returns a unique ID for the specified contact
  int64_t getContactedShapeID(uint16_t contactIndex) const
  {
    EPH_ASSERT(contactIndex < m_numContacts);
    EPH_ASSERT(m_contactedShapes[contactIndex]);
    return static_cast<int64_t>(reinterpret_cast<size_t>(m_contactedShapes[contactIndex]));
  }

  /// Process a single contact reported by the physics contact-feedback callback.
  void processData(
    physx::PxActor* contactedActor,
    physx::PxShape* contactedShape,
    const Vector3& point,
    const Vector3& normal,
    float impulseMagnitude);

  /// This prepares the contact info for a new update, without wiping out the old stored data
  void reset()
  {
    m_accumulating = false;
    m_numContacts = 0;
    // Note that we don't clear the last contacted etc data
  }

  /// This is called when a non-zero contact is found, and the contact data needs to be reset to
  /// accumulate it.
  void startNewContact()
  {
    m_lastTotalPositionScaled.setToZero();
    m_lastTotalNormalScaled.setToZero();
    m_lastTotalVelocityScaled.setToZero();
    m_lastTotalImpulse.setToZero();
    m_lastTotalImpulseMagnitude = 1e-10f; // avoid div by zero
    m_lastCollisionID = -1;

    m_accumulating = false;
    m_numContacts = 0;
  }

  // Data
private:
  // Once set these remain until the next non-zero-impulse contact
  Vector3  m_lastTotalPositionScaled; // scaled by m_lastTotalImpulseMagnitude
  Vector3  m_lastTotalNormalScaled;   // m_lastTotalImpulseMagnitude
  Vector3  m_lastTotalVelocityScaled; // m_lastTotalImpulseMagnitude
  Vector3  m_lastTotalImpulse;
  float    m_lastTotalImpulseMagnitude;
  int64_t  m_lastCollisionID;

  // These refer to the current update only
  physx::PxShape** m_contactedShapes;
  uint16_t         m_numContacts;
  uint16_t         m_maxNumContacts;
  bool             m_accumulating;

public:
  void*            m_appUserData;

  // Debug-draw tint for this part's contact visualisation.
  float            m_red;
  float            m_green;
  float            m_blue;
  float            m_alpha;

  // The Vector3 members require 16-byte alignment, which plain new does not
  // guarantee in 32-bit builds.
  static void* operator new(size_t size) { return _aligned_malloc(size, 16); }
  static void operator delete(void* ptr) { _aligned_free(ptr); }

private:
  RigPartUserData(RigPart* part) :
    m_contactedShapes(0),
    m_numContacts(0),
    m_maxNumContacts(1),
    m_accumulating(false),
    m_appUserData(0),
    m_red(1.0f),
    m_green(1.0f),
    m_blue(1.0f),
    m_alpha(0.3f)
  {
    EPH_ASSERT(getFromPart(part) == 0);
    part->setUserData(this);

    m_contactedShapes = new physx::PxShape*[m_maxNumContacts];
    startNewContact();
  }

  ~RigPartUserData()
  {
    delete[] m_contactedShapes;
  }
};

} // namespace eph
