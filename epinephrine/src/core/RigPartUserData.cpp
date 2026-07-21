// RigPartUserData implementation: accumulation of the contacts reported by the
// physics contact-feedback callback into impulse-weighted averages.

#include "epinephrine/core/RigPartUserData.h"

#include <cstring>

#include "PxActor.h"
#include "PxRigidBody.h"
#include "PxShape.h"

#include "epinephrine/rig/PhysXConversions.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void RigPartUserData::processData(
  physx::PxActor* contactedActor,
  physx::PxShape* contactedShape,
  const Vector3& point,
  const Vector3& normal,
  float impulseMagnitude)
{
  EPH_ASSERT(contactedActor);
  if (!m_accumulating)
  {
    startNewContact();
  }

  const Vector3 impulse = normal * impulseMagnitude;

  // Linear velocity of the contacted body (zero for static actors).
  const physx::PxRigidBody* contactedBody = contactedActor->is<physx::PxRigidBody>();
  const Vector3 contactedVelocity =
    contactedBody ? fromPxVec3(contactedBody->getLinearVelocity()) : Vector3(Vector3::InitZero);

  m_accumulating = true;
  m_lastTotalImpulseMagnitude += impulseMagnitude;
  m_lastTotalImpulse += impulse;
  m_lastTotalPositionScaled += point * impulseMagnitude;
  m_lastTotalNormalScaled += normal * impulseMagnitude;
  m_lastTotalVelocityScaled += contactedVelocity * impulseMagnitude;
  m_lastCollisionID = static_cast<int64_t>(reinterpret_cast<size_t>(contactedActor));

  if (m_numContacts == m_maxNumContacts)
  {
    physx::PxShape** origShapes = m_contactedShapes;
    const uint16_t origNum = m_maxNumContacts;
    m_maxNumContacts *= 2;
    m_contactedShapes = new physx::PxShape*[m_maxNumContacts];
    std::memcpy(m_contactedShapes, origShapes, sizeof(physx::PxShape*) * origNum);
    delete[] origShapes;
  }
  EPH_ASSERT(m_numContacts < m_maxNumContacts);

  m_contactedShapes[m_numContacts] = contactedShape;
  ++m_numContacts;
}

} // namespace eph
