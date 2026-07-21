#pragma once

// Limb contact feedback helpers: time-based ground-contact and collision
// tracking used by the limb modules' feedback passes.

#include "epinephrine/core/Defines.h"
#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/math/MathUtils.h"

namespace eph
{

class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
inline void updateLimbGroundContactFeedback(
  const ContactInfo& contactInfo,
  const Vector3& upDirection,
  const bool forceGroundContact,
  const float timeStep,
  const float collidingSupportTime,
  const float cosMaxSlopeForGround,
  float& groundCollidingTime,
  float& onGroundAmount,
  DebugInterface* pDebugDrawInst)
{
  // We differentiate between any collisions and collisions with the ground - get that from the end contact
  bool inGroundContact = false;

  if (contactInfo.inContact)
  {
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawVector(contactInfo.lastPosition, contactInfo.lastForce, Vector3(0.0f, 0.0f, 1.0f));
    }

    float dot = contactInfo.lastNormal.dot(upDirection);
    if (dot > cosMaxSlopeForGround)
    {
      inGroundContact = true;
    }
  }

  // below implements a time based colliding flag.
  // +ve means amount of time it has been colliding,
  // -ve is amount of time since it was last colliding
  if (inGroundContact || forceGroundContact)
  {
    if (groundCollidingTime < 0.0f)
    {
      groundCollidingTime = 0.0f;
    }
    groundCollidingTime += timeStep;
  }
  else
  {
    if (groundCollidingTime > 0.0f)
    {
      groundCollidingTime = 0.0f;
    }
    groundCollidingTime -= timeStep;
  }

  // When we're in the air still consider the last ground contact as providing some residual support
  // that ramps down over time.
  if (groundCollidingTime > -collidingSupportTime)
  {
    onGroundAmount = clampValue(
      (groundCollidingTime + collidingSupportTime) / collidingSupportTime, 0.0f, 1.0f);
  }
  else
  {
    onGroundAmount = 0.0f;
  }
}

//----------------------------------------------------------------------------------------------------------------------
inline void updateLimbCollidingTime(
  const bool isColliding,
  const float timeStep,
  float& collidingTime)
{
  if (isColliding)
  {
    if (collidingTime < 0.0f)
    {
      collidingTime = 0.0f;
    }
    collidingTime += timeStep;
  }
  else
  {
    if (collidingTime > 0.0f)
    {
      collidingTime = 0.0f;
    }
    collidingTime -= timeStep;
  }
}

} // namespace eph
