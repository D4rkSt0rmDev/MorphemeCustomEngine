// BalanceAssistant module implementation (ported from BalanceAssistantImpl.cpp).

#include "epinephrine/behaviours/BalanceAssistant.h"

#include "epinephrine/behaviours/BodyFrame.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/Body.h"
#include "epinephrine/core/Character.h"
#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/Limb.h"
#include "epinephrine/core/LimbDef.h"

#define SCALING_SOURCE m_owner->m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void BalanceAssistant::create(BodyFrame* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* BalanceAssistant::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void BalanceAssistant::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  if (
    in.balanceAssistanceParametersImportance == 0.0f ||
    in.desiredPelvisTMImportance == 0.0f ||
    in.balanceAmountImportance == 0.0f)
  {
    return;
  }

  const BalanceAssistanceParameters& balanceAssistantParams = in.balanceAssistanceParameters;
  const float balanceAmount = in.balanceAmount;
  const MyNetworkData* myNetworkData = &m_owner->m_owner->data;

  float stiffness = myNetworkData->normalStiffness;
  if (balanceAssistantParams.reduceAssistanceWhenFalling)
  {
    stiffness *= balanceAmount;
  }
  float criticalDamping = 2.0f * stiffness;

  float orientationStiffness = stiffness * balanceAssistantParams.orientationAssistanceAmount;
  float positionStiffness = stiffness * balanceAssistantParams.positionAssistanceAmount;
  float velocityDamping = criticalDamping * balanceAssistantParams.velocityAssistanceAmount;
  float velocityDampingFromPosition = 0.0f;

  if ((orientationStiffness > 0.0f || positionStiffness > 0.0f) && pDebugDrawInst)
  {
    pDebugDrawInst->drawMatrix(in.desiredPelvisTM, SCALE_DIST(1.0f));
  }

  // Early out if there's nothing to do
  if (orientationStiffness == 0.0f && positionStiffness == 0.0f && velocityDamping == 0.0f)
  {
    return;
  }

  Character* character = m_owner->m_owner->getCharacter();
  Body& body = character->getBody();
  Rig* physicsRig = body.getPhysicsRig();

  int pelvisIndex = body.getLimb(myNetworkData->firstSpineRigIndex).getDefinition()->m_rootIndex;
  int chestIndex = body.getLimb(myNetworkData->firstSpineRigIndex).getDefinition()->m_endIndex;
  RigPart* pelvis = physicsRig->getPart(pelvisIndex);
  RigPart* chest = physicsRig->getPart(chestIndex);

  const LimbTransform& pelvisTM = m_owner->m_owner->data.spineLimbSharedStates[0].m_rootTM;

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(
      pelvisTM.translation() - Vector3(0, 1, 0),
      SCALE_DIST(1.0f) * balanceAmount,
      Vector3(1.0f, 1.0f, 1.0f));
  }

  // Calculate some generally useful things
  Vector3 averageFootPos(0, 0, 0);
  Vector3 averageStanceFootVel(0, 0, 0);
  float numStanceFeet = 1e-10f;
  float numFeet = 1e-10f;
  bool useCounterForceOnFeet[NetworkConstants::networkMaxNumLegs];
  for (uint32_t i = 0; i < myNetworkData->numLegs; i++)
  {
    averageFootPos += m_owner->m_owner->data.legLimbSharedStates[i].m_endTM.translation();
    numFeet++;

    // Stance foot vel is our measure of the ground speed for the landing swing foot
    if (!feedIn.isStepping[i] && m_owner->m_owner->data.legLimbSharedStates[i].m_endData.isCollidingWithWorld)
    {
      ++numStanceFeet;
      averageStanceFootVel += m_owner->m_owner->data.legLimbSharedStates[i].m_endData.velocity;
      useCounterForceOnFeet[i] = true;
    }
    else
    {
      useCounterForceOnFeet[i] = false;
    }
  }
  averageFootPos /= numFeet;
  averageStanceFootVel /= numStanceFeet;

  // COM and COMvel relative to the feet
  Vector3 CoMPosition = m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState.getPosition();
  Vector3 CoMVelocity = m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState.getVelocity();

  Vector3 CoMPosRelFeet = CoMPosition - averageFootPos;
  // Apply assistance using torques on the pelvis
  if (orientationStiffness > 0.0f)
  {
    // Use a critically damped spring
    static float dampingRatio = 1.0f;
    float strength = orientationStiffness * orientationStiffness;
    float damping = 2.0f * orientationStiffness * dampingRatio;

    // Evaluate the angular "errors" from our target
    const LimbTransform& targetPelvisTM = in.desiredPelvisTM;
    Vector3 angleError = vCross(targetPelvisTM.upDirection(), pelvisTM.upDirection());
    Vector3 angVelError = m_owner->m_owner->data.spineLimbSharedStates[0].m_endData.angularVelocity;
    Vector3 angAcceleration = angleError * (-strength) - angVelError * damping;

    // below, scale by 2 because we're bending more than just the pelvis, its affecting
    // neighbouring bodies too
    Vector3 pelvisInertia = pelvis->getMassSpaceInertiaTensor();
    // the body is flexible so we aren't rotating the whole body here

    // Clamp the acceleration
    float angAccelerationMag = angAcceleration.magnitude();
    float angAccelerationClamp = SCALE_ANGACCEL(balanceAssistantParams.maxAngularAccelerationAssistance);
    if (angAccelerationClamp > 0.0f && angAccelerationMag > angAccelerationClamp)
    {
      angAcceleration *= angAccelerationClamp / angAccelerationMag;
    }

    // Apply the torque
    float approxPelvisInertia = 2.0f * pelvisInertia.magnitude();
    Vector3 pelvisTorque = angAcceleration * approxPelvisInertia;
    pelvis->addTorque(pelvisTorque);

    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawVector(pelvisTM.translation(),
        targetPelvisTM.upDirection() * SCALE_DIST(1.0f), Vector3(1.0f, 1.0f, 1.0f));
      pDebugDrawInst->drawVector(pelvisTM.translation(), angleError, Vector3(1.0f, 1.0f, 0.0f));
      pDebugDrawInst->drawVector(pelvisTM.translation(), angVelError, Vector3(0.0f, 1.0f, 1.0f));
    }
  }

  //
  Vector3 pelvisAcc(Vector3::InitZero);

  // Apply assistance using forces on the pelvis (primarily)
  if (positionStiffness > 0.0f)
  {
    float strength = positionStiffness * positionStiffness;
    // Use a critically damped spring so add onto the velocity damping
    velocityDampingFromPosition += 2.0f * positionStiffness;

    // flatten the difference
    CoMPosRelFeet -= myNetworkData->up * myNetworkData->up.dot(CoMPosRelFeet);
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawVector(averageFootPos, CoMPosRelFeet, Vector3(1.0f, 1.0f, 0.0f));
    }
    pelvisAcc -= strength * CoMPosRelFeet;
  } // positionStiffness

  // Also apply external forces to provoke/push stagger - relative to the ground
  if (velocityDamping > 0.0f || velocityDampingFromPosition > 0.0f)
  {
    Vector3 velErrorFromPosition = CoMVelocity - averageStanceFootVel;
    Vector3 velError = CoMVelocity - balanceAssistantParams.targetVelocity;
    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawVector(averageFootPos, velErrorFromPosition * -1.0f, Vector3(0.0f, 1.0f, 1.0f));
      pDebugDrawInst->drawVector(averageFootPos, velError * -1.0f, Vector3(0.0f, 0.0f, 1.0f));
    }
    pelvisAcc -= velErrorFromPosition * velocityDampingFromPosition;
    pelvisAcc -= velError * velocityDamping;
  }

  pelvisAcc = pelvisAcc.getComponentOrthogonalToDir(m_owner->m_owner->data.up);

  // Clamp the acceleration
  float linearAcceleration = pelvisAcc.magnitude();
  float linearAccelerationClamp = SCALE_ACCEL(balanceAssistantParams.maxLinearAccelerationAssistance);
  if (linearAccelerationClamp > 0.0f && linearAcceleration > linearAccelerationClamp)
  {
    pelvisAcc *= linearAccelerationClamp / linearAcceleration;
  }

  // Apply the actual force
  float approxPelvisMass = pelvis->getMass();
  Vector3 pelvisForce = pelvisAcc * approxPelvisMass;
  if (::getenv("CE_DEBUG_EPH"))
  {
    static int s_dbgBaCount = 0;
    if (s_dbgBaCount++ < 10 || s_dbgBaCount % 60 == 0)
    {
      std::printf("[BaDbg] acc=(%.1f %.1f %.1f) force=(%.1f %.1f %.1f) relFeet=(%.2f %.2f %.2f) "
        "comVel=(%.2f %.2f %.2f) posStiff=%.1f oriStiff=%.1f velDamp=%.1f\n",
        (double)pelvisAcc.x, (double)pelvisAcc.y, (double)pelvisAcc.z,
        (double)pelvisForce.x, (double)pelvisForce.y, (double)pelvisForce.z,
        (double)CoMPosRelFeet.x, (double)CoMPosRelFeet.y, (double)CoMPosRelFeet.z,
        (double)CoMVelocity.x, (double)CoMVelocity.y, (double)CoMVelocity.z,
        (double)positionStiffness, (double)orientationStiffness, (double)velocityDamping);
    }
  }
  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawVector(pelvis->getPosition(), pelvisForce, Vector3(1.0f, 1.0f, 1.0f));
  }
  pelvis->addForce((1.0f - balanceAssistantParams.chestToPelvisRatio) * pelvisForce);
  chest->addForce(balanceAssistantParams.chestToPelvisRatio * pelvisForce);

  // Apply the counter force on the feet if desired
  if (balanceAssistantParams.useCounterForceOnFeet && numStanceFeet > 0.5f)
  {
    float scale = 0.5f / numStanceFeet;
    for (uint32_t i = 0; i < myNetworkData->numLegs; i++)
    {
      if (useCounterForceOnFeet[i])
      {
        int footIndex = body.getLimb(
          myNetworkData->firstLegRigIndex + i).getDefinition()->m_endIndex;
        RigPart* foot = physicsRig->getPart(footIndex);
        if (pDebugDrawInst)
        {
          pDebugDrawInst->drawVector(foot->getPosition(), pelvisForce * -1.0f, Vector3(1.0f, 1.0f, 1.0f));
        }

        foot->addForce(pelvisForce * -scale);
        if (body.getLimb(
          myNetworkData->firstLegRigIndex + i).getDefinition()->m_numPartsInChain > 0)
        {
          RigPart* shin = physicsRig->getPart(footIndex - 1);
          shin->addForce(pelvisForce * -scale);
        }
      }
    }
  }
}

} // namespace eph
