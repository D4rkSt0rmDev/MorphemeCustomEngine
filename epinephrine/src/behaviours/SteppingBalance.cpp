// SteppingBalance module implementation (ported from SteppingBalanceImpl.cpp).

#include "epinephrine/behaviours/SteppingBalance.h"

#include "epinephrine/behaviours/BalanceManagement.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void SteppingBalance::create(BalanceManagement* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* SteppingBalance::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void SteppingBalance::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  // Outputs are recomputed every frame.
  out = Outputs();

  SteppingBalanceParameters sbp = in.steppingBalanceParameters;
  if (in.steppingBalanceParametersImportance == 0.0f)
    sbp = SteppingBalanceParameters();

  Vector3 stepDir(Vector3::InitZero);

  // stepping or not?
  if (!m_owner->feedIn.isStepping || feedIn.isDoingRecoveryStep)
  {
    data.wasStepping = false;
    data.timeSinceLastStep += timeStep;
    if (data.timeSinceLastStep > sbp.stepCountResetTime)
    {
      data.steppingTime = 0.0f;
      data.stepCount = 0;
    }
    data.armPoseAmount -= timeStep / SCALE_TIME(1.0f);
    if (data.armPoseAmount < 0.0f)
      data.armPoseAmount = 0.0f;
    data.stepLegIndex = -1;

    if (m_owner->feedIn.supportAmount == 0.0f)
      return;
  }
  else
  {
    data.timeSinceLastStep = 0.0f;
    data.steppingTime += timeStep;
    Vector3 CoMVel = feedIn.centreOfMassBodyState.velocity;
    if (CoMVel.getComponentOrthogonalToDir(m_owner->m_owner->data.up).magnitudeSquared() > sqr(sbp.minSpeedForLooking))
    {
      // Only update the stepping look direction if there's significant movement
      data.horLookDir = CoMVel.getComponentOrthogonalToDir(m_owner->m_owner->data.up);
      data.horLookDir.fastNormalise();
    }
    data.armPoseAmount = 1.0f;

    if (!data.wasStepping)
    {
      data.wasStepping = true;
      ++data.stepCount;
    }

    for (uint32_t i = 0; i < m_owner->m_owner->data.numLegs; ++i)
    {
      if (feedIn.isLegStepping[i])
      {
        stepDir = feedIn.stepDir[i];
        if (i != (uint32_t) data.stepLegIndex)
        {
          data.stepLegIndex = i;
        }
      }
    }
  }

  // Pose with arms when stepping
  {
    float armReadyPoseStrength = data.armPoseAmount;
    if (armReadyPoseStrength > 0.0f)
    {
      // put the arms into a "ready" pose
      PoseData poseData; // Need to send these type of data for defaultPose
      poseData.stiffnessScale = armReadyPoseStrength;
      poseData.driveCompensationScale = armReadyPoseStrength;
      poseData.gravityCompensation = 1.0f; // hold the arms loosely
      // Default to graduating the control along the arm to reduce the stiffness. The effect isn't
      // really pronounced enough to warrant exposing it at the moment.
      poseData.strengthReductionTowardsEnd = 0.7f;

      for (uint32_t armIndex = 0; armIndex < m_owner->m_owner->data.numArms; ++armIndex)
      {
        float armImportance = data.armPoseAmount;

        float armReadyWeight = in.armReadyPoseEndRelativeToRootImportance[armIndex];
        if (armReadyWeight > 0.0f)
        {
          poseData.poseEndRelativeToRoot = in.armReadyPoseEndRelativeToRoot[armIndex];
          armImportance *= in.armReadyPoseEndRelativeToRootImportance[armIndex];
        }
        else
        {
          poseData.poseEndRelativeToRoot = in.armBalancePoseEndRelativeToRoot[armIndex];
          armImportance *= in.armBalancePoseEndRelativeToRootImportance[armIndex];
        }
        if (armImportance < 0.001f)
          continue;

        // Add additional swing of the arms to coordinate with the feet
        if (sbp.armSwingStrengthScaleWhenStepping > 0.0f && m_owner->feedIn.isStepping &&
          (m_owner->m_owner->data.numLegs == m_owner->m_owner->data.numArms))
        {
          Vector3 handOffset = stepDir * SCALE_DIST(0.4f);
          handOffset += m_owner->m_owner->data.up * SCALE_DIST(0.2f);

          bool isThisArmRight = m_owner->m_owner->data.
            defaultPoseEndsRelativeToRoot[m_owner->m_owner->data.firstArmRigIndex + armIndex].translation().z > 0.0f;
          bool isSteppingLegRight = m_owner->m_owner->data.
            defaultPoseEndsRelativeToRoot[m_owner->m_owner->data.firstLegRigIndex + data.stepLegIndex].translation().z > 0.0f;

          if (isThisArmRight == isSteppingLegRight)
            handOffset *= -1.0f;

          // Get the hand offset into the space of the arm root (all arm roots are just the spine
          // end) - after this we don't need to worry about the world up direction.
          Matrix34 rootTMInv = m_owner->m_owner->data.spineLimbSharedStates[0].m_endTM;
          rootTMInv.invertFast();
          handOffset = rootTMInv.getRotatedVector(handOffset);

          poseData.poseEndRelativeToRoot.translation() += handOffset * sbp.armSwingStrengthScaleWhenStepping;
        }

        // Offset according to our movement
        const Vector3& CoMVel = feedIn.centreOfMassBodyState.velocity;
        const LimbTransform& spineRootTM = m_owner->m_owner->data.spineLimbSharedStates[0].m_rootTM;
        const Vector3& groundVel = feedIn.groundVel;

        const Vector3 velRelSupport = CoMVel - groundVel;

        float speedRight = spineRootTM.rightDirection().dot(velRelSupport);
        float speedForward = spineRootTM.frontDirection().dot(velRelSupport);

        const float deltaTime = sbp.stepPoseArmDisplacementTime;
        if (speedForward < 0.0f)
          poseData.poseEndRelativeToRoot.translation().x += speedForward * deltaTime;
        if (speedRight * poseData.poseEndRelativeToRoot.translation().z > 0.0f)
          poseData.poseEndRelativeToRoot.translation().z += speedRight * deltaTime;

        out.armPose[armIndex] = poseData;
        out.armPoseImportance[armIndex] = armImportance;
      }
    }
  }

  // Looking in the step direction
  if (sbp.lookInStepDirection && data.stepCount >= sbp.stepsBeforeLooking)
  {
    // Don't look directly backwards as it generally results in indecisiveness about which way to
    // twist. Instead choose a direction to turn and stick to it until out of the backwards zone.
    const float dotForLook = -0.5f;
    float horLookDirDotFwd = data.horLookDir.dot(m_owner->m_owner->data.spineLimbSharedStates[0].m_endTM.frontDirection());
    if (horLookDirDotFwd < dotForLook)
    {
      // Just look directly back based on the chest - this will be stable enough to prevent
      // oscillations.
      data.horLookDir = m_owner->m_owner->data.spineLimbSharedStates[0].m_endTM.frontDirection() * -1.0f;
      data.horLookDir = data.horLookDir.getComponentOrthogonalToDir(m_owner->m_owner->data.up);
      data.horLookDir.fastNormalise();
    }

    Vector3 CoMPos = feedIn.centreOfMassBodyState.position;

    // Make a sensible look position
    float lookAheadDist = SCALE_DIST(3.0f);
    float decayTime = sbp.stopLookingTime;

    Vector3 lookLeft = vCross(m_owner->m_owner->data.up, data.horLookDir);
    Quat q(lookLeft, degreesToRadians(sbp.lookDownAngle));

    Vector3 lookPos = CoMPos + q.rotateVector(data.horLookDir * lookAheadDist);

    TargetRequest lookRequest(lookPos, m_owner->m_owner->data.dimensionalScaling);

    float imminenceWhenStepping = lookRequest.imminence;
    float imminence = (1.0f - (data.timeSinceLastStep / decayTime)) * imminenceWhenStepping;
    if (imminence > 0.0f)
    {
      lookRequest.imminence = imminence;
      // if this is too large then it destabilises the step, as the spine twists (etc)
      lookRequest.passOnAmount = sbp.wholeBodyLook;

      out.lookTarget = lookRequest;
      out.lookTargetImportance = sbp.lookWeight;
      if (pDebugDrawInst)
      {
        pDebugDrawInst->drawPoint(lookPos, SCALE_DIST(0.5f), Vector3(1.0f, 0.0f, 0.0f));
      }
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void SteppingBalance::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  feedOut.timeSinceLastStep = data.timeSinceLastStep;
  feedOut.steppingTime = data.steppingTime;
  feedOut.stepCount = data.stepCount;
}

//----------------------------------------------------------------------------------------------------------------------
void SteppingBalance::entry()
{
  data.timeSinceLastStep = 1.0e6f;
  data.steppingTime = 0.0f;
  data.armPoseAmount = 0.0f;
  data.horLookDir.setToZero();
  data.stepLegIndex = -1;
}

} // namespace eph
