// ReachForWorldBehaviourInterface module implementation (ported, in simplified
// form, from ReachForWorldBehaviourInterfaceImpl.cpp - see
// ReachForWorldBehaviourInterface.h for the scope-reduction notes and the
// opt-in guard).

#include "epinephrine/behaviours/ReachForWorldBehaviourInterface.h"

#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void ReachForWorldBehaviourInterface::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* ReachForWorldBehaviourInterface::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void ReachForWorldBehaviourInterface::update(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  // Outputs are recomputed every frame: with the default params (reachImportanceForArm = 0) all output
  // importances stay 0 and nothing is emitted (opt-in guard - see the header comment).
  out = Outputs();

  float greatestReachImportance = 0.0f;
  // Build and send reach params.
  for (uint32_t i = 0; i < m_owner->data.numArms; i++)
  {
    const float reachImportance = params.reachImportanceForArm[i];
    if (reachImportance > 0.0f)
    {
      LimbControl& control = out.limbControls[i];

      control.reinit(
        m_owner->data.normalStiffness * params.stiffnessScaleForArm[i],
        m_owner->data.normalDampingRatio * params.dampingScaleForArm[i],
        m_owner->data.normalDriveCompensation * params.driveCompensationScaleForArm[i]);
      control.setTargetPos(params.positionForArm[i], params.positionWeightForArm[i]);
      Vector3 normal = params.normalForArm[i];
      normal.fastNormalise();
      control.setTargetNormal(normal, params.normalWeightForArm[i]);
      control.setGravityCompensation(1.0f);
      control.setControlAmount(reachControl, 1.0f);
      out.limbControlsImportance[i] = reachImportance;

      ReachWorldParameters& reachParams = out.reachParams[i];
      reachParams.selfAvoidanceStrategy =
        params.selfAvoidanceEnableForArm[i] ? ReachWorldParameters::automatic : ReachWorldParameters::disable;
      reachParams.unreachableTargetImportanceScale = params.unreachableTargetImportanceScale;
      reachParams.torsoRadiusMultiplier = params.torsoAvoidanceRadiusMultiplierForArm[i];
      reachParams.reachImminence = SCALE_IMMINENCE(params.reachImminenceForArm[i]);
      reachParams.slideAlongNormal = params.slideAlongNormalForArm[i];
      reachParams.swivelMode = params.swivelModeForArm[i];
      reachParams.swivelAmount = params.swivelAmountForArm[i];
      reachParams.maxReachScale = params.maxReachScaleForArm[i];
      reachParams.ikSubstepSize = params.ikSubstepSize;
      reachParams.chestRotationScale = params.chestRotationScaleForArm[i];
      reachParams.pelvisRotationScale = params.pelvisRotationScaleForArm[i];
      reachParams.maxChestTranslation = params.maxChestTranslationForArm[i];
      reachParams.maxPelvisTranslation = params.maxPelvisTranslationForArm[i];
      // (reference: never set by the interface, so the frame-cleared outputs transmit 0)
      reachParams.selfAvoidanceSlackAngle = params.selfAvoidanceSlackAngle;
      out.reachParamsImportance[i] = reachImportance;
      greatestReachImportance = floatSelect(reachImportance - greatestReachImportance,
        reachImportance, greatestReachImportance);
    }
  }
  // (reference: MORPH-12479 notes this may need exposing if 1.5 is not enough for all rigs)
  out.spineDampingIncrease = 1.5f;
  out.spineDampingIncreaseImportance = greatestReachImportance;

  // Calculate average look target from the reach targets for each arm.
  TargetRequest lookTargetSum;
  float lookWeightSum = 0.0f;
  bool lookInitialised = false;

  for (uint32_t i = 0; i < m_owner->data.numArms; i++)
  {
    // Set a look target to the current target to reach.
    const float lookWeight = params.lookWeightToPositionForArm[i];

    if (lookWeight)
    {
      TargetRequest lookTarget;
      lookTarget.debugControlAmounts.setControlAmount(reachControl, 1.0f);
      // Imminence for the look is the same than the chest's imminence.
      lookTarget.imminence = SCALE_IMMINENCE(params.lookImminenceForArm[i]);
      lookTarget.passOnAmount = 0.0f;
      lookTarget.lookOutOfRangeWeight = 0.7f; // Not 1 to avoid head jitters when target totally behind.
      lookTarget.target = params.positionForArm[i];

      lookTarget *= lookWeight;

      if (lookInitialised)
      {
        // Add subsequent look targets to sum
        lookTargetSum += lookTarget;
      }
      else
      {
        // This is the first look target we've encountered so initialise sum
        lookTargetSum = lookTarget;
      }

      lookInitialised = true;

      lookWeightSum += lookWeight;
    }
  }

  if (lookWeightSum > 0.0f)
  {
    lookTargetSum *= 1.0f / lookWeightSum;

    out.lookTarget = lookTargetSum;
    out.lookTargetImportance = 1.0f;
  }
}

//----------------------------------------------------------------------------------------------------------------------
void ReachForWorldBehaviourInterface::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  // Pass the per-arm reach errors through for the application to read (in the reference these are
  // written back to the behaviour node as the distanceToTarget OCP).
  for (uint32_t i = 0; i < m_owner->data.numArms; i++)
  {
    feedOut.distanceToTarget[i] = feedIn.distanceToTarget[i];
    feedOut.distanceToTargetImportance[i] = feedIn.distanceToTargetImportance[i];
  }
}

} // namespace eph
