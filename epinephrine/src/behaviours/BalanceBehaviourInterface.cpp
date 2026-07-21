// BalanceBehaviourInterface module implementation (ported from
// BalanceBehaviourInterfaceImpl.cpp). The behaviour parameters are owned by the
// module (Params struct) instead of being read from a runtime behaviour node.

#include "epinephrine/behaviours/BalanceBehaviourInterface.h"

#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

// Don't even try to balance if the (dimensionally scaled) gravity is less than this.
static const float gravityForBalance = 0.1f;

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void BalanceBehaviourInterface::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* BalanceBehaviourInterface::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
static void outputLimbTargets(BalanceBehaviourInterface& sbi)
{
  const BalanceBehaviourInterface::Params& params = sbi.params;
  const BodyPoseData& bp = params.balancePose;
  // Note that even if bp.m_poseWeight is 0, the runtime will pass us a
  // default pose, so we guarantee to output a pose.

  // Here we assume that the incoming data is in the order arms, heads, spine,
  // legs arms. Also... note that the poses and the weights use the network indexing.
  PoseData poseData; // Need to send these type of data for defaultPose
  poseData.driveCompensationScale = 1.0f;
  poseData.stiffnessScale = 1.0f;

  // Only output the pose with the importance of the balance amount, since we
  // shouldn't do the pose when not balancing. The posing used to actually
  // balance goes via different outputs.
  float balanceAmount = sbi.feedIn.balanceAmount;

  const float minImportanceForBalancePose = 0.00001f;

  for (uint32_t i = 0; i < sbi.m_owner->data.numArms; ++i)
  {
    uint32_t index = MyNetworkData::firstArmNetworkIndex + i;
    float w = bp.m_poseWeights[index];
    poseData.poseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
    // If the full weight is requested, apply it to the whole arm. Otherwise reduce the weight
    // towards the hand, as that makes it look looser.
    poseData.strengthReductionTowardsEnd = 1.0f - w;
    poseData.stiffnessScale = w;
    poseData.dampingRatioScale = params.nonSupportingDampingScale;
    poseData.gravityCompensation = params.nonSupportingGravityCompensationScale; // not *w as w is in the importance, I think this is right
    poseData.driveCompensationScale = params.nonSupportingDriveCompensationScale;
    sbi.out.armBalancePoseEndRelativeToRoot[i] = bp.m_poseEndRelativeToRoots[index];
    sbi.out.armBalancePoseEndRelativeToRootImportance[i] = maximum(w, minImportanceForBalancePose);
    sbi.out.armBalancePose[i] = poseData;
    sbi.out.armBalancePoseImportance[i] = w * balanceAmount;
  }
  // heads
  for (uint32_t i = 0; i < sbi.m_owner->data.numHeads; ++i)
  {
    uint32_t index = MyNetworkData::firstHeadNetworkIndex + i;
    float w = bp.m_poseWeights[index];
    sbi.out.headBalancePoseEndRelativeToRoot[i] = bp.m_poseEndRelativeToRoots[index];
    sbi.out.headBalancePoseEndRelativeToRootImportance[i] = maximum(w, minImportanceForBalancePose);
  }
  // legs
  for (uint32_t i = 0; i < sbi.m_owner->data.numLegs; ++i)
  {
    uint32_t index = MyNetworkData::firstLegNetworkIndex + i;
    float w = bp.m_poseWeights[index];
    sbi.out.legBalancePoseEndRelativeToRoot[i] = bp.m_poseEndRelativeToRoots[index];
    sbi.out.legBalancePoseEndRelativeToRootImportance[i] = maximum(w, minImportanceForBalancePose);
  }
  // spine
  for (uint32_t i = 0; i < sbi.m_owner->data.numSpines; ++i)
  {
    uint32_t index = MyNetworkData::firstSpineNetworkIndex + i;
    float w = bp.m_poseWeights[index];
    sbi.out.spineBalancePoseEndRelativeToRoot[i] = bp.m_poseEndRelativeToRoots[index];
    sbi.out.spineBalancePoseEndRelativeToRootImportance[i] = maximum(w, minImportanceForBalancePose);
  }
}

//----------------------------------------------------------------------------------------------------------------------
static void cachePose(
  PoseData& poseData,
  float weight,
  float dampingRatioScale,
  float gravityCompensationScale,
  float driveCompensation,
  const BodyPoseData& bp,
  uint32_t index)
{
  poseData = PoseData();
  poseData.poseEndRelativeToRoot = bp.m_poseEndRelativeToRoots[index];
  poseData.stiffnessScale = weight;
  poseData.dampingRatioScale = dampingRatioScale;
  poseData.gravityCompensation = gravityCompensationScale;
  poseData.driveCompensationScale = driveCompensation;
}

//----------------------------------------------------------------------------------------------------------------------
static void cacheLimbTargets(BalanceBehaviourInterface& sbi)
{
  const BalanceBehaviourInterface::Params& params = sbi.params;
  const BodyPoseData& bp = params.balancePose;
  // Here we assume that the incoming data is in the order arms, heads, spine,
  // legs arms. Also... note that the poses and the weights use the network indexing.

  // arms
  for (uint32_t i = 0; i < sbi.m_owner->data.numArms; ++i)
  {
    uint32_t index = MyNetworkData::firstArmNetworkIndex + i;
    cachePose(
      sbi.data.cachedBalancePose[index],
      bp.m_poseWeights[index],
      params.nonSupportingDampingScale,
      params.nonSupportingGravityCompensationScale,
      params.nonSupportingDriveCompensationScale,
      bp,
      index);
  }
  // heads
  for (uint32_t i = 0; i < sbi.m_owner->data.numHeads; ++i)
  {
    uint32_t index = MyNetworkData::firstHeadNetworkIndex + i;
    cachePose(sbi.data.cachedBalancePose[index],
      bp.m_poseWeights[index],
      1.0f,
      1.0f,
      1.0f,
      bp,
      index);
  }
  // legs
  for (uint32_t i = 0; i < sbi.m_owner->data.numLegs; ++i)
  {
    uint32_t index = MyNetworkData::firstLegNetworkIndex + i;
    cachePose(sbi.data.cachedBalancePose[index],
      bp.m_poseWeights[index],
      1.0f,
      1.0f,
      0.0f,
      bp,
      index);
  }
  // spine
  for (uint32_t i = 0; i < sbi.m_owner->data.numSpines; ++i)
  {
    uint32_t index = MyNetworkData::firstSpineNetworkIndex + i;
    cachePose(sbi.data.cachedBalancePose[index],
      bp.m_poseWeights[index],
      1.0f,
      1.0f,
      1.0f,
      bp,
      index);
  }
}

//----------------------------------------------------------------------------------------------------------------------
static void outputCachedLimbTargets(BalanceBehaviourInterface& sbi)
{
  // Note that even if bp.m_poseWeight is 0, the runtime will pass us a
  // default pose, so we guarantee to output a pose with non-zero importance

  // Only output the pose with the importance of the balance amount, since we
  // shouldn't do the pose when not balancing. The posing used to actually
  // balance goes via different outputs.
  float balanceAmount = sbi.feedIn.balanceAmount;

  const float minImportanceForBalancePose = 0.00001f;

  for (uint32_t i = 0; i < sbi.m_owner->data.numArms; ++i)
  {
    uint32_t index = MyNetworkData::firstArmNetworkIndex + i;
    const PoseData& poseData = sbi.data.cachedBalancePose[index];
    sbi.out.armBalancePoseEndRelativeToRoot[i] = poseData.poseEndRelativeToRoot;
    sbi.out.armBalancePoseEndRelativeToRootImportance[i] =
      maximum(poseData.stiffnessScale, minImportanceForBalancePose);
    float imp = balanceAmount;
    sbi.out.armBalancePose[i] = poseData;
    sbi.out.armBalancePoseImportance[i] = imp;
  }
  // heads
  for (uint32_t i = 0; i < sbi.m_owner->data.numHeads; ++i)
  {
    uint32_t index = MyNetworkData::firstHeadNetworkIndex + i;
    const PoseData& poseData = sbi.data.cachedBalancePose[index];
    sbi.out.headBalancePoseEndRelativeToRoot[i] = poseData.poseEndRelativeToRoot;
    sbi.out.headBalancePoseEndRelativeToRootImportance[i] =
      maximum(poseData.stiffnessScale, minImportanceForBalancePose);
  }
  // legs
  for (uint32_t i = 0; i < sbi.m_owner->data.numLegs; ++i)
  {
    uint32_t index = MyNetworkData::firstLegNetworkIndex + i;
    const PoseData& poseData = sbi.data.cachedBalancePose[index];
    sbi.out.legBalancePoseEndRelativeToRoot[i] = poseData.poseEndRelativeToRoot;
    sbi.out.legBalancePoseEndRelativeToRootImportance[i] =
      maximum(poseData.stiffnessScale, minImportanceForBalancePose);
  }
  // spine
  for (uint32_t i = 0; i < sbi.m_owner->data.numSpines; ++i)
  {
    uint32_t index = MyNetworkData::firstSpineNetworkIndex + i;
    const PoseData& poseData = sbi.data.cachedBalancePose[index];
    sbi.out.spineBalancePoseEndRelativeToRoot[i] = poseData.poseEndRelativeToRoot;
    sbi.out.spineBalancePoseEndRelativeToRootImportance[i] =
      maximum(poseData.stiffnessScale, minImportanceForBalancePose);
  }
}

//----------------------------------------------------------------------------------------------------------------------
static void updateTargetPelvisDirection(BalanceBehaviourInterface& module)
{
  const BalanceBehaviourInterface::Params& params = module.params;

  // Output the target pelvis direction
  Vector3 targetPelvisDirection = params.targetPelvisDirection;
  float targetPelvisDirectionLength = targetPelvisDirection.normaliseGetLength();
  if (targetPelvisDirectionLength > 0.0f)
  {
    bool shouldOutputTargetPelvisDirection = true;

    if (params.ignoreDirectionWhenOutOfRange)
    {
      // Calculate pitch and yaw from pelvis position and front direction to look target
      Vector3 targetPelvisDirectionInCharacterSpace = targetPelvisDirection;
      targetPelvisDirectionInCharacterSpace =
        module.feedIn.supportTM.toQuat().inverseRotateVector(targetPelvisDirectionInCharacterSpace);
      Quat rotationFromForwardToTarget;
      rotationFromForwardToTarget.forRotation(Vector3XAxis(), targetPelvisDirectionInCharacterSpace);
      Vector3 eulerXYZ = rotationFromForwardToTarget.toEulerXYZ();

      const float targetPitch = eulerXYZ.z;
      const float targetYaw   = eulerXYZ.y;

      const float yawMin   = degreesToRadians(params.targetYawRight);
      const float yawMax   = degreesToRadians(params.targetYawLeft);
      const float pitchMin = degreesToRadians(params.targetPitchDown);
      const float pitchMax = degreesToRadians(params.targetPitchUp);

      shouldOutputTargetPelvisDirection &= valueInRange(targetYaw, yawMin, yawMax);
      shouldOutputTargetPelvisDirection &= valueInRange(targetPitch, pitchMin, pitchMax);
    }

    if (shouldOutputTargetPelvisDirection)
    {
      targetPelvisDirectionLength = clampValue(targetPelvisDirectionLength, 0.0f, 1.0f);
      module.out.targetPelvisDirection = targetPelvisDirection;
      module.out.targetPelvisDirectionImportance = targetPelvisDirectionLength;
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void BalanceBehaviourInterface::update(float timeStep, DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  // Outputs are recomputed every frame.
  out = Outputs();

  // Early out if there's no gravity - there's nothing to balance against! This should prevent all
  // associated modules doing any significant work. However, remember that the tolerance is itself
  // scaled by gravity, so this will only disable balance is the character is massively overpowered
  // to balance in this gravity (typically this will happen if gravity is zero, or the game manually
  // sets the dimensional scaling in low gravity, or if gravity is varying over time.
  if (m_owner->data.gravityMagnitude < SCALE_ACCEL(gravityForBalance))
  {
    return;
  }

  //----------------------------------------------------------------------------------------------------------------------
  // Stand
  //----------------------------------------------------------------------------------------------------------------------

  if (params.useSingleFrameForBalancePose)
  {
    if (data.enablePoseInput_BalancePose)
    {
      cacheLimbTargets(*this);
      data.enablePoseInput_BalancePose = false;
    }
    outputCachedLimbTargets(*this);
  }
  else
  {
    data.enablePoseInput_BalancePose = true;
    outputLimbTargets(*this);
  }

  BalanceParameters& bpOut = out.balanceParameters;

  const float degreesToRadians = PI / 180.0f;
  bpOut.footBalanceAmount          = SCALE_ANG(params.footBalanceAmount * degreesToRadians);
  bpOut.decelerationAmount         = params.decelerationAmount / SCALE_VEL(1.0f);
  bpOut.maxAngle                   = SCALE_ANG(maximum(params.maxAngle, 0.001f));
  bpOut.footLength                 = SCALE_DIST(maximum(params.footLength, 0.01f));
  bpOut.spinAmount                 = params.allowArmSpin ? params.spinAmount : 0.0f;
  bpOut.spinThreshold              = params.spinThreshold;
  bpOut.lowerPelvisDistanceWhenFootLifts = SCALE_DIST(params.lowerPelvisDistanceWhenFootLifts);
  bpOut.steppingDirectionThreshold  = params.steppingDirectionThreshold;

  updateTargetPelvisDirection(*this);

  for (uint32_t i = 0; i < m_owner->data.numLegs; ++i)
  {
    float standStrength = params.legStandStrength[i];
    float strengthReduction = in.legStrengthReduction[i];
    bpOut.balanceWeaknessPerLeg[i] = minimum(1.0f, 1.0f - standStrength * (1.0f - strengthReduction));
    bpOut.supportPointWeightingPerLeg[i] = 1.0f;
  }
  for (uint32_t i = 0; i < m_owner->data.numArms; ++i)
  {
    float standStrength = params.armStandStrength[i];
    float strengthReduction = in.armStrengthReduction[i];
    bpOut.balanceWeaknessPerArm[i] = minimum(1.0f, 1.0f - standStrength * (1.0f - strengthReduction));
    bpOut.supportPointWeightingPerArm[i] = 1.0f;
  }
  bpOut.supportFwdOffset = SCALE_DIST(params.balanceFwdOffset);
  bpOut.supportRightOffset = SCALE_DIST(params.balanceRightOffset);
  out.balanceParametersImportance = 1.0f;

  BalancePoseClamping bpc;
  if (params.enablePoseClamping)
  {
    float tinyValue = 0.00001f; // just to avoid divide by zero etc later
    bpc.enablePoseClamping = true;
    bpc.dynamicClamping = params.dynamicClamping;
    bpc.minPelvisPitch = SCALE_ANG(eph::degreesToRadians(minimum(params.minPelvisPitch, -tinyValue)));
    bpc.maxPelvisPitch = SCALE_ANG(eph::degreesToRadians(maximum(params.maxPelvisPitch, tinyValue)));
    bpc.minPelvisYaw = SCALE_ANG(eph::degreesToRadians(minimum(params.minPelvisYaw, -tinyValue)));
    bpc.maxPelvisYaw = SCALE_ANG(eph::degreesToRadians(maximum(params.maxPelvisYaw, tinyValue)));
    bpc.minPelvisRoll = SCALE_ANG(eph::degreesToRadians(minimum(params.minPelvisRoll, -tinyValue)));
    bpc.maxPelvisRoll = SCALE_ANG(eph::degreesToRadians(maximum(params.maxPelvisRoll, tinyValue)));
    bpc.minPelvisHeight = SCALE_DIST(minimum(params.minPelvisHeight, -tinyValue));
    bpc.maxPelvisHeight = SCALE_DIST(maximum(params.maxPelvisHeight, tinyValue));
    bpc.pelvisPositionChangeTimescale = maximum(SCALE_TIME(params.pelvisPositionChangeTimescale), 0.001f);
    bpc.pelvisOrientationChangeTimescale = maximum(SCALE_TIME(params.pelvisOrientationChangeTimescale), 0.001f);
    out.balancePoseClamping = bpc;
    out.balancePoseClampingImportance = 1.0f;
  }

  out.supportWithLegs = params.enableStand;
  out.supportWithArms = params.supportWithArms && params.enableStand;

  out.balanceUsingAnimationHorizontalPelvisOffsetAmount =
    clampValue(params.balanceWithAnimationPose, 0.0f, 1.0f);

  //----------------------------------------------------------------------------------------------------------------------
  // Stagger
  //----------------------------------------------------------------------------------------------------------------------
  StepParameters sp;
  sp.collisionGroupIndex         =  -1;

  if (params.enableCollisionGroup)
  {
    sp.collisionGroupIndex = params.collisionGroupIndex;
  }

  sp.stepPredictionTimeForward   = SCALE_TIME(params.stepPredictionTimeForward);
  sp.stepPredictionTimeBackward  = SCALE_TIME(params.stepPredictionTimeBackward);
  sp.stepUpDistance              = SCALE_DIST(params.stepUpDistance);
  sp.stepDownDistance            = SCALE_DIST(params.stepDownDistance);
  sp.maxStepLength               = maximum(SCALE_DIST(params.maxStepLength), 0.001f);
  sp.stepDownSpeed               = SCALE_VEL(params.stepDownSpeed);
  sp.footSeparationFraction      = params.footSeparationFraction;
  sp.alignFootToFloorWeight      = params.alignFootToFloorWeight;
  sp.orientationWeight           = params.steppingOrientationWeight;
  sp.lowerPelvisAmount           = params.lowerPelvisAmount;
  sp.IKSubstep                   = clampValue(params.ikSubStep, 0.0f, 1.0f);
  sp.gravityCompensation         = params.steppingGravityCompensation;
  sp.limbLengthToAbort           = SCALE_DIST(params.steppingLimbLengthToAbort);
  sp.rootDownSpeedToAbort        = SCALE_VEL(params.steppingRootDownSpeedToAbort);
  sp.steppingImplicitStiffness   = params.steppingImplicitStiffness;
  sp.steppingDirectionThreshold  = params.steppingDirectionThreshold;

  sp.strengthScale               = params.strengthScale;
  sp.dampingRatioScale           = params.dampingRatioScale;
  for (uint32_t i = 0; i < m_owner->data.numArms; ++i)
  {
    sp.stepWeaknessPerArm[i] = 1.0f - params.armStepStrength[i];
  }
  for (uint32_t i = 0; i < m_owner->data.numLegs; ++i)
  {
    sp.stepWeaknessPerLeg[i] = 1.0f - params.legStepStrength[i];
  }
  sp.exclusionPlane = params.exclusionZoneDirection;
  sp.exclusionPlane.normalise(Vector3::InitTypeZero);
  sp.exclusionPlane.w = -params.exclusionZonePoint.dot(sp.exclusionPlane);
  sp.suppressFootCrossing = params.suppressFootCrossing;
  sp.footCrossingOffset = SCALE_DIST(params.footCrossingOffset);
  out.stepParameters = sp;
  out.stepParametersImportance = 1.0f;

  if (params.stepWithArms || params.stepWithLegs)
  {
    StepRecoveryParameters srp;
    srp.stepToRecoverPose = params.stepToRecoverPose;
    srp.fwdDistanceToTriggerStep = SCALE_DIST(maximum(params.fwdDistanceToTriggerStep, 0.001f));
    srp.sidewaysDistanceToTriggerStep = SCALE_DIST(maximum(params.sidewaysDistanceToTriggerStep, 0.001f));
    srp.timeBeforeShiftingWeight = SCALE_TIME(params.timeBeforeShiftingWeight);
    srp.weightShiftingTime = SCALE_TIME(maximum(params.weightShiftingTime, 0.001f));
    out.stepRecoveryParameters = srp;
    out.stepRecoveryParametersImportance = 1.0f;
  }

  bool enableOnLegs = params.stepWithLegs;
  bool enableOnArms = params.stepWithArms;
  if (data.runningTime < SCALE_TIME(params.suppressSteppingTime))
    enableOnLegs = enableOnArms = false;

  out.stepWithLegs = enableOnLegs;
  out.stepWithArms = enableOnArms;

  SteppingBalanceParameters sbp;
  sbp.lookInStepDirection   = params.lookInStepDirection && params.enableLook;
  sbp.wholeBodyLook         = params.wholeBodyLook;
  sbp.lookDownAngle         = SCALE_ANG(params.lookDownAngle);
  sbp.stopLookingTime       = SCALE_TIME(params.stopLookingTime);
  sbp.lookWeight            = params.lookWeight;
  sbp.stepsBeforeLooking    = params.stepsBeforeLooking;
  sbp.minSpeedForLooking    = SCALE_VEL(params.minSpeedForLooking);
  sbp.stepCountResetTime    = SCALE_TIME(params.stepCountResetTime);
  sbp.armSwingStrengthScaleWhenStepping = params.armSwingStrengthScaleWhenStepping;
  sbp.stepPoseArmDisplacementTime = SCALE_TIME(params.armDisplacementTime);
  out.steppingBalanceParameters = sbp;
  out.steppingBalanceParametersImportance = 1.0f;

  if (params.readyPose.m_poseWeight != 0)
  {
    if (params.useSingleFrameForReadyPose)
    {
      if (data.enablePoseInput_ReadyPose)
      {
        for (uint32_t i = 0; i < m_owner->data.numArms; ++i)
        {
          float w = params.readyPose.m_poseWeights[i];
          data.cachedReadyPoseArmEndRelativeToRootWeights[i] = w;
          data.cachedReadyPoseArmEndRelativeToRoot[i] = params.readyPose.m_poseEndRelativeToRoots[i];
        }

        data.enablePoseInput_ReadyPose = false;
      }
      for (uint32_t i = 0; i < m_owner->data.numArms; ++i)
      {
        float w = data.cachedReadyPoseArmEndRelativeToRootWeights[i];
        out.armReadyPoseEndRelativeToRoot[i] = params.readyPose.m_poseEndRelativeToRoots[i];
        out.armReadyPoseEndRelativeToRootImportance[i] = w;
      }
    }
    else
    {
      for (uint32_t i = 0; i < m_owner->data.numLegs; ++i)
      {
        float w = params.readyPose.m_poseWeights[i];
        out.armReadyPoseEndRelativeToRoot[i] = params.readyPose.m_poseEndRelativeToRoots[i];
        out.armReadyPoseEndRelativeToRootImportance[i] = w;
      }
    }
  }
  else
  {
    data.enablePoseInput_ReadyPose = false;
  }

  // Assistance
  BalanceAssistanceParameters assistance;
  assistance.reduceAssistanceWhenFalling = params.reduceAssistanceWhenFalling;
  assistance.orientationAssistanceAmount = params.orientationAssistanceAmount;
  assistance.positionAssistanceAmount = params.positionAssistanceAmount;
  assistance.velocityAssistanceAmount = params.velocityAssistanceAmount;
  assistance.maxAngularAccelerationAssistance = params.maxAngularAccelerationAssistance;
  assistance.maxLinearAccelerationAssistance = params.maxLinearAccelerationAssistance;
  assistance.useCounterForceOnFeet = params.useCounterForceOnFeet;
  assistance.targetVelocity = params.targetVelocity;
  assistance.chestToPelvisRatio = params.assistanceChestToPelvisRatio;
  bool targetVelocityInCharacterSpace = params.targetVelocityInCharacterSpace;
  if (targetVelocityInCharacterSpace)
  {
    if (feedIn.supportTMImportance > 0.0f)
    {
      LimbTransform supportTM = feedIn.supportTM;
      Vector3 localVel = params.targetVelocity;
      assistance.targetVelocity = supportTM.getRotatedVector(localVel);
    }
    else
    {
      assistance.targetVelocity.setToZero();
    }
  }
  else
  {
    assistance.targetVelocity = params.targetVelocity;
  }

  const float assistanceImportance = (params.enableAssistance) ? 1.0f : 0.0f;

  out.balanceAssistanceParameters = assistance;
  out.balanceAssistanceParametersImportance = assistanceImportance;

  data.runningTime += timeStep;
}

//----------------------------------------------------------------------------------------------------------------------
void BalanceBehaviourInterface::feedback(float timeStep, DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  feedOut.balanceAmount = feedIn.balanceAmount;
  feedOut.steppingTime = feedIn.steppingTime;
  feedOut.stepCount = feedIn.stepCount;
  feedOut.coMBodyState = feedIn.coMBodyState;

  //----------------------------------------------------------------------------------------------------------------------
  // Stand
  //----------------------------------------------------------------------------------------------------------------------

  float prevFallenTime = data.fallenTime;

  if (feedIn.balanceAmount == 0.0f)
  {
    data.fallenTime += timeStep;
  }
  else
  {
    data.fallenTime = 0.0f;
  }
  feedOut.fallenTime = data.fallenTime;

  if (feedIn.maxLegCollidingTime > 0.0f &&
      m_owner->data.gravityMagnitude >= SCALE_ACCEL(gravityForBalance))
  {
    data.onGroundTime += timeStep;
  }
  else
  {
    data.onGroundTime = 0.0f;
  }
  feedOut.onGroundTime = data.onGroundTime;

  // standing still time - only increment if not fallen, on the ground and not stepping
  if (data.fallenTime > 0.0f ||
      data.onGroundTime == 0.0f ||
      (feedIn.timeSinceLastStepImportance > 0.0f && feedIn.timeSinceLastStep == 0.0f))
  {
    data.standingStillTime = 0.0f;
  }
  else
  {
    data.standingStillTime += timeStep;
  }
  feedOut.standingStillTime = data.standingStillTime;

  // Note that we can't read feedOut values here because the connections haven't been evaluated yet
  feedOut.supportVelocity = feedIn.supportVelocity;
  feedOut.forwardsDirection = feedIn.supportTM.frontDirection();
  feedOut.rightDirection = feedIn.supportTM.rightDirection();

  float fallenTimeToEmitRequests = SCALE_TIME(params.fallenTimeToEmitRequests);
  if (data.fallenTime > fallenTimeToEmitRequests)
  {
    data.messages |= (uint32_t)HasFallen;
  }
  else if (prevFallenTime > fallenTimeToEmitRequests && data.fallenTime == 0.0f)
  {
    data.messages |= (uint32_t)HasRecoveredBalance;
  }

  //----------------------------------------------------------------------------------------------------------------------
  // Stagger
  //----------------------------------------------------------------------------------------------------------------------
  for (uint32_t i = 0; i < m_owner->data.numLegs; i++)
  {
    float legStepFraction = feedIn.legStepFractions[i];
    feedOut.legStepFractions[i] = legStepFraction;
  }

  //----------------------------------------------------------------------------------------------------------------------
  // Assist
  //----------------------------------------------------------------------------------------------------------------------
}

//----------------------------------------------------------------------------------------------------------------------
void BalanceBehaviourInterface::entry()
{
  // Reset this in case it was previously set to false (doesn't get cleared)
  data.enablePoseInput_BalancePose = true;
  data.enablePoseInput_ReadyPose = true;

  data.standingStillTime = 0.0f;
  data.fallenTime = 0.0f;
  data.runningTime = 0.0f;
  data.onGroundTime = 0.0f;
}

} // namespace eph
