// ArmBrace module implementation (ported, in simplified form, from
// ArmBraceImpl.cpp - see Brace.h/ArmBrace.h for the scope-reduction notes).

#include "epinephrine/behaviours/ArmBrace.h"

#include "epinephrine/behaviours/Arm.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void ArmBrace::create(Arm* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* ArmBrace::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void ArmBrace::entry()
{
  data.doingBrace = false;
}

//----------------------------------------------------------------------------------------------------------------------
void ArmBrace::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  out.controlImportance = 0.0f;

  const ArmAndLegLimbSharedState& limbState = m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex];
  // don't try and brace if the hand is constrained (e.g. grabbing something)
  if (limbState.m_isConstrained)
  {
    return;
  }

  const LimbTransform& rootTM = limbState.m_rootTM;
  const Vector3 shoulderOffset = limbState.m_basePosition - m_owner->in.centreOfShoulders;
  placePos = in.braceHazard.position + shoulderOffset;
  m_owner->lowerTargetWhenBehindBack(in.braceHazard.position, placePos, shoulderOffset, pDebugDrawInst);

  data.importance = 0.0f;
  if (in.braceHazardImportance == 0.0f)
  {
    return; // hazard isn't important enough to react to
  }

  // Adjust the target to account for the pelvis/legs likely hitting the hazard first: shift the
  // hand's aim along the body's length in proportion to how much the pelvis is likely to hit first.
  {
    const Vector3 comPos = m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState.getPosition();
    Vector3 comToChestDir = m_owner->in.centreOfShoulders - comPos;
    const float toChestLength = comToChestDir.normaliseGetLength();
    const Vector3 forward = vCross(comToChestDir, rootTM.rightDirection());

    const float forwardAdjust = 0.5f; // ~30 degrees
    const Vector3 pelvisToChest = comToChestDir + forward * forwardAdjust;

    const float pelvisToChestDotNormal = pelvisToChest.dot(in.braceHazard.normal);
    const float modifiedPelvisToChestDotNormal = pelvisToChestDotNormal + forwardAdjust * forward.magnitude();
    const float liftScale = clampValue(modifiedPelvisToChestDotNormal, 0.0f, SCALE_DIST(0.4f));
    const float lift = toChestLength * liftScale;
    const Vector3 posShift = vCross(in.braceHazard.normal, rootTM.rightDirection());
    placePos += posShift * lift;

    Vector3 braceDir = vNormalise(placePos - in.protectState.position);
    float approachSinAngle = vCross(braceDir, comToChestDir).magnitude();
    // dimensionless hysteresis adjustment
    approachSinAngle *= data.doingBrace ? 1.3f : 0.7f;
    // don't brace with the arms if the legs/feet will be able to do that job
    if (fabsf(approachSinAngle) < 0.45f && pelvisToChest.dot(braceDir) < 0.0f)
    {
      data.doingBrace = false;
      return;
    }
    data.doingBrace = true;
  }

  // Rather than aiming at a fixed position, aim at the closest point on the hazard's patch.
  Vector3 targetPos;
  const Environment::Patch& patch = in.braceHazard.patch;
  patch.nearestPoint(placePos, targetPos);

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(placePos, SCALE_DIST(0.1f), Vector3(1.0f, 0.5f, 0.5f));
    pDebugDrawInst->drawPoint(targetPos, SCALE_DIST(0.05f), Vector3(0.5f, 1.0f, 1.0f));
  }

  // Approximate "masses": the body mass is about half the real mass (due to the softness of the
  // body); think of these as the force needed to get a unit acceleration from the chest, hand and
  // hazard point respectively.
  BraceDynamic dynamic;
  dynamic.init(
    m_owner->m_owner->data.totalMass * 0.5f,
    limbState.m_dynamicState.mass * 0.5f,
    patch.state.mass);
  dynamic.maxReachDistance = m_owner->data.length; // no maxArmExtensionScale param (manual-brace-only)
  dynamic.minReachDistance = m_owner->data.length * 0.2f;

  const float armClampLength = m_owner->data.length * 100.0f; // no clamping

  applyBraceDynamic(
    dynamic, *m_owner, in, data, limbState, out,
    in.protectState.position, targetPos, true, armClampLength, pDebugDrawInst);
}

//----------------------------------------------------------------------------------------------------------------------
void ArmBrace::feedback(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  feedOut.rootRotationRequestImportance = 0.0f;

  const ArmAndLegLimbSharedState& limbState = m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex];
  if (limbState.m_isConstrained)
  {
    return;
  }

  // if we're bracing, twist the spine to help reach the target
  if (data.importance != 0.0f)
  {
    Vector3 braceDirection = data.reachDirection;
    const LimbTransform& rootTM = limbState.m_rootTM;

    // flatten most of the vertical component, so the brace twists the spine without bending it too much
    const float removeVerticalAmount = 0.75f;
    const Vector3 mostlyFlattenedDirection =
      braceDirection - rootTM.upDirection() * (removeVerticalAmount * rootTM.upDirection().dot(braceDirection));
    braceDirection = vNormalise(mostlyFlattenedDirection);

    Quat rotateToBraceDir;
    rotateToBraceDir.forRotation(limbState.m_reachLimit.getReachConeDir(), braceDirection);

    RotationRequest request(rotateToBraceDir.toRotationVector(), SCALING_SOURCE);
    request.imminence = data.imminence;

    feedOut.rootRotationRequest = request;
    feedOut.rootRotationRequestImportance = 1.0f;

    if (pDebugDrawInst)
    {
      pDebugDrawInst->drawVector(rootTM.translation(), request.rotation, Vector3(1.0f, 0.5f, 0.0f));
    }
  }
}

} // namespace eph
