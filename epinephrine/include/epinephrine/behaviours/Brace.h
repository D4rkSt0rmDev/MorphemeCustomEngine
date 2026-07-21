#pragma once

// Brace helpers: shared "reach out to intercept an incoming hazard" logic for
// the arm and leg brace modules (ported from Helpers/Brace.h + Brace.inl).
//
// Deviation note: the reference also has a "buffer/cushion" mode entered once
// the limb is already touching the hazard (matching its velocity instead of
// intercepting it), selected via per-shape contact-ID tracking
// (getRootInContactWithPatchShapeID/getLimbInContactWithPatchShapeID) that
// isn't ported. This only implements the intercept (pre-contact, "reach out
// and brace") mode, which is the visually characteristic part of bracing;
// post-contact cushioning is a follow-up.

#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/BraceDynamic.h"
#include "epinephrine/behaviours/Environment.h"
#include "epinephrine/behaviours/LimbControl.h"
#include "epinephrine/behaviours/LimbSharedState.h"
#include "epinephrine/core/DebugDraw.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
struct BraceUpdateInputs
{
  BraceHazard braceHazard;
  float braceHazardImportance = 0.0f;
  BodyState protectState; ///< state (pos/vel/acc/mass) of the body part being protected (e.g. the chest)
  float swivelAmount = 0.0f;
  float swivelAmountImportance = 0.0f;
  bool shouldBrace = true; ///< for legs: whether BraceChooser picked this leg to brace (ignored by arms)
};

struct BraceData
{
  Vector3 reachDirection{Vector3::InitZero};
  float imminence = 0.0f;
  float importance = 0.0f;
  bool doingBrace = false;
};

struct BraceOutputs
{
  LimbControl control;
  float controlImportance = 0.0f;
};

//----------------------------------------------------------------------------------------------------------------------
// Module-independent brace function, shared between arms and legs.
template<typename OwnerType>
inline void applyBraceDynamic(
  BraceDynamic& dynamic,
  OwnerType& owner,
  BraceUpdateInputs& in,
  BraceData& data,
  const ArmAndLegLimbSharedState& limbState,
  BraceOutputs& out,
  const Vector3& protectPoint,
  const Vector3& hazardPosition,
  bool armBrace,
  float clampLength,
  DebugInterface* pDebugDrawInst)
{
  const DimensionalScaling& scaling = owner.data.dimensionalScaling;

  data.importance = 0.0f;
  out.controlImportance = 0.0f;

  // Apply some acceleration to the protect velocity for a slightly improved prediction.
  const float impactTime = scaling.scaleTime(1.0f);
  const Vector3 accOffset = in.protectState.acceleration * (0.5f * impactTime);
  const SpatialTarget protectVec(protectPoint, in.protectState.velocity + accOffset);
  const SpatialTarget hazardVec(hazardPosition, in.braceHazard.velocity);

  const float midStiffness = owner.data.normalStiffness;
  const float maxStiffness = owner.data.normalStiffness * 2.0f * in.braceHazardImportance;
  const Vector3 hazardNormal = in.braceHazard.normal;
  const SpatialTarget handFoot(limbState.m_endTM.translation(), limbState.m_endData.velocity);

  const Vector3 toHazard = hazardVec.position - protectVec.position;
  data.reachDirection = vNormalise(toHazard);
  if ((hazardVec.velocity - protectVec.velocity).dot(data.reachDirection) >= 0.0f)
  {
    return; // no point bracing if the hazard isn't approaching
  }

  dynamic.setPositions(protectVec.position, handFoot.position, hazardVec.position);
  dynamic.setVelocities(protectVec.velocity, handFoot.velocity, hazardVec.velocity);

  const Vector3 interceptVelLocal{Vector3::InitZero};
  const float interceptTime = dynamic.findInterceptTime(data.reachDirection, interceptVelLocal);
  if (interceptTime < 0.001f)
  {
    return; // not dealing with having already been hit here (see file header deviation note)
  }
  data.imminence = 1.0f / interceptTime;

  ProcessRequest process;
  data.importance =
    process.processRequest(1.0f, data.imminence, midStiffness, 1.0f, owner.m_owner->data.minStiffnessForActing, maxStiffness);
  if (data.importance == 0.0f)
  {
    return;
  }
  Vector3 interceptPos = hazardVec.position + hazardVec.velocity * interceptTime;

  // Clamp the magnitude so the limb doesn't try to overstraighten.
  Vector3 toEnd = interceptPos - limbState.m_basePosition;
  const float toEndLen = toEnd.normaliseGetLength();
  if (toEndLen > clampLength)
  {
    toEnd *= clampLength;
  }
  else
  {
    toEnd *= toEndLen;
  }
  interceptPos = limbState.m_basePosition + toEnd;

  const float interceptDampingRatio = 0.8f; // ~ideal damping ratio for interceptions
  LimbControl control(midStiffness * process.stiffnessScale, interceptDampingRatio, owner.data.normalDriveCompensation);
  control.setGravityCompensation(1.0f);
  // Note: the IK system substantially increases the influence of the normal/orientation weight
  // when it's greater than the position weight.
  control.setTargetPos(interceptPos, 0.99f);
  // Keeps the end effector from "rolling over" the hazard surface at high tangential impact speed.
  control.setTargetNormal(hazardNormal, 1.0f);
  control.setEndSupportAmount(0.0f);
  control.setExpectedRootForTarget(limbState.m_rootTM, 1.0f, Vector3(Vector3::InitZero), limbState.m_rootData.angularVelocity * 0.5f);
  control.setControlAmount(interceptControl, 1.0f);
  // Increase the skin width to reduce the chance of penetrating the hazard.
  control.setSkinWidthIncrease(scaling.scaleDist(0.2f));

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawPoint(interceptPos, scaling.scaleDist(0.05f), Vector3(0.6f, 0.0f, 0.6f));
  }

  if (in.swivelAmountImportance > 0.0f)
  {
    control.setSwivelAmount(in.swivelAmount);
  }

  if (!armBrace) // legs: only brace if reachable and BraceChooser picked this leg
  {
    const Vector3 checkPos = control.getTargetPos();
    if (!owner.canReachPoint(checkPos, data.doingBrace))
      return;
    if (!in.shouldBrace)
      return;
  }

  out.control = control;
  out.controlImportance = data.importance;
}

} // namespace eph
