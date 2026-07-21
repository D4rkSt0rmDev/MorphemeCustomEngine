// LegBrace module implementation (ported, in simplified form, from
// LegBraceImpl.cpp - see Brace.h/LegBrace.h for the scope-reduction notes).

#include "epinephrine/behaviours/LegBrace.h"

#include "epinephrine/behaviours/Leg.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void LegBrace::create(Leg* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* LegBrace::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void LegBrace::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  out.controlImportance = 0.0f;

  const ArmAndLegLimbSharedState& limbState = m_owner->m_owner->data.legLimbSharedStates[m_owner->data.childIndex];

  // Interpolate between protecting the pelvis (0) and protecting the chest (1).
  const float protectChestAmount = 0.3f;
  protectPoint = limbState.m_basePosition + (in.protectState.position - limbState.m_basePosition) * protectChestAmount;
  Vector3 toProtectPoint = protectPoint - in.protectState.position;
  // flatten toProtectPoint along the hazard normal
  toProtectPoint -= in.braceHazard.normal * in.braceHazard.normal.dot(toProtectPoint);

  const Environment::Patch& patch = in.braceHazard.patch;
  patch.nearestPoint(in.braceHazard.position + toProtectPoint, placePos);

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawLine(in.protectState.position, in.braceHazard.position, Vector3(1.0f, 1.0f, 1.0f));
    pDebugDrawInst->drawLine(protectPoint, placePos, Vector3(1.0f, 1.0f, 1.0f));
  }

  const float maxStiffness = m_owner->data.normalStiffness * 2.0f * in.braceHazardImportance;
  if (maxStiffness == 0.0f)
  {
    return; // not important enough to bother
  }

  // Approximate "masses": the body mass is about half the real mass (due to the softness of the
  // body); think of these as the force needed to get a unit acceleration from the pelvis, foot and
  // hazard point respectively.
  BraceDynamic dynamic;
  dynamic.init(
    m_owner->m_owner->data.totalMass * 0.5f,
    limbState.m_dynamicState.mass * 0.5f,
    patch.state.mass);
  dynamic.maxReachDistance = m_owner->data.length * 0.95f;
  dynamic.minReachDistance = m_owner->data.length * 0.2f;

  applyBraceDynamic(
    dynamic, *m_owner, in, data, limbState, out,
    protectPoint, placePos, false, dynamic.maxReachDistance, pDebugDrawInst);
}

//----------------------------------------------------------------------------------------------------------------------
void LegBrace::feedback(float EPH_UNUSED(timeStep), DebugInterface* EPH_UNUSED(pDebugDrawInst))
{
  const ArmAndLegLimbSharedState& limbState = m_owner->m_owner->data.legLimbSharedStates[m_owner->data.childIndex];

  // Data needed to choose which leg should brace: angle from the protect point to this foot vs.
  // to the intended brace target - closer feet (smaller angle) are preferred.
  BraceState braceState;
  Quat toFoot;
  toFoot.forRotation(placePos - protectPoint, limbState.m_endTM.translation() - protectPoint);
  braceState.error = toFoot.toRotationVector();
  // could use a moment of inertia or a predicted mass here instead
  braceState.mass = limbState.m_dynamicState.mass;
  feedOut.braceState = braceState;
}

} // namespace eph
