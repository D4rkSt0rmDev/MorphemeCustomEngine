// ArmWrithe module implementation (ported from ArmWritheImpl.cpp).

#include "epinephrine/behaviours/ArmWrithe.h"

#include "epinephrine/behaviours/Arm.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void ArmWrithe::create(Arm* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* ArmWrithe::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void ArmWrithe::entry()
{
  data.targetTM.identity();
  data.rng.setSeed(m_owner->m_owner->getAndBumpNetworkRandomSeed());
  data.lastResetTimer = 100000.0f; // Set to a really long time to be sure it starts at the entry.
}

//----------------------------------------------------------------------------------------------------------------------
void ArmWrithe::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  out.controlImportance = 0.0f;
  if (in.writheParamsImportance == 0.0f)
    return;

  const WritheParameters& writheParams = in.writheParams;
  const ArmAndLegLimbSharedState& limbState = m_owner->m_owner->data.armLimbSharedStates[m_owner->data.childIndex];

  if (data.lastResetTimer > writheParams.resetTargetTP)
  {
    // Work out the based TM in root's space.
    Matrix34 basedTM = writheParams.defaultPoseEndRelativeToRoot;
    if (!writheParams.basedOnDefaultPose)
    {
      Matrix34 rootTM = limbState.m_rootTM;
      Matrix34 endTM = limbState.m_endTM;
      rootTM.invertFast();
      basedTM.multiply(endTM, rootTM);
    }

    // Work out a random translation to add.
    const uint32_t childIndex = (uint32_t)m_owner->data.childIndex;
    const float rx = data.rng.genFloat(-0.5f, 0.5f, childIndex);
    const float ry = data.rng.genFloat(-0.5f, 0.5f, childIndex);
    const float rz = data.rng.genFloat(-0.5f, 0.5f, childIndex);
    Vector3 writheTranslation(rx, ry, rz);
    writheTranslation.fastNormalise();
    writheTranslation = writheTranslation * m_owner->data.length * writheParams.amplitudeScale;
    basedTM.translation() += writheTranslation;
    data.targetTM = basedTM;
    data.lastResetTimer = 0.0f; // Reset timer.
  }

  // Send control struct.
  LimbControl& control = out.control;
  control.reinit(
    m_owner->data.normalStiffness * writheParams.stiffnessScale,
    m_owner->data.normalDampingRatio,
    m_owner->data.normalDriveCompensation * writheParams.driveCompensationScale);
  control.setExpectedRootForTarget(
    limbState.m_rootTM,
    1.0f,
    limbState.m_rootData.velocity,
    limbState.m_rootData.angularVelocity);
  Matrix34 currentTargetTM = data.targetTM;
  currentTargetTM.multiply(limbState.m_rootTM); // Convert to world space.
  control.setTargetPos(currentTargetTM.translation(), 1.0f, limbState.m_rootData.velocity);
  control.setTargetOrientation(currentTargetTM, 1.0f, limbState.m_rootData.angularVelocity);
  control.setControlAmount(writheControl, 1.0f);
  control.setGravityCompensation(1.0f);
  out.controlImportance = 1.0f;

  // Store data.
  data.lastResetTimer += timeStep; // Update timer.

  if (pDebugDrawInst)
  {
    pDebugDrawInst->drawMatrix(currentTargetTM, SCALE_DIST(1.0f));
  }
}

} // namespace eph
