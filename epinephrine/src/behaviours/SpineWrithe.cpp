// SpineWrithe module implementation (ported from SpineWritheImpl.cpp).

#include "epinephrine/behaviours/SpineWrithe.h"

#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/behaviours/Spine.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void SpineWrithe::create(Spine* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* SpineWrithe::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
void SpineWrithe::entry()
{
  data.targetTM.identity();
  data.rng.setSeed(m_owner->m_owner->getAndBumpNetworkRandomSeed());
  data.lastResetTimer = 100000.0f; // Set to a really long time to be sure it starts at the entry.
}

//----------------------------------------------------------------------------------------------------------------------
void SpineWrithe::update(float timeStep, DebugInterface* pDebugDrawInst)
{
  out.controlImportance = 0.0f;
  if (in.writheParamsImportance == 0.0f)
    return;

  const WritheParameters& writheParams = in.writheParams;
  const SpineLimbSharedState& limbState = m_owner->m_owner->data.spineLimbSharedStates[m_owner->data.childIndex];

  if (data.lastResetTimer > writheParams.resetTargetTP) // Need to set a new target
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

    const Vector3 reachConeDir = limbState.m_reachLimit.getReachConeDir();

    // Work out a random rotation to add.
    float rTwist = data.rng.genFloat() * 2.0f - 1.0f;
    float rx = data.rng.genFloat() * 2.0f - 1.0f;
    float ry = data.rng.genFloat() * 2.0f - 1.0f;
    float rz = data.rng.genFloat() * 2.0f - 1.0f;
    // Twist clamped by amplitudeScale.
    const Vector3 writheTwist = reachConeDir * 2.0f * PI * writheParams.amplitudeScale * rTwist;
    // Add another random rotation without any twist.
    Vector3 writheRandom(rx, ry, rz);
    writheRandom -= writheRandom.dot(reachConeDir) * reachConeDir;
    writheRandom = writheRandom.getNormalised();
    // Yaw and pitch clamped based on the reach limit.
    writheRandom = writheRandom * cosf(limbState.m_reachLimit.m_angle) * writheParams.amplitudeScale;
    Matrix34 writheRotTM;
    writheRotTM.fromRotationVector(writheRandom + writheTwist);
    basedTM.multiply3x3(writheRotTM);

    // Work out a random translation to add.
    rx = data.rng.genFloat() * 2.0f - 1.0f;
    ry = data.rng.genFloat() * 2.0f - 1.0f;
    rz = data.rng.genFloat() * 2.0f - 1.0f;
    Vector3 writheTranslation(rx, ry, rz);
    writheTranslation = writheTranslation.getNormalised() * m_owner->data.spineLength * writheParams.amplitudeScale;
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
  currentTargetTM.multiply(limbState.m_rootTM);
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
