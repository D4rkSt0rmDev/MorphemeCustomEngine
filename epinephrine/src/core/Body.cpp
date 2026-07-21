#include "epinephrine/core/Body.h"

#include <cmath>
#include <malloc.h>
#include <new>
#include <vector>

#include "PxPhysicsAPI.h"

#include "epinephrine/core/BodyDef.h"
#include "epinephrine/core/GravityCompensation.h"
#include "epinephrine/core/Limb.h"
#include "epinephrine/core/LimbDef.h"
#include "epinephrine/math/GeomUtils.h"
#include "epinephrine/math/MathUtils.h"
#include "epinephrine/rig/RigPhysX.h"
#include "epinephrine/rig/PhysXConversions.h"

namespace
{

// Debug draw colours.
const eph::Vector3 kColourWhite(1.0f, 1.0f, 1.0f);
const eph::Vector3 kColourRed(1.0f, 0.0f, 0.0f);
const eph::Vector3 kColourOrange(1.0f, 0.647f, 0.0f);
const eph::Vector3 kColourBlue(0.0f, 0.0f, 1.0f);

//----------------------------------------------------------------------------------------------------------------------
// Twist-lean decomposition: like twist-swing but in radians (twist angle about
// the joint x-axis, lean angles in the swing plane) rather than tan-quarter-angle space.
void quatToTwistLean(const eph::Quat& q, eph::Vector3& tl)
{
  eph::Vector3 ts;
  eph::GeomUtils::quatToTwistSwing(q, ts);

  const float& t = ts.x;
  const float& s1 = ts.y;
  const float& s2 = ts.z;

  tl.x = 4.0f * atanf(t);
  float tanQuarterTheta = sqrtf(s1 * s1 + s2 * s2);
  if (tanQuarterTheta < 1e-6f)
  {
    tl.y = s1;
    tl.z = s2;
  }
  else
  {
    float scale = 4.0f * atanf(tanQuarterTheta) / tanQuarterTheta;
    tl.y = scale * s1;
    tl.z = scale * s2;
  }
}

//----------------------------------------------------------------------------------------------------------------------
void twistleanToQuat(const eph::Vector3& tl, eph::Quat& q)
{
  eph::Vector3 ts;
  float& t = ts.x;
  float& s1 = ts.y;
  float& s2 = ts.z;

  t = tanf(tl.x / 4.0f);
  float theta = sqrtf(tl.y * tl.y + tl.z * tl.z);
  if (theta < 1e-6f)
  {
    s1 = tl.y;
    s2 = tl.z;
  }
  else
  {
    float scale = tanf(theta / 4.0f) / theta;
    s1 = scale * tl.y;
    s2 = scale * tl.z;
  }

  eph::GeomUtils::twistSwingToQuat(ts, q);
}

//----------------------------------------------------------------------------------------------------------------------
// Compute the scaling factors that convert values appropriate for the reference
// character into values suitable for the actual character, from its size, mass
// and gravity. The reference numbers are chosen so that the scales come out as
// 1 on the character the behaviours were tuned on.
void setDimensionalScalingFromRig(
  eph::DimensionalScaling& scaling,
  const eph::Rig& rig,
  const eph::Vector3& gravityVec)
{
  float gravity = gravityVec.magnitude();
  float bodyMass = rig.calculateMass();
  float bodyLength = rig.getRigDef()->getBindPoseDimensions().magnitude();

  const float referenceGravity = 9.8f;
  const float referenceLength = 2.0137229f;
  const float referenceMass = 75.924644f;

  if (gravity > 0.0f)
  {
    scaling.m_timeScale = sqrtf(bodyLength / gravity) / sqrtf(referenceLength / referenceGravity);
  }
  else
  {
    scaling.m_timeScale = 1.0f;
  }

  scaling.m_distScale = bodyLength / referenceLength;
  scaling.m_massScale = bodyMass / referenceMass;
}

} // anonymous namespace

namespace eph
{

#if defined(_DEBUG)
Body::DebugCallback* Body::m_prePhysDebugCallback = 0;
#endif // defined(_DEBUG)

//----------------------------------------------------------------------------------------------------------------------
void Body::setUserContactHandler(UserContactHandler* handler)
{
  m_userContactHandler = handler;
  // TODO: forward the handler to the contact feedback module once it is ported.
}

//----------------------------------------------------------------------------------------------------------------------
RigConstraint* Body::createRigConstraint(
  const uint32_t EPH_UNUSED(partIndexA),
  const Matrix34& EPH_UNUSED(partJointFrameA),
  const uint32_t EPH_UNUSED(partIndexB),
  const Matrix34& EPH_UNUSED(partJointFrameB))
{
  // TODO: create the constraint through the rig constraint manager once that
  // module is ported (m_rigConstraintManager stays null until then).
  return 0;
}

//----------------------------------------------------------------------------------------------------------------------
void Body::destroyRigConstraint(const uint32_t EPH_UNUSED(partIndexA), const uint32_t EPH_UNUSED(partIndexB))
{
  // TODO: destroy the constraint through the rig constraint manager once that
  // module is ported.
}

//----------------------------------------------------------------------------------------------------------------------
LimbInterface& Body::getLimbInterface(uint32_t i)
{
  EPH_ASSERT(i < m_definition->m_numLimbs);
  return m_limbs[i];
}

//----------------------------------------------------------------------------------------------------------------------
const LimbInterface& Body::getLimbInterface(uint32_t i) const
{
  EPH_ASSERT(i < m_definition->m_numLimbs);
  return m_limbs[i];
}

//----------------------------------------------------------------------------------------------------------------------
Limb& Body::getLimb(uint32_t i)
{
  EPH_ASSERT(i < m_definition->m_numLimbs);
  return m_limbs[i];
}

//----------------------------------------------------------------------------------------------------------------------
const Limb& Body::getLimb(uint32_t i) const
{
  EPH_ASSERT(i < m_definition->m_numLimbs);
  return m_limbs[i];
}

//----------------------------------------------------------------------------------------------------------------------
Body* Body::createInstance(
  BodyDef*        bodyDef,
  Rig*            physicsRig,
  physx::PxScene* physicsScene,
  int             animSetIndex,
  bool            addPartsToInteraction)
{
  // Body contains 16-byte aligned math members, so it needs 16-byte aligned storage.
  Body* body = (Body*) _aligned_malloc(sizeof(Body), 16);
  EPH_ASSERT(body);
  new (body) Body();
  EPH_ASSERT(physicsRig->getUserData() == 0);
  physicsRig->setUserData(body);
  body->create(bodyDef, physicsScene);
  body->initialise(physicsRig, animSetIndex, addPartsToInteraction);
  // TODO: initialise the contact feedback for this rig once that module is ported.
  return body;
}

//----------------------------------------------------------------------------------------------------------------------
void Body::destroyInstance(Body*  body)
{
  // TODO: deinitialise the contact feedback for this rig once that module is ported.
  body->destroy();
  body->~Body();
  _aligned_free(body);
}

//----------------------------------------------------------------------------------------------------------------------
void Body::create(BodyDef* bodyDef, physx::PxScene* physicsScene)
{
  m_physicsRig = 0;
  m_userContactHandler = 0;
  m_physicsScene = physicsScene;
  m_definition = bodyDef;
  // Limb contains 16-byte aligned math members, so the array needs 16-byte aligned storage.
  m_limbs = (Limb*) _aligned_malloc(sizeof(Limb) * m_definition->m_numLimbs, 16);
  EPH_ASSERT(m_limbs);
  for (uint32_t i = 0; i < m_definition->m_numLimbs; ++i)
  {
    new(&m_limbs[i]) Limb();
    m_limbs[i].create(m_definition->m_limbDefs[i], this);
  }

  // Gravity compensation is instantiated here; the rig-constraint manager lives in a module
  // that is not ported yet, so that pointer stays null.
  m_gravComp = new GravityCompensation();
  m_gravComp->init((int)m_definition->m_numLimbs, m_limbs);
  m_rigConstraintManager = 0;

  // setup the debug-draw and feature flags
  for (int i = 0; i < kNumDebugDrawFlags; ++i)
  {
    m_debugDrawFlags[i] = false;
  }
  for (int i = 0; i < kNumFeatureFlags; ++i)
  {
    m_featureFlags[i] = false;
  }
}

//----------------------------------------------------------------------------------------------------------------------
// sum mass over limbs
void Body::calculateMass()
{
  m_mass = 0.0f;
  for (uint32_t i = 0; i < m_definition->m_numLimbs; ++i)
    m_mass += m_limbs[i].getMass();
}

//----------------------------------------------------------------------------------------------------------------------
// scalar mass weighted avg of limb positions/orientations
void Body::updateCentreOfMass()
{
  // reset position component to zero ready for summation
  m_centreOfMass.setToZero();
  m_mass = 0.0f;

  // sum over limbs
  for (int i = 0; i < getNumLimbs(); ++i)
  {
    m_centreOfMass += m_limbs[i].getMass() * m_limbs[i].getCentreOfMass(); // mass weighted position
    m_mass += m_limbs[i].getMass();
  }
  m_centreOfMass /= m_mass;
}

//----------------------------------------------------------------------------------------------------------------------
void Body::updateContactState()
{
  m_isInContact = false;

  for (int limbIndex(0); !m_isInContact && (limbIndex < getNumLimbs()) ; ++limbIndex)
  {
    m_isInContact |= m_limbs[limbIndex].isInContact();
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Body::initialise(
  Rig*  physicsRig,
  int   animSetIndex,
  bool  addPartsToInteraction)
{
  m_physicsRig = physicsRig;

  setDimensionalScalingFromRig(m_dimensionalScaling, *physicsRig, fromPxVec3(m_physicsScene->getGravity()));

  for (int i = 0; i < MAX_NUM_LINKS; i++)
  {
    m_softLimitAdjustment[i] = 0.0f;
    m_softLimitStiffnessScale[i] = 1.0f;
    m_outputEnabledOnJoints[i] = true;
  }

  // TODO: create the per-part interaction user data once that module is ported.

  for (uint32_t i = 0; i < m_definition->m_numLimbs; ++i)
  {
    m_limbs[i].initialise();
  }

  // Feed the gravity compensation with the limb chain topology and the current gravity.
  if (m_gravComp)
  {
    m_gravComp->setGravity(getTotalGravity());
    for (uint32_t i = 0; i < m_definition->m_numLimbs; ++i)
    {
      LimbDef& limbDef = *m_limbs[i].getDefinition();
      m_gravComp->setLimbLength(i, limbDef.m_numPartsInChain);
      for (uint32_t j = 0; j < limbDef.m_numPartsInChain; ++j)
      {
        m_gravComp->setLimbBodyIndex(i, j, limbDef.getPhysicsRigPartIndex(j));
      }
    }
  }

  // TODO: pass the scene gravity to the gravity compensation once it is ported.

  // Operating params
  for (uint32_t iLimb = 0; iLimb < m_definition->getNumLimbs(); ++iLimb)
  {
    LimbIK::OperatingParams& OPs = m_limbs[iLimb].getIK().m_OP;
    LimbDef& limbDef = *m_limbs[iLimb].getDefinition();
    OPs.m_neutralPoseWeight = limbDef.m_neutralPoseWeight;
    OPs.m_useGuidePose = false;

    uint32_t numJoints = m_limbs[iLimb].getNumJointsInChain();
    for (uint32_t iJoint = 0 ; iJoint < numJoints ; ++iJoint)
    {
      if (limbDef.m_activeGuidePoseJoints[iJoint])
      {
        OPs.m_guidePoseWeights[iJoint] = limbDef.m_guidePoseWeight;
        if (limbDef.m_guidePoseWeight > 0.0f)
          OPs.m_useGuidePose = true;

      }
      else
      {
        OPs.m_guidePoseWeights[iJoint] = 0.0f;
      }
      OPs.m_positionWeights[iJoint] = limbDef.m_positionWeights[iJoint];
      OPs.m_orientationWeights[iJoint] = limbDef.m_orientationWeights[iJoint];
    }
  }

  m_centreOfMass.setToZero();
  calculateMass();

  m_doingPoseModification = false;

#if defined(_DEBUG)
  for (int i = 0 ; i < m_maxNumDebugJointControls ; ++i)
  {
    m_debugJointControls[i].childPart = 0;
    m_debugJointControls[i].debugEnabled = false;
    m_debugJointControls[i].ts.setToZero();
  }
#endif

  m_extraGravity.setToZero();

  // defaults for features and debug draw flags
  for (int i = 0; i < kNumDebugDrawFlags; ++i)
  {
    m_debugDrawFlags[i] = false;
  }
  for (int i = 0; i < kNumFeatureFlags; ++i)
  {
    m_featureFlags[i] = true;
  }
  // can turn hamstrings off here
  setFeatureFlag(kFeatureHamstrings, true);
  m_hamstringStiffness = 0.0f;
  m_softLimitStiffness = 0.0f;
  m_animSetIndex = animSetIndex;

  // Per-shape data on the parts is needed so that other characters can interact
  // with the individual parts; it belongs to the interaction module, which is
  // not ported yet.
  if (addPartsToInteraction)
  {
    // TODO: create the per-shape interaction data for every shape of every part.
  }
}

//----------------------------------------------------------------------------------------------------------------------
int Body::getRootLimbIndex() const
{
  return m_definition->m_rootLimbIndex;
}

//----------------------------------------------------------------------------------------------------------------------
void Body::destroy()
{
  // TODO: release the per-part interaction user data and the per-shape
  // interaction data once that module is ported.

  for (uint32_t i = 0; i < m_definition->m_numLimbs; ++i)
  {
    m_limbs[i].destroy();
    (&m_limbs[i])->~Limb();
  }
  _aligned_free(m_limbs);
  m_limbs = 0;

  if (m_gravComp)
  {
    m_gravComp->deinit();
    delete m_gravComp;
    m_gravComp = 0;
  }

  if (m_rigConstraintManager)
  {
    // TODO: clear and free the rig constraint manager once that module is ported.
  }
}

//----------------------------------------------------------------------------------------------------------------------
/// This class simulates spring constraints that are connected over several joints (e.g. the
/// hamstring). It does so by modifying the strength, damping and target angle of each joint, in much
/// the same way as the soft limits do other than spanning multiple joints - the main difference is
/// that the hamstrings don't weaken if the limb has full strength.

class Hamstring
{
public:

  void setLimbIndex(int index, Limb* limbs)
  {
    m_limbIndex = index;
    m_excess = 0.0f;
    m_numJoints = limbs[index].getNumJointsInChain();
    EPH_ASSERT(m_numJoints <= m_maxJointsInLimb);
    for (int i = 0; i < m_numJoints; i++)
    {
      m_jointIndices[i] = limbs[index].getPhysicsRigJointIndex(i);
    }
  }

  //--------------------------------------------------------------------------------------------------------------------
  void setBendScale(int index, const Vector3& scale)
  {
    // We swap swing1 and swing2 here due to us having a different convention to the physics
    // engine. This could be done at the point where variables s1 and s2 become the vector in
    // limbDef. Note that both are twist-lean.
    m_bendScale[index].x = scale.x;
    m_bendScale[index].y = scale.z;
    m_bendScale[index].z = scale.y;
  }

  //--------------------------------------------------------------------------------------------------------------------
  void apply(Body::PerLinkData* linkData, float hamstringStrength)
  {
    float total = 0.0f;
    float totalStrength = 0.0f;
    for (int i = 0; i < m_numJoints; i++)
    {
      int index = m_jointIndices[i];
      total += linkData[index].currentAngle.dot(m_bendScale[i]);
      totalStrength += m_bendScale[i].magnitudeSquared();
    }
    total /= 1e-10f + totalStrength;
    m_excess = total - m_bendTotal;
    if (m_excess <= 0.0f) // inside the hamstrings, so we don't need to adjust anything
      return;

    for (int i = 0; i < m_numJoints; i++)
    {
      int index = m_jointIndices[i];
      Vector3 limited = linkData[index].currentAngle - m_bendScale[i] * m_excess;
      EPH_ASSERT(linkData[index].strength + hamstringStrength >  0.0f);
      // We adjust the targetRot twist and swing for each joint, to affect the coupled limit. This
      // calculates the corrected target that provides the acceleration from two targets (the
      // original and the limited one), assuming the total strength is the sum of the normal and
      // coupled strengths.
      linkData[index].targetRot = (limited * hamstringStrength + linkData[index].targetRot * linkData[index].strength) /
                                  (linkData[index].strength + hamstringStrength);
      // we also need to increase the strength given that we've hit a limit
      linkData[index].strength += hamstringStrength;
      linkData[index].applyThisPart = true;
    }
  }

  //--------------------------------------------------------------------------------------------------------------------
  void updateJointsToCalculate(bool* doSoftLimits)
  {
    for (int i = 0; i < m_numJoints; i++)
    {
      doSoftLimits[m_jointIndices[i]] = true;
    }
  }

  //--------------------------------------------------------------------------------------------------------------------
  // Basically the idea here is to draw the limb like a fishing rod, so a wire goes through spokes
  // attached to each joint the limit acts like this springy wire is constraining the limb. (Wire
  // goes red when limit breached)
  void draw(
    Rig* physicsRig,
    Body::PerLinkData* EPH_UNUSED(linkData),
    DebugInterface* pDebugDrawInst,
    const DimensionalScaling& dimensionalScaling
    )
  {
    Vector3 lastOffset(0, 0, 0);
    for (int i = 0; i < m_numJoints; i++)
    {
      int index = m_jointIndices[i];
      const SixDOFJointDef& jointDef = physicsRig->getRigDef()->getJointDef(index);

      // get joint frame on either side
      Matrix34 frame1ToParentPart = jointDef.m_parentPartFrame;
      Matrix34 parentPartToWorld = physicsRig->getPart(jointDef.m_parentPartIndex)->getTransform();
      Matrix34 frame1World;
      frame1World.multiply(frame1ToParentPart, parentPartToWorld);
      Matrix34 frame2ToChildPart = jointDef.m_childPartFrame;
      Matrix34 childPartToWorld = physicsRig->getPart(jointDef.m_childPartIndex)->getTransform();
      Matrix34 frame2World;
      frame2World.multiply(frame2ToChildPart, childPartToWorld);

      // Calculate an offset, this isn't guaranteed to be good visual for every rig, just ones that
      // are similar in setup to the reference character
      Vector3 offsetParent = frame1World.r[0] * m_bendScale[i].y +
        frame1World.r[1] * fabsf(m_bendScale[i].x) + frame1World.r[2] * (m_bendScale[i].x - m_bendScale[i].z);
      Vector3 offsetChild  = frame2World.r[0] * m_bendScale[i].y +
        frame2World.r[1] * fabsf(m_bendScale[i].x) + frame2World.r[2] * (m_bendScale[i].x - m_bendScale[i].z);

      Vector3 offsetWorld(0, 0, 0);
      if (i)
      {
        offsetWorld += offsetChild;
      }
      if (i < m_numJoints - 1)
      {
        offsetWorld += offsetParent;
      }
      // length of offset is proportional to bendScale
      offsetWorld = frame1World.r[3] + vNormalise(offsetWorld) * m_bendScale[i].magnitude();

      pDebugDrawInst->drawMatrix(frame1World, dimensionalScaling.scaleDist(0.2f));
      pDebugDrawInst->drawMatrix(frame2World, dimensionalScaling.scaleDist(0.4f));
      pDebugDrawInst->drawLine(frame1World.r[3], offsetWorld, kColourWhite);

      if (i)
      {
        if (m_excess > 0.0f)
        {
          pDebugDrawInst->drawLine(offsetWorld, lastOffset, kColourRed);
        }
        else
        {
          pDebugDrawInst->drawLine(offsetWorld, lastOffset, kColourBlue);
        }
      }
      lastOffset = offsetWorld;
    }
  }

  static const int m_maxJointsInLimb = 6;
  // bend scales are sensitivities, if you make them larger, then the limit will be reached quickly if this joint bends
  Vector3 m_bendScale[m_maxJointsInLimb];
  float m_bendTotal;
  float m_excess;
  int m_numJoints;
  int m_jointIndices[m_maxJointsInLimb];
  int m_limbIndex;
};

//----------------------------------------------------------------------------------------------------------------------
Vector3 Body::getTotalGravity() const
{
  return fromPxVec3(m_physicsScene->getGravity()) + m_extraGravity;
}

//----------------------------------------------------------------------------------------------------------------------
// Determines the limb/part index associated with the given actor or returns false if the actor is
// not part of the body. Note that indices determined in this way are unique because although root
// parts of each limb are also parts of the spine limb, these parts are always identified as parts
// of the spine
//----------------------------------------------------------------------------------------------------------------------
LimbTypeEnum::Type Body::getActorLimbPartIndex(
  const physx::PxActor* actor, int& limbRigIndex, int& partLimbIndex) const
{
  limbRigIndex = partLimbIndex = -1;

  // this is a harmless assert but possibly a sign that something has gone awry since
  // asking for the limb part index of no actor makes little sense
  EPH_ASSERT(actor);

  // if actor pointer is null release code should just return without searching
  if (!actor)
  {
    return LimbTypeEnum::L_unknown;
  }

  // for each limb in the body
  // i iterates over limbs
  int32_t numLimbs = m_definition->m_numLimbs;
  for (int32_t i = 0; (limbRigIndex == -1) && (i < numLimbs); ++i)
  {
    const Limb& limb = getLimb(i);
    // for each part j iterates over each part in the limb
    int32_t numParts = limb.getTotalNumParts();
    // skip root part except on the root limb (i.e. the spine, see comment above)
    int32_t jBegin = (i == getRootLimbIndex() ? 0 : 1);
    for (int32_t j = jBegin; (partLimbIndex == -1) && (j < numParts); ++j)
    {
      const RigPartPhysX* part = static_cast<const RigPartPhysX*>(limb.getPart(j));

      // if match found
      if (part->getActor() == actor)
      {
        // populate results
        //
        limbRigIndex = i;
        partLimbIndex = j;
        return limb.getType();
      }
    }
  }
  return LimbTypeEnum::L_unknown;
}

//----------------------------------------------------------------------------------------------------------------------
// As getActorLimbPartIndex but for parts that are currently being keyframed. The rig has a
// single actor per part that is switched to kinematic while it is keyframed, so the same
// actor pointer is matched here.
LimbTypeEnum::Type Body::getKinematicActorLimbPartIndex(
  const physx::PxActor* actor, int& limbRigIndex, int& partLimbIndex) const
{
  limbRigIndex = partLimbIndex = -1;

  // for each limb in the body
  // i iterates over limbs
  int32_t numLimbs = m_definition->m_numLimbs;
  for (int32_t i = 0; (limbRigIndex == -1) && (i < numLimbs); ++i)
  {
    const Limb& limb = getLimb(i);

    // for each part j iterates over each part in the limb
    int32_t numParts = limb.getTotalNumParts();
    // skip root part except on the root limb (i.e. the spine, see comment above)
    int32_t jBegin = (i == getRootLimbIndex() ? 0 : 1);
    for (int32_t j = jBegin; (partLimbIndex == -1) && (j < numParts); ++j)
    {
      const RigPartPhysX* part = static_cast<const RigPartPhysX*>(limb.getPart(j));

      // if match found
      if (part->getActor() == actor)
      {
        // populate results
        //
        limbRigIndex = i;
        partLimbIndex = j;
        return limb.getType();
      }
    }
  }
  return LimbTypeEnum::L_unknown;
}

// get the actor pointer from a limb part index
//----------------------------------------------------------------------------------------------------------------------
const RigPart* Body::getPartFromLimbPartIndex(const int limbRigIndex, const int partLimbIndex) const
{
  // for each limb in the body
  // i iterates over limbs
  int32_t numLimbs = m_definition->m_numLimbs;
  EPH_ASSERT(limbRigIndex >= 0 && limbRigIndex < numLimbs);

  if (limbRigIndex >= 0 && limbRigIndex < numLimbs)
  {
    const Limb& limb = getLimb(limbRigIndex);

    int32_t numParts = limb.getTotalNumParts();
    EPH_ASSERT(partLimbIndex >= 0 && partLimbIndex < numParts);

    if (partLimbIndex >= 0 && partLimbIndex < numParts)
    {
      return limb.getPart(partLimbIndex);
    }
  }

  return (const RigPart*)0;
}

//----------------------------------------------------------------------------------------------------------------------
LimbTypeEnum::Type Body::getLimbTypeFromLimbPartIndex(int32_t limb, int32_t part) const
{
  // not a body part
  if (limb == -1 || part == -1)
  {
    return LimbTypeEnum::L_unknown;
  }

  if (limb >= getNumLimbs())
  {
    EPH_ASSERT_MSG(limb < getNumLimbs(), "Bad limb index");
    return LimbTypeEnum::L_unknown;
  }
  else if (part >= (int32_t)getLimb(limb).getTotalNumParts())
  {
    EPH_ASSERT_MSG(part < (int32_t)getLimb(limb).getTotalNumParts(), "Bad part index");
    return LimbTypeEnum::L_unknown;
  }
  return getLimb(limb).getType();
}

//----------------------------------------------------------------------------------------------------------------------
void Body::prePhysicsStep(float timeDelta, DebugInterface* pDebugDrawInst)
{
  EPH_ASSERT(timeDelta >= 0.0f);
  if (timeDelta == 0.0f)
  {
    return; // Nothing needs updating.
  }

  static int s_dbgEntryCount = 0;
  if (::getenv("CE_DEBUG_EPH") && (s_dbgEntryCount++ % 360 == 0))
  {
    std::printf("[BodyDbg] Body::prePhysicsStep entered, limb0 enabled=%d\n",
      (int)m_limbs[0].getIsOutputEnabledOnAnyJoint());
  }

#if defined(_DEBUG)
  const int maxNumJointsInRig = 50;
  EPH_ASSERT(maxNumJointsInRig >= (int) m_physicsRig->getNumJoints());
#endif

  //////////////////////////////////////////////////////////////////////////
  // limb update: IK etc...
  ////////////////////////////////////////////////////////////////////////
  for (uint32_t i = 0; i < m_definition->m_numLimbs; ++i)
  {
    Limb& limb = m_limbs[i];
    // If we have no output, don't process the limb (is this correct?).
    if (limb.getIsOutputEnabledOnAnyJoint())
    {
      static int s_dbgBodyCount = 0;
      if (::getenv("CE_DEBUG_EPH") && (s_dbgBodyCount++ % 360 == 0))
      {
        std::printf("[BodyDbg] limb=%d %s prePhysicsStep running\n", i, limb.getName());
      }
      limb.getIK().m_OP.m_limitsEnabled = getFeatureFlag(kFeatureJointLimits);
      limb.prePhysicsStep(timeDelta, pDebugDrawInst);

      // Draw joint limits and dials (before application of soft limits, which will alter target orientations)
      for (int j = 0, N = (int)limb.getNumJointsInChain(); j < N; ++j)
      {
        const int rigJointId = limb.getPhysicsRigJointIndex(j);
        if (getDebugDrawFlag(kDrawDials) && limb.getDebugDrawFlag(Limb::kDrawDials))
        {
          drawDials(pDebugDrawInst, rigJointId, 0.125f);
        }
        if (getDebugDrawFlag(kDrawLimits) && limb.getDebugDrawFlag(Limb::kDrawLimits))
        {
          const RigJoint* const joint = m_physicsRig->getJoint(rigJointId);

          drawLimit(
            pDebugDrawInst,
            rigJointId,
            joint->getModifiableLimits().getSwing1Limit(),
            joint->getModifiableLimits().getSwing2Limit(),
            joint->getModifiableLimits().getTwistLimitLow(),
            joint->getModifiableLimits().getTwistLimitHigh(),
            0.1f,
            true,
            Vector3Zero());
        }
      }
    }
  }

  //////////////////////////////////////////////////////////////////////////
  // Gravity compensation
  ////////////////////////////////////////////////////////////////////////
  if (getFeatureFlag(kFeatureGravityCompensation) && m_gravComp)
  {
    m_gravComp->setGravity(getTotalGravity());
    m_gravComp->apply(m_physicsRig, pDebugDrawInst);
  }

#if defined(_DEBUG)
  // Allow over-riding of joint targets for debug
  if (m_prePhysDebugCallback)
  {
    m_prePhysDebugCallback(this, timeDelta);
  }
#endif

  // Soft limits and hamstrings
  if (getFeatureFlag(kFeatureSoftLimits))
  {
    applySmartJointLimits(pDebugDrawInst);
  }

  // Collision sets
  static const int maxCollisionGroupIndices = 32; // 32 bits available!
  int collisionGroupIndicesToActivate[maxCollisionGroupIndices];
  int numCollisionGroupIndices = 0;

  for (uint32_t iLimb = 0 ; iLimb < m_definition->m_numLimbs ; ++iLimb)
  {
    int collisionGroupIndexToActivate = m_limbs[iLimb].getCollisionGroupIndexToActivate();
    if (collisionGroupIndexToActivate >= 0)
    {
      collisionGroupIndicesToActivate[numCollisionGroupIndices++] = collisionGroupIndexToActivate;
    }
  }
  // TODO: forward the collision group indices to the rig once it exposes an
  // activation hook for them.
  (void)collisionGroupIndicesToActivate;
  (void)numCollisionGroupIndices;

  // TODO: reset the per-part contact report data once the interaction user
  // data module is ported.

  if (m_rigConstraintManager)
  {
    // TODO: update the rig constraint manager once that module is ported.
  }
}

//----------------------------------------------------------------------------------------------------------------------
// Loops over all joints and applies soft limits and hamstrings to rig by modifying the desired joint orientations
//----------------------------------------------------------------------------------------------------------------------
void Body::applySmartJointLimits(DebugInterface* pDebugDrawInst)
{
  const RigDef* physicsRigDef = m_definition->getPhysicsRigDef();
  bool hamstringEnabled[MAX_NUM_LINKS] = { false };

  uint32_t numLimbs = getNumLimbs();
  if (getFeatureFlag(kFeatureHamstrings))
  {
    for (uint32_t i = 0; i < numLimbs; ++i)
    {
      LimbDef* limbDef =  m_limbs[i].getDefinition();
      if (limbDef->m_hamstring.m_enabled)
      {
        Hamstring curLimit;
        curLimit.setLimbIndex((int)i, m_limbs);
        curLimit.updateJointsToCalculate(hamstringEnabled);
      }
    }
  }

  // Go through various early-out scenarios and only enable this flag if none are reached
  const int numJoints = (int)m_physicsRig->getNumJoints();
  std::vector<PerLinkData> linkData(numJoints);
  bool doSoftLimits[MAX_NUM_LINKS] = { false };
  const float adjustmentCutoff = 0.99f;
  for (int i = 0; i < numJoints; i++)
  {
    const SixDOFJointDef& jointDef = physicsRigDef->getJointDef(i);
    const SixDOFJointDef::SoftLimit* softJointLimitDef = jointDef.getSoftLimit();

    if (softJointLimitDef)
    {
      // If limb stiffness < network's normalStiffness and softLimit enabled
      if ((softJointLimitDef->m_swing1Motion == SixDOFJointDef::MOTION_LIMITED ||
           softJointLimitDef->m_swing2Motion == SixDOFJointDef::MOTION_LIMITED ||
           softJointLimitDef->m_twistMotion == SixDOFJointDef::MOTION_LIMITED) &&
          m_softLimitAdjustment[i] < adjustmentCutoff)
      {
        linkData[i].softLimitStrength = softJointLimitDef->m_strengthScale *
          sqr(m_softLimitStiffness * m_softLimitStiffnessScale[i]);
        if (linkData[i].softLimitStrength > 0.0f)
        {
          doSoftLimits[i] = true;
        }
      }
    }
  }

  for (int i = 0; i < numJoints; i++)
  {
    const SixDOFJointDef& jointDef = physicsRigDef->getJointDef(i);
    const SixDOFJointDef::SoftLimit* softJointLimitDef = jointDef.getSoftLimit();

    if (softJointLimitDef)
    {
      linkData[i].softLimit = Vector3(
        fabsf(softJointLimitDef->m_swing1Limit),
        fabsf(softJointLimitDef->m_swing2Limit),
        softJointLimitDef->m_twistLimitLow,
        softJointLimitDef->m_twistLimitHigh);
    }
    else
    {
      linkData[i].softLimit.setToZero();
    }

    if (doSoftLimits[i] || hamstringEnabled[i])
    {
      calculateSoftLimitsData(i, linkData[i]);
    }
  }

  if (getFeatureFlag(kFeatureHamstrings))
  {
    for (uint32_t i = 0; i < numLimbs; ++i)
    {
      LimbDef* limbDef =  m_limbs[i].getDefinition();
      uint32_t numJointsInHamstring = m_limbs[i].getNumJointsInChain();
      if (limbDef->m_hamstring.m_enabled)
      {
        Vector3* bendScales = limbDef->m_hamstring.m_bendScaleWeights;
        Hamstring curLimit;
        curLimit.setLimbIndex((int)i, m_limbs);
        for (uint32_t jointIdx = 0; jointIdx < numJointsInHamstring; ++jointIdx)
        {
          curLimit.setBendScale((int)jointIdx, bendScales[jointIdx]);
        }
        curLimit.m_bendTotal = limbDef->m_hamstring.m_thresholdAngle;
        curLimit.apply(&linkData[0], sqr(limbDef->m_hamstring.m_stiffness));
        if (m_limbs[i].getDebugDrawFlag(LimbInterface::kDrawHamstrings))
        {
          curLimit.draw(m_physicsRig, &linkData[0], pDebugDrawInst, m_dimensionalScaling);
        }
      }
    }
  }

  // Finally modify the joints' target orientations
  for (int i = 0; i < numJoints; i++)
  {
    const SixDOFJointDef& joint = physicsRigDef->getJointDef(i);
    const SixDOFJointDef::SoftLimit* softJointLimit = joint.getSoftLimit();

    if (doSoftLimits[i] || hamstringEnabled[i])
    {
      if (softJointLimit && doSoftLimits[i])
      {
        bool applyToSwing =
          softJointLimit->m_swing1Motion == SixDOFJointDef::MOTION_LIMITED ||
          softJointLimit->m_swing2Motion == SixDOFJointDef::MOTION_LIMITED;
        bool applyToTwist = softJointLimit->m_twistMotion == SixDOFJointDef::MOTION_LIMITED;
        calculateSoftLimits(pDebugDrawInst, linkData[i], applyToSwing, applyToTwist, i);
      }

      // Only do conversion back when soft limits or hamstrings were actually applied
      if (linkData[i].applyThisPart)
      {
        // Apply the result
        Quat targetQuat;
        // Dividing by 4 gives a decent approximation of the limit/target, plus it matches the
        // conversion that took it from a quat
        GeomUtils::twistSwingToQuat(linkData[i].targetRot / 4.0f, targetQuat);
        m_physicsRig->getJoint(i)->setTargetOrientation(targetQuat);
        m_physicsRig->getJoint(i)->setStrength(linkData[i].strength);
        m_physicsRig->getJoint(i)->setDamping(linkData[i].damping);
      }
    }
  }

  // Draw the results: dials and joints drawn will reflect the changed desired orientation and softLimit extents.
  for (uint32_t i = 0; i < m_definition->m_numLimbs; ++i)
  {
    Limb& limb = m_limbs[i];
    for (int j = 0, N = (int)limb.getNumJointsInChain(); j < N; ++j)
    {
      const int rigJointId = limb.getPhysicsRigJointIndex(j);
      if (limb.getDebugDrawFlag(Limb::kDrawSoftLimits) && doSoftLimits[rigJointId])
      {
        const SixDOFJointDef& jointDef = physicsRigDef->getJointDef(i);
        const SixDOFJointDef::SoftLimit* softJointLimitDef = jointDef.getSoftLimit();

        bool applyToSwing = false;
        bool applyToTwist = false;
        if (softJointLimitDef)
        {
          applyToSwing =
            softJointLimitDef->m_swing1Motion == SixDOFJointDef::MOTION_LIMITED ||
            softJointLimitDef->m_swing2Motion == SixDOFJointDef::MOTION_LIMITED;
          applyToTwist = softJointLimitDef->m_twistMotion == SixDOFJointDef::MOTION_LIMITED;
        }

        drawLimit(
          pDebugDrawInst, rigJointId,
          linkData[rigJointId].softLimit.x,
          linkData[rigJointId].softLimit.y,
          linkData[rigJointId].softLimit.z,
          linkData[rigJointId].softLimit.w, 0.1f, false, linkData[rigJointId].softLimitOffset,
          applyToSwing, applyToTwist);

        // draw changed dials bigger than the originals
        if (limb.getDebugDrawFlag(Limb::kDrawDials))
        {
          drawDials(pDebugDrawInst, rigJointId, 0.15f);
        }
      }
    } // all joints
  } // all limbs
}

//----------------------------------------------------------------------------------------------------------------------
void Body::disableBehaviourEffects()
{
  for (uint32_t i = 0; i < m_definition->m_numLimbs; ++i)
  {
    m_limbs[i].disable();
  }

  if (m_rigConstraintManager)
  {
    // TODO: clear the rig constraint manager once that module is ported.
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Body::postPhysicsStep(float timeDelta)
{
  EPH_ASSERT(timeDelta >= 0.0f);
  if (timeDelta == 0.0f)
  {
    return; // Nothing needs updating.
  }
  for (uint32_t i = 0; i < m_definition->m_numLimbs; ++i)
  {
    m_limbs[i].postPhysicsStep(timeDelta);
  }

  updateCentreOfMass();
  updateContactState();

  // Get ready for next update
  for (uint32_t iLimb = 0 ; iLimb != m_definition->m_numLimbs ; ++iLimb)
  {
    m_limbs[iLimb].setIsOutputEnabledOnAnyJoint(false);
    m_limbs[iLimb].setIsEndExternallySupported(false);
  }
  for (int i = 0; i < MAX_NUM_LINKS; i++)
  {
    m_outputEnabledOnJoints[i] = false;
  }

  // Don't need the guide poses any more this update, so zap them so if the behaviour changes they
  // don't hang over into the next update.
}

//----------------------------------------------------------------------------------------------------------------------
void Body::drawDials(
  DebugInterface* pDebugDrawInst,
  int index,
  float size)
{
  if (!getDebugDrawFlag(kDrawDials))
  {
    return;
  }

  const SixDOFJointDef& jointDef = m_physicsRig->getRigDef()->getJointDef(index);

  // Calc the world coordinate tm's of parent and child frames (actual and desired) of the joint. We
  // use these to extract the swing and twist needle directions (see below)
  //
  // frame 1 is the "parent joint frame"
  Matrix34 frame1ToParentPart = jointDef.m_parentPartFrame;
  Matrix34 parentPartToWorld = m_physicsRig->getPart(jointDef.m_parentPartIndex)->getTransform();
  Matrix34 frame1World;
  frame1World.multiply(frame1ToParentPart, parentPartToWorld);
  //
  // mat actual is the "child joint frame"
  Matrix34 frame2ToChildPart = jointDef.m_childPartFrame;
  Matrix34 childPartToWorld = m_physicsRig->getPart(jointDef.m_childPartIndex)->getTransform();
  Matrix34 matActual;
  matActual.multiply(frame2ToChildPart, childPartToWorld);
  //
  // matTarget is the "desired child joint frame"
  Matrix34 matTarget;
  matTarget.identity();
  matTarget.fromQuat(m_physicsRig->getJoint(index)->getTargetOrientation());
  matTarget.multiply(frame1ToParentPart);
  matTarget.multiply(parentPartToWorld);

  // Calculate the needle directions
  //
  // swing directions are just the x-axes (of the child frames)
  //
  Vector3 swingActual = matActual.xAxis();
  Vector3 swingTarget = matTarget.xAxis();
  //
  // twist needles are the y-axes (of the child frames) with swing component removed
  //
  // actual
  Vector3 twistActual = matActual.yAxis();
  //
  // target
  Vector3 twistTarget = matTarget.yAxis();

  // positions
  const Vector3& posActual = matActual.translation();
  const Vector3& posTarget = matTarget.translation();

  pDebugDrawInst->drawLine(posActual, posActual + swingActual * size, kColourWhite);
  pDebugDrawInst->drawLine(posActual, posActual + twistActual * size * 0.5f, kColourWhite);

  // desired
  pDebugDrawInst->drawLine(posTarget, posTarget + swingTarget * size, kColourOrange);
  pDebugDrawInst->drawLine(posTarget, posTarget + twistTarget * size * 0.5f, kColourOrange);

  pDebugDrawInst->drawMatrix(frame1World, m_dimensionalScaling.scaleDist(0.05f));
  pDebugDrawInst->drawMatrix(matActual, m_dimensionalScaling.scaleDist(0.1f));
}

//----------------------------------------------------------------------------------------------------------------------
void Body::drawLimit(
  DebugInterface* pDebugDrawInst,
  int index,
  float swing1Limit,
  float swing2Limit,
  float twistMin,
  float twistMax,
  float size,
  bool drawFrame, const Vector3& offset,
  bool swingEnabled,
  bool twistEnabled)
{

  const SixDOFJointDef& jointDef = m_physicsRig->getRigDef()->getJointDef(index);

  // joint graphics (swing cone, twist wedge) colours are computed to show how close current angles are to
  // the given limits (passed in by client)
  // output colour is a blend of green to red (green->red : centre of limit->outside limit)
  //
  // transform given limits (for comparison with twist swing swing values)
  //
  float tanTwistMin, tanTwistMax, tanSwing1Limit, tanSwing2Limit;
  tanTwistMin = tanf(twistMin / 4.0f);
  tanTwistMax = tanf(twistMax / 4.0f);
  tanSwing1Limit = tanf(swing1Limit / 4.0f);
  tanSwing2Limit = tanf(swing2Limit / 4.0f);
  //
  // get current angles in tss
  //
  Vector3 tss;
  Quat currentQuat = m_physicsRig->getJointQuat(index);
  GeomUtils::quatToTwistSwing(currentQuat, tss);
  //
  // swing cone colour (from distance to boundary (as in IK clamping code))
  //
  float swingDistSq = sqr(tss.y / tanSwing2Limit) + sqr(tss.z / tanSwing1Limit);
  swingDistSq = clampValue(swingDistSq, 0.0f, 1.0f);
  swingDistSq *= swingDistSq; // non-linearity to emphasize limits
  Vector3 coneCol(swingDistSq, 1 - swingDistSq, 0.0f);
  //
  // twist wedge colour (from distance to boundary)
  //
  float twistDist;
  if (tss.x <= 0)
  {
    twistDist = (tss.x - tanTwistMin) / -tanTwistMin;
  }
  else
  {
    twistDist = (tanTwistMax - tss.x) / tanTwistMax;
  }
  twistDist = 1.0f - clampValue(twistDist, 0.1f, 1.0f);
  twistDist *= twistDist;
  Vector3 wedgeCol(twistDist, 1.0f - twistDist, 0.0f);

  // Limit Cone, "squished" cone
  // draw swing cone
  //
  Vector3 limits(0.0f, swing2Limit, swing1Limit);
  int numSegments = 32;
  Vector3 lastPos;
  Vector3 centre = jointDef.m_parentPartFrame.translation();
  Matrix34 frame1ToParentPart = jointDef.m_parentPartFrame;
  Matrix34 parentPartToWorld = m_physicsRig->getPart(jointDef.m_parentPartIndex)->getTransform();
  // do we draw this?
  Matrix34 frame1World;
  frame1World.multiply(frame1ToParentPart, parentPartToWorld);

  Matrix34 frame2ToChildPart = jointDef.m_childPartFrame;
  Matrix34 childPartToWorld = m_physicsRig->getPart(jointDef.m_childPartIndex)->getTransform();
  Matrix34 frame2World;
  frame2World.multiply(frame2ToChildPart, childPartToWorld);

  centre.transform(parentPartToWorld);
  if (swingEnabled)
  {
    const float twoPi = 2.0f * PI;
    for (int i = 0; i < numSegments; i++)
    {
      float angle = i * twoPi / (float)(numSegments - 1);
      Vector3 coord(0.0f, limits.y * sinf(angle) + offset.y, limits.z * cosf(angle) + offset.z);
      float amount = coord.magnitude();
      coord.normalise();
      Vector3 pos;
      pos.x = cosf(amount) * size;
      pos.y = sinf(amount) * size * coord.y;
      pos.z = sinf(amount) * size * coord.z;
      pos.transform(frame1World);

      if (i)
      {
        pDebugDrawInst->drawLine(lastPos, pos, coneCol);
      }
      if (drawFrame && (i == 0 || i == numSegments / 2 || i == numSegments / 4 || i == numSegments * 3 / 4))
      {
        pDebugDrawInst->drawLine(centre, pos, coneCol);
      }

      lastPos = pos;
    }
  }

  if (twistEnabled)
  {
    Vector3 tll;
    quatToTwistLean(currentQuat, tll);
    // Circle segment
    // draw twist wedge
    //
    for (int i = 0; i < numSegments / 4; i++)
    {
      float angle = -offset.x + twistMin + (twistMax - twistMin) * (float)i / ((float)(numSegments / 4) - 1.0f);
      EPH_ASSERT(twistMax >= twistMin);
      angle += tll.x; // i.e. wedge will not twist, but will rotate with frame 2.
      Vector3 pos;
      pos.x = 0.0f;
      pos.y = size * 0.5f * cosf(angle);
      pos.z = size * 0.5f * sinf(angle);
      pos.transform(frame2World);

      if (i)
      {
        pDebugDrawInst->drawLine(lastPos, pos, wedgeCol);
      }
      if (i == 0 || i == (numSegments / 4) - 1)
      {
        pDebugDrawInst->drawLine(centre, pos, wedgeCol);
      }

      lastPos = pos;
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Body::calculateSoftLimitsData(int index, Body::PerLinkData& linkData) const
{
  // Calc adjusted soft limit, this 'adjust' is what pushes the soft limits out to the maximum
  // when using full strength. It is strength/normalStrength (clamped to 0:1)
  EPH_ASSERT(m_softLimitAdjustment[index] >= 0.0f && m_softLimitAdjustment[index] <= 1.0f);
  // Square the adjustment so that the soft limits stay effective at low & moderate strengths.
  float adjust = sqr(m_softLimitAdjustment[index]);
  linkData.softLimit.x += (PI - linkData.softLimit.x) * adjust;
  linkData.softLimit.y += (PI - linkData.softLimit.y) * adjust;
  linkData.softLimit.z += (-PI - linkData.softLimit.z) * adjust; // low twist
  linkData.softLimit.w += (PI - linkData.softLimit.w) * adjust; // high twist

  // Note that the swing values returned from the physics engine are the opposite of what we call
  // them - i.e. swing1 and swing 2 are swapped. For the soft limit calculations we switch to their
  // convention in the Body::calculateSoftLimits function.

  // Get joint limit ts (from current joint orientation)
  Quat currentQuat = m_physicsRig->getJointQuat(index);
  GeomUtils::quatToTwistSwing(currentQuat, linkData.currentAngle);
  linkData.currentAngle *= 4.0f; // this gives a decent approximation of twist lean, and is faster

  // Get the soft limit as a simple offset vector. We only support soft limits on rigs which have
  // six-dof joints, and the rig interface only exposes six-dof joint definitions.
  const SixDOFJointDef& jointDef = m_physicsRig->getRigDef()->getJointDef(index);
  Quat softLimitParentOrientation = jointDef.getSoftLimitParentLocalQuat();

  Quat parentFrameQuat = jointDef.m_parentPartFrame.toQuat();
  Quat rotation = ~parentFrameQuat * softLimitParentOrientation;
  GeomUtils::quatToTwistSwing(rotation, linkData.softLimitOffset);
  linkData.softLimitOffset *= 4.0f; // this gives a decent approximation of twist lean, and is faster

  // Get joint target ts (from current target orientation)
  Quat targetQuat = m_physicsRig->getJoint(index)->getTargetOrientation();
  GeomUtils::quatToTwistSwing(targetQuat, linkData.targetRot);
  linkData.targetRot *= 4.0f; // this gives a decent approximation of twist lean, and is faster

  // Get the current joint strength
  linkData.strength = m_physicsRig->getJoint(index)->getStrength();
  linkData.damping = m_physicsRig->getJoint(index)->getDamping();
  linkData.applyThisPart = false;
}

//----------------------------------------------------------------------------------------------------------------------
void Body::calculateSoftLimits(
  DebugInterface* pDebugDrawInst,
  Body::PerLinkData& linkData,
  bool applyToSwing,
  bool applyToTwist,
  int index) const
{
  const float minStrength = 1e-6f;
  if (linkData.strength + linkData.softLimitStrength < minStrength)
  {
    return;
  }

  Vector3 limit = linkData.currentAngle - linkData.softLimitOffset; // in twist lean { t, l, l }!
  const float minSoftLimitAngle = degreesToRadians(1.0f);
  // Switch since we use a different swing1/2 convention to the physics engine
  float softSwing1 = linkData.softLimit.y + minSoftLimitAngle;
  float softSwing2 = linkData.softLimit.x + minSoftLimitAngle;
  float currentSwing1 = limit.y;
  float currentSwing2 = limit.z;
  if (applyToSwing)
  {
    Vector3 p(currentSwing1 / softSwing1, currentSwing2 / softSwing2, 0);
    float distSqr = p.magnitudeSquared();
    if (distSqr > 1.0f) // outside the soft limits
    {
      float dist = sqrtf(distSqr);
      // Approx ellipse clamping here, we want to push in along the normal of the ellipse, *not* towards the centre
      // This is accurate enough for its task
      Vector3 dir(0, currentSwing1 / (softSwing1 * softSwing1), currentSwing2 / (softSwing2 * softSwing2));
      dir.normalise();
      limit -= dir * dir.dot(limit) * (dist - 1.0f) / dist;
    }
  }

  // limit twist
  if (applyToTwist)
  {
    limit.x = clampValue(limit.x, linkData.softLimit.z, linkData.softLimit.w);
  }
  if (limit == linkData.currentAngle) // we are inside all limits (no clamping needed), so don't need to adjust strength or target
  {
    return;            // note that, we should get acceptable behaviour even without this return.
  }
  limit += linkData.softLimitOffset;
  if (getDebugDrawFlag(kDrawSoftLimits))
  {
    const SixDOFJointDef& jointDef = m_physicsRig->getRigDef()->getJointDef(index);
    Quat test;
    twistleanToQuat(limit, test);
    Matrix34 matTarget(test, Vector3(0, 0, 0));
    Matrix34 frame1ToParentPart = jointDef.m_parentPartFrame;
    Matrix34 parentPartToWorld = m_physicsRig->getPart(jointDef.m_parentPartIndex)->getTransform();
    matTarget.multiply(frame1ToParentPart);
    matTarget.multiply(parentPartToWorld);
    pDebugDrawInst->drawLine(
      matTarget.translation(),
      matTarget.translation() + matTarget.xAxis() * 0.2f,
      kColourWhite);
  }

  // This calculates the new target, given that the new strength will be the sum of the original and
  // SL strengths.
  linkData.targetRot = (limit * linkData.softLimitStrength + linkData.targetRot * linkData.strength) /
    (linkData.strength + linkData.softLimitStrength);
  linkData.strength = linkData.strength + linkData.softLimitStrength;
  linkData.damping = linkData.damping + 2.0f * fastSqrt(linkData.softLimitStrength);
  linkData.applyThisPart = true;
}

//----------------------------------------------------------------------------------------------------------------------
void Body::togglePoseFreeze()
{
  if (!m_doingPoseModification)
  {
    return;
  }

  for (uint32_t i = 0 ; i < m_physicsRig->getNumJoints() ; ++i)
  {
    RigJoint* joint = m_physicsRig->getJoint(i);
    if (joint->getStrength() == 0.0f)
    {
      float dampingValue = 10000.0f;
      float strengthValue = 1000000.0f;
      joint->setDamping(dampingValue);
      joint->setStrength(strengthValue);
      Quat q = m_physicsRig->getJointQuat(i);
      m_physicsRig->getJoint(i)->setTargetOrientation(q);
    }
    else
    {
      joint->setDamping(0);
      joint->setStrength(0);
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Body::handlePhysicsJointMask(const Rig::JointChooser& jointChooser)
{
  const int nLimbs = getNumLimbs();
  for (int iLimb = 0 ; iLimb < nLimbs ; ++iLimb)
  {
    Limb& limb = m_limbs[iLimb];

    const uint32_t nParts = limb.getTotalNumParts();
    {
      int physicsRigPartIndex = limb.getPhysicsRigPartIndex(0);
      limb.setIsRootExternallySupported(m_physicsRig->getPart(physicsRigPartIndex)->isKinematic());
    }

    // don't overwrite externally support flag as it may have been set by client code (to inform the
    // body about a constrained limb etc).
    if (!limb.getEndIsExternallySupported())
    {
      int physicsRigPartIndex = limb.getPhysicsRigPartIndex(nParts - 1);
      limb.setIsEndExternallySupported(m_physicsRig->getPart(physicsRigPartIndex)->isKinematic());
    }

    const uint32_t nJoints = limb.getNumJointsInChain();
    for (uint32_t iJoint = 0; iJoint < nJoints; ++iJoint)
    {
      uint32_t i = (uint32_t)limb.getPhysicsRigJointIndex(iJoint);
      if (jointChooser.useJoint(i))
      {
        limb.setIsOutputEnabledOnAnyJoint(true);
        break;
      }
    }
  }

  for (uint32_t iJoint = 0 ; iJoint < jointChooser.m_rigDef->getNumJoints() ; ++iJoint)
  {
    if (jointChooser.useJoint((int32_t)iJoint))
    {
      m_outputEnabledOnJoints[iJoint] = true;
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Body::setPrePhysDebugCallback(Body::DebugCallback* cb)
{
#if defined(_DEBUG)
  m_prePhysDebugCallback = cb;
#else
  (void) cb;
#endif // defined(_DEBUG)
  return;
}

} // namespace eph
