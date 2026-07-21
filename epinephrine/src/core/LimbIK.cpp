// LimbIK implementation: iterative IK solver wrapper for a single limb
// chain. Owns the joint geometry, the solver parameter block and the limit
// bookkeeping, and forwards the actual constraint resolution to the hybrid
// IK solver.

#include "epinephrine/core/LimbIK.h"
#include "epinephrine/core/LimbDef.h"
#include "epinephrine/core/ValueValidators.h"
#define SCALING_SOURCE dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"
#include "epinephrine/rig/Rig.h"

#include <cmath>
#include <malloc.h>
#include <new>

//----------------------------------------------------------------------------------------------------------------------
#define HINGE_SWING_LIMIT 0

// only for debug draw
static const float drawMatrixSizeNormal = 0.2f;

//----------------------------------------------------------------------------------------------------------------------
namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// 16-byte aligned array allocation: the math types require 16-byte alignment,
// which operator new[] does not guarantee on 32-bit.
template <typename T>
static T* allocAlignedArray(uint32_t count)
{
  T* result = (T*) _aligned_malloc(sizeof(T) * count, 16);
  for (uint32_t i = 0; i < count; ++i)
  {
    new (&result[i]) T;
  }
  return result;
}

template <typename T>
static void freeAlignedArray(T* array)
{
  _aligned_free(array);
}

//----------------------------------------------------------------------------------------------------------------------
// LimbIK implementation starts here
//----------------------------------------------------------------------------------------------------------------------
const LimbIK::OperatingParams s_defaultOP;

LimbIK::OperatingParams::OperatingParams()
{
  m_positionWeight = 1.0f;
  m_orientationWeight = 1.0f;
  m_normalWeight = 0.0f;

  m_neutralPoseWeight = 0.0f;
  m_useGuidePose = false;
  for (int i = 0 ; i < s_maxNumJoints ; ++i)
  {
    m_positionWeights[i] = 1.0f;
    m_orientationWeights[i] = 1.0f;
    m_guidePoseWeights[i] = 0.0f;
  }

  m_limitsEnabled = true;

  m_maxIterations = 1;
}

// globals

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::resetInternalState()
{
  const Quat zeroQuat (Quat::kIdentity);
  for (int i = 0; i < m_numJoints; ++i)
  {
    // Move orientation into the parent frame
    m_ikParams->perJointParams[i].bindPose = m_ikParams->perJointParams[i].limits.frame * zeroQuat;
  }
  for (int i = 0; i < m_numJoints + 1; ++i)
  {
    m_bodyMatrix[i].identity();
  }

  m_lastSolutionEndEffectorTM.identity();
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::init(const RigDef* rigDef, const LimbDef* limbDef)
{
  m_numJoints = limbDef->m_numJointsInChain;
  EPH_ASSERT(m_numJoints <= s_maxNumJoints);
  m_joint = allocAlignedArray<JointDefinition>(m_numJoints);
  m_bodyMatrix = allocAlignedArray<Matrix34>(m_numJoints + 1);
  m_finalQuats = allocAlignedArray<Quat>(m_numJoints);

  // operating params
  m_OP = s_defaultOP;

  m_rootOffset.identity();
  m_endOffset.identity();

  // initialise internal joint representation
  for (int i = 0; i < m_numJoints; i++)
  {
    int index = limbDef->getPhysicsRigJointIndex(i);
    const SixDOFJointDef* jointDef = &rigDef->getJointDef(index);

    m_joint[i].parentBodyToJoint = jointDef->m_parentPartFrame;
    m_joint[i].childBodyToJointInv = jointDef->m_childPartFrame;
    m_joint[i].childBodyToJointInv.invert();

    EPH_ASSERT(m_joint[i].parentBodyToJoint.isValidTM(0.01f));
    EPH_ASSERT(m_joint[i].childBodyToJointInv.isValidTM(0.01f));
  }

  // IK solver initialisation
  // The solver has one extra joint to account for the offset end effector
  m_numIKJoints = m_numJoints + 1;

  // Allocate and assign the joint index array
  m_ikJointIndices = new uint32_t[m_numIKJoints];
  for (uint32_t j = 0; j < m_numIKJoints; ++j)
  {
    m_ikJointIndices[j] = j;
  }

  // Allocate the IK geometry array
  m_ikGeometry = allocAlignedArray<GeomUtils::PosQuat>(m_numIKJoints);

  // Fill the IK geometry
  GeomUtils::PosQuat parentJointToParentBodyT = GeomUtils::identityPosQuat();
  for (uint32_t j = 0; j < (unsigned)m_numJoints; ++j)
  {
    int index = limbDef->getPhysicsRigJointIndex(j);
    const SixDOFJointDef* jointDef = &rigDef->getJointDef(index);

    GeomUtils::fromMatrix34PosQuat(m_ikGeometry[j], jointDef->m_parentPartFrame);
    GeomUtils::multiplyInversePosQuat(m_ikGeometry[j], parentJointToParentBodyT);
    GeomUtils::fromMatrix34PosQuat(parentJointToParentBodyT, jointDef->m_childPartFrame);
    m_ikGeometry[j].q.normalise();
  }

  // End effector 'joint' goes from end joint to end body
  // We'll tack on the end effector offset later (we don't know it yet)
  m_ikGeometry[m_numIKJoints - 1] = parentJointToParentBodyT;
  GeomUtils::invertPosQuat(m_ikGeometry[m_numIKJoints - 1]);
  m_ikGeometry[m_numIKJoints - 1].q.normalise();

  // Allocate the solver parameters object (constructs defaults for all joints)
  m_ikParams = (HybridIK::Params*) _aligned_malloc(sizeof(HybridIK::Params), 16);
  new (m_ikParams) HybridIK::Params(m_numIKJoints);

  // Set the joint limit parameters, since they are done once only on initialisation.
  // Allocate storage so we can save the original limits somewhere, then we can modify them for scale
  // and other settings
  m_ikLimits = allocAlignedArray<JointLimits::Params>(m_numJoints);
  for (uint32_t j = 0; (signed)j < m_numJoints; ++j)
  {
    int index = limbDef->getPhysicsRigJointIndex(j);
    const SixDOFJointDef* jointDef = &rigDef->getJointDef(index);

    setSingleJointLimits(j, Vector3(
        jointDef->limits().getTwistLimitLow(),
        jointDef->limits().getSwing2Limit(),
        jointDef->limits().getSwing1Limit(),
        jointDef->limits().getTwistLimitHigh()));

    // Set limit frame to joint orientation so, in physics terms, current joint rotation is nil
    JointLimits::Params& ikLimits = m_ikParams->perJointParams[j].limits;
    ikLimits.frame = m_ikGeometry[j].q;
    ikLimits.offset.identity();
  }

  // Initialise the finalQuats
  for (uint32_t j = 0; j < (unsigned)m_numJoints; ++j)
  {
    m_finalQuats[j] = ~m_ikParams->perJointParams[j].limits.frame * m_ikGeometry[j].q;
    m_finalQuats[j].normalise();
  }

  // Set the direction hints parameters, which are fixed so should not be being set every update,
  // and are therefore factored out of setIKParams
  for (uint32_t j = 0; (signed)j < m_numJoints; ++j)
  {
    HybridIK::PerJointParams& jointParams = m_ikParams->perJointParams[j];
    jointParams.directionHintQuat = JointLimits::centre(jointParams.limits);
  }

  // Disable the end joint, which doesn't rotate, it's just an end effector
  m_ikParams->perJointParams[m_numIKJoints-1].enabled = false;

  // setup the debug-draw and feature flag masks
  m_debugDrawFlags = 0;
  m_featureFlags = (kNumFeatureFlags >= 32) ? 0xFFFFFFFFu : ((1u << kNumFeatureFlags) - 1u);

  // this needs to be done before setIKParams, as the latter uses the offsets to calculate toEndGradation etc.
  setRootAndEndOffsets(limbDef->m_rootOffset, limbDef->m_endOffset);
  setIKParams();

  resetInternalState();
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::setRootAndEndOffsets(const Matrix34& rootOffset, const Matrix34& endOffset)
{
  m_rootOffset = rootOffset;
  m_endOffset = endOffset;

  // Modify the IK geometry on the basis of the offsets
  GeomUtils::PosQuat trueEndEffectorToCurrentEndEffector;
  GeomUtils::fromMatrix34PosQuat(trueEndEffectorToCurrentEndEffector, endOffset);
  GeomUtils::premultiplyPosQuat(trueEndEffectorToCurrentEndEffector, m_ikGeometry[m_numIKJoints - 1]);
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::deinit()
{
  freeAlignedArray(m_joint);
  freeAlignedArray(m_bodyMatrix);
  freeAlignedArray(m_finalQuats);

  // IK solver data
  delete[] m_ikJointIndices;
  freeAlignedArray(m_ikGeometry);

  m_ikParams->~Params();
  _aligned_free(m_ikParams);
  freeAlignedArray(m_ikLimits);
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::getFinalQuat(int j, Quat& q) const
{
  EPH_ASSERT(0 <= j && j < getNumJointAngles());
  q = m_finalQuats[j];
  EPH_ASSERT(fabsf(q.magnitudeSquared() - 1.0f) < 1e-3f);
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::setInitialJointQuats(Quat* initialPose)
{
  for (uint32_t j = 0; (signed)j < m_numJoints; ++j)
  {
    // Final quats are in the limit frame
    m_finalQuats[j] = initialPose[j];
    m_ikGeometry[j].q = m_ikParams->perJointParams[j].limits.frame * initialPose[j];
  }
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::setGuidePose(const Quat* guidePose)
{
  for (uint32_t j = 0; (signed)j < m_numJoints; ++j)
  {
    // The orientation is in the limit frame, so I have to move it into the parent frame
    // OPTIMISE: If the guide pose and limits.frame are unchanging then needn't recompute this each frame.
    m_ikParams->perJointParams[j].bindPose = m_ikParams->perJointParams[j].limits.frame * guidePose[j];
  }
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::getGuidePose(Quat* guidePose)
{
  for (uint32_t j = 0; (signed)j < m_numJoints; ++j)
  {
    guidePose[j] = ~m_ikParams->perJointParams[j].limits.frame * m_ikParams->perJointParams[j].bindPose;
  }
}

//----------------------------------------------------------------------------------------------------------------------
// Calculates limb joint data (root and joint transforms) for use by drawLimb()
//----------------------------------------------------------------------------------------------------------------------
void LimbIK::calcLimbDrawInfo(const Quat* quats, LimbDrawData& ldd) const
{
  // store the limb root
  Matrix34 TM;
  ldd.root = TM = m_bodyMatrix[0];
  // compute the remaining joint TMs (in world frame coordinates)
  for (int i = 0; i < m_numJoints; i++)
  {
    // joint frame tm's
    ldd.jdd[i].jTMw.multiply(m_joint[i].parentBodyToJoint, TM);
    Matrix34 j_TMj(quats[i], Vector3(0, 0, 0));
    ldd.jdd[i].j_TMw.multiply(j_TMj, ldd.jdd[i].jTMw);
    if (i == m_numJoints - 1)
    {
      Matrix34 bTM_j = m_joint[i].childBodyToJointInv;
      bTM_j.multiply(m_endOffset, bTM_j);
      TM.multiply(bTM_j, ldd.jdd[i].j_TMw);
    }
    else
    {
      const Matrix34& bTM_j = m_joint[i].childBodyToJointInv;
      TM.multiply(bTM_j, ldd.jdd[i].j_TMw);
    }
  }
  ldd.end = TM;
}

//----------------------------------------------------------------------------------------------------------------------
// Externally callable limb drawing API.
// Eg Limb can call this to debug draw a limb given a set of quats
//----------------------------------------------------------------------------------------------------------------------
void LimbIK::drawLimb(
  DebugInterface* pDebugDrawInst,
  const Quat* quats,
  const Matrix34& offsetForDebug,
  const Vector3& boneColour, bool drawLimits, bool drawJointFrames,
  const DimensionalScaling& dimensionalScaling) const
{
  EPH_ASSERT(m_numJoints <= s_maxNumJoints);
  JointDrawData jddStorage[s_maxNumJoints];
  LimbDrawData ldd;
  ldd.jdd = jddStorage;
  calcLimbDrawInfo(quats, ldd);
  drawLimb(pDebugDrawInst, ldd, offsetForDebug, boneColour, drawLimits, drawJointFrames, dimensionalScaling);
}

//----------------------------------------------------------------------------------------------------------------------
// Private limb drawing API for internal use.
// Aux for the public version or something for LimbIK to call multiple times without necessarily
// having to realloc or recalc limb matrix data
//----------------------------------------------------------------------------------------------------------------------
void LimbIK::drawLimb(
  DebugInterface* pDebugDrawInst,
  const LimbDrawData&         ldd,
  const Matrix34&             offsetForDebug,
  const Vector3&              boneColour,
  bool                        drawLimits,
  bool                        drawJointFrames,
  const DimensionalScaling&   dimensionalScaling) const
{
  if (pDebugDrawInst == 0)
  {
    return;
  }

  // line from root to first joint fixed frame
  pDebugDrawInst->drawLine(
    offsetForDebug.getTransformedVector(ldd.root.translation()),
    offsetForDebug.getTransformedVector(ldd.jdd[0].jTMw.translation()),
    boneColour);

  for (int i = 0; i < m_numJoints; i++)
  {
    if (i < m_numJoints - 1)
    {
      // line from ith moving joint to (i+1)th fixed joint
      pDebugDrawInst->drawLine(
        offsetForDebug.getTransformedVector(ldd.jdd[i].j_TMw.translation()),
        offsetForDebug.getTransformedVector(ldd.jdd[i+1].jTMw.translation()),
        boneColour);
    }
    else
    {
      // last joint to end effector
      pDebugDrawInst->drawLine(
        offsetForDebug.getTransformedVector(ldd.jdd[m_numJoints - 1].j_TMw.translation()),
        offsetForDebug.getTransformedVector(ldd.end.translation()),
        boneColour);
      pDebugDrawInst->drawMatrix(ldd.end * offsetForDebug,
        SCALE_DIST(drawMatrixSizeNormal));
    }

    // if required draw the joint limit (with twist and swing indicator needles)
    if (drawLimits)
    {
      drawLimit(pDebugDrawInst, i, ldd.jdd[i], SCALE_DIST(0.1f));
    }

    // if required draw the (parent and child) joint frames
    if (drawJointFrames)
    {
      pDebugDrawInst->drawMatrix(offsetForDebug * ldd.jdd[i].jTMw,
        SCALE_DIST(drawMatrixSizeNormal));
      pDebugDrawInst->drawMatrix(offsetForDebug * ldd.jdd[i].j_TMw,
        SCALE_DIST(drawMatrixSizeNormal));
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
// Aux for the limbDraw API.
// Draws limit graphics (in a colour that indicates how close current state is to the limit)
//----------------------------------------------------------------------------------------------------------------------
void LimbIK::drawLimit(DebugInterface* pDebugDrawInst, int jointId, const JointDrawData& jdd, float size) const
{
  // Current state comes from orientation offset between parent and child joint frames (j and j_ say),
  // i.e. j_TMj = j_TMw . wTMj
  Matrix34 j_TMw, wTMj, j_TMj;
  j_TMw = jdd.j_TMw;
  wTMj.invertFast(jdd.jTMw);
  j_TMj.multiply(j_TMw, wTMj);

  // limits to check against
  float swingDistSq, twistDist;
  JointLimits::Params jointLimits = m_ikLimits[jointId];
  jointLimits.frame.identity();

  // swing and twist graphic colours (derived from degree of violation from distance to limit boundary)
  JointLimits::degreeOfViolationTwistSwingSqSimple(jointLimits, j_TMj.toQuat(), twistDist, swingDistSq);
  twistDist = sqr(clampValue(twistDist, -1.0f, 1.0f));
  twistDist *= twistDist;
  swingDistSq = sqr(clampValue(swingDistSq, 0.0f, 1.0f));
  Vector3 coneCol(swingDistSq, 1 - swingDistSq, 0.0f);
  Vector3 wedgeCol(twistDist, 1 - twistDist, 0.0f);

  // fish out the radian joint limits (note a slight swizzle is required on the twist limits for correct drawing)
  float twistMin = -jointLimits.getTwistMax();
  float twistMax = -jointLimits.getTwistMin();
  float swing2Limit = jointLimits.getSwing1Limit();
  float swing1Limit = jointLimits.getSwing2Limit();

  // some shared params
  int numSegments = 32;
  const Matrix34& frame1World = jdd.jTMw;
  Vector3 centre(frame1World.translation());
  const float twoPi = 2.0f * PI;
  Vector3 lastPos;

  // Limit cone
  // draw swing cone
  for (int i = 0; i < numSegments; i++)
  {
    float angle = i * twoPi / (float)(numSegments - 1);
    Vector3 coord(0.0f, swing2Limit * sinf(angle), swing1Limit * cosf(angle));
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
    if (i == 0 || i == numSegments / 2 || i == numSegments / 4 || i == numSegments * 3 / 4)
    {
      pDebugDrawInst->drawLine(centre, pos, coneCol);
    }
    lastPos = pos;
  }

  // Circle segment
  // draw twist wedge
  for (int i = 0; i < numSegments / 4; i++)
  {
    float angle = twistMin + (twistMax - twistMin) * (float)i / ((float)(numSegments / 4) - 1.0f);
    EPH_ASSERT(twistMax >= twistMin);
    Vector3 pos;
    pos.x = 0.0f;
    pos.y = size * 0.5f * cosf(angle);
    pos.z = size * 0.5f * sinf(angle);
    pos.transform(frame1World);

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

  // draw twist swing direction indicators
  drawTwistSwingPointers(pDebugDrawInst, jdd.jTMw, jdd.j_TMw , size);
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::drawTwistSwingPointers(
  DebugInterface* pDebugDrawInst, const Matrix34& frame1World, const Matrix34& frame2World,
  float size) const
{
  // grow size by 20% (assumes cones drawing at size, so making needles a little bigger for visibility)
  size *= 1.2f;

  // Calculate the needle directions.
  // Swing direction is just the x-axis (of the child frame)
  Vector3 swingFrame2 = frame2World.xAxis();
  // Twist needle is the y-axis (of the child frame) with swing component removed
  Vector3 twistFrame2;
  Quat rotation;
  rotation.forRotation(frame2World.xAxis(), frame1World.xAxis());
  rotation.rotateVector(frame2World.yAxis(), twistFrame2);

  // positions
  const Vector3& posFrame2 = frame2World.translation();
  Vector3 colour (0.9f, 0.9f, 0.9f);
  pDebugDrawInst->drawLine(posFrame2, posFrame2 + swingFrame2 * size, colour);
  pDebugDrawInst->drawLine(posFrame2, posFrame2 + twistFrame2 * size * 0.5f, colour);
}

//----------------------------------------------------------------------------------------------------------------------
Matrix34 LimbIK::calcEndEffectorTMFromRootAndJointQuats(
  const Quat& rootQuat,
  const Vector3& rootPos,
  const Quat* jointQuats) const
{
  // bodyMatrix[0] needs to be set before we can FK to end effector
  Matrix34 invRootOffset = m_rootOffset;
  invRootOffset.invertFast();
  Matrix34 rootBodyMatrix(rootQuat, rootPos);

  Matrix34 TM = invRootOffset * rootBodyMatrix;

  for (int i = 0; i < m_numJoints; i++)
  {
    // joint frame tm's
    Matrix34 j_TMj(jointQuats[i], Vector3(0, 0, 0));
    Matrix34 j_TMw = j_TMj * m_joint[i].parentBodyToJoint * TM;

    const Matrix34& bTM_j = m_joint[i].childBodyToJointInv;
    TM.multiply(bTM_j, j_TMw);
  }

  TM = m_endOffset * TM;
  return TM;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::setSingleJointLimitScale(int index, float scale)
{
  HybridIK::PerJointParams& jointParams = m_ikParams->perJointParams[index];
  JointLimits::Params& ikLimits = jointParams.limits;

  ikLimits.lower = m_ikLimits[index].lower * scale;
  ikLimits.upper = m_ikLimits[index].upper * scale;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::setSingleJointLimits(const int index, const Vector3& limits)
{
  EPH_ASSERT(index >= 0);
  EPH_ASSERT(index < m_numJoints);

  HybridIK::PerJointParams& jointParams = m_ikParams->perJointParams[index];
  jointParams.isLimited = true;

  JointLimits::Params& ikLimits = jointParams.limits;
  ikLimits.setTwistLeanLimits(-limits.w, -limits.x, limits.y, limits.z);

  // Find hinges and set hinge parameters
  if (ikLimits.upper.y < 1e-3f && ikLimits.upper.z < 1e-3f)
  {
    jointParams.isHinge = true;
    jointParams.setHingeParametersFromLimits(m_ikGeometry[index].t, m_ikGeometry[index+1].t);
    // Set swing limits to zero for hinges
    jointParams.limits.upper.y = HINGE_SWING_LIMIT;
    jointParams.limits.upper.z = HINGE_SWING_LIMIT;
  }

  // Copy limits back into internal structure.
  m_ikLimits[index] = jointParams.limits;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::solve(
  const Quat&             rootBodyQuat,
  const Vector3&          rootBodyPos,
  const Quat&             targetQuat,
  const Vector3&          targetNormal,
  const Vector3&          localNormal,
  const Vector3&          targetPoint,
  LimbIK::SolverErrorData* solverErrorData,
  const float             timeDelta,
  DebugInterface*         pDebugDrawInst,
  const Matrix34&         rootBodyMatrixForDebug,
  const DimensionalScaling& dimensionalScaling)
{
  EPH_ASSERT(targetQuat.isNormal(EPH_QUAT_ERROR_LIMIT));
  EPH_ASSERT(targetPoint.isValid());
  EPH_ASSERT(rootBodyQuat.isNormal(EPH_QUAT_ERROR_LIMIT));

  Matrix34 target(targetQuat, targetPoint);
  Matrix34 rootBodyMatrix(rootBodyQuat, rootBodyPos);
  EPH_ASSERT(rootBodyMatrix.isValidTM(0.001f));

  // bodyMatrix[0] needs to be set before any call to calcLimbDrawInfo
  Matrix34 invRootOffset = m_rootOffset;
  invRootOffset.invertFast();
  m_bodyMatrix[0].multiply(invRootOffset, rootBodyMatrix);

  Matrix34 offsetForDebug(Matrix34::kIdentity);
  if (getDebugDrawFlag(kDrawRelativeToRoot))
  {
    Matrix34 rootBodyMatrixInverse(rootBodyMatrix);
    rootBodyMatrixInverse.invertFast();
    offsetForDebug = rootBodyMatrixInverse * rootBodyMatrixForDebug;
  }

  if (pDebugDrawInst && getDebugDrawFlag(kDrawTarget))
  {
    Matrix34 m = target * offsetForDebug;
    pDebugDrawInst->drawPoint(
      targetPoint,
      SCALE_DIST(0.05f),
      Vector3(1.0f, 1.0f, 1.0f));
    pDebugDrawInst->drawMatrix(m,
      SCALE_DIST(m_OP.m_orientationWeight * drawMatrixSizeNormal));
    pDebugDrawInst->drawVector(
      m.translation(),
      offsetForDebug.toQuat().rotateVector(targetNormal * SCALE_DIST(1.0f)) * m_OP.m_normalWeight,
      Vector3(1.0f, 1.0f, 1.0f));
  }

  if (pDebugDrawInst && getDebugDrawFlag(kDrawInputPose))
  {
    EPH_ASSERT(m_numJoints <= s_maxNumJoints);
    Quat initialJointQuats[s_maxNumJoints];
    for (int i = 0; i < m_numJoints; ++i)
    {
      initialJointQuats[i] = ~m_ikParams->perJointParams[i].limits.frame * m_ikGeometry[i].q;
    }
    JointDrawData jddStorage[s_maxNumJoints];
    LimbDrawData ldd;
    ldd.jdd = jddStorage;
    calcLimbDrawInfo(initialJointQuats, ldd);
    drawLimb(pDebugDrawInst, ldd, offsetForDebug,
      Vector3(0.5f, 0.5f, 1.0f), false, false, dimensionalScaling);
  }

  if (pDebugDrawInst && getDebugDrawFlag(kDrawGuidePose))
  {
    // grab whatever the solver is currently using as the guide pose
    EPH_ASSERT(m_numJoints <= s_maxNumJoints);
    Quat guidePoseQuats[s_maxNumJoints];
    for (int i = 0; i < m_numJoints; ++i)
    {
      guidePoseQuats[i] = ~m_ikParams->perJointParams[i].limits.frame * m_ikParams->perJointParams[i].bindPose;
    }
    JointDrawData jddStorage[s_maxNumJoints];
    LimbDrawData ldd;
    ldd.jdd = jddStorage;
    calcLimbDrawInfo(guidePoseQuats, ldd);
    drawLimb(pDebugDrawInst, ldd, offsetForDebug,
      Vector3(0.25f, 0.25f, 1.0f), true, false, dimensionalScaling);
  }

  // SOLVE
  setIKParams();

  // Set the end effector normal geometry for the solver.
  // targetNormal input is wrt world but internally required wrt target frame (we rely on the fact that
  // targetQuat is a valid orientation - asserted on entry above).
  m_ikParams->endEffectorPoleVectorParams.referencePoleVector = targetQuat.inverseRotateVector(targetNormal);
  m_ikParams->endEffectorPoleVectorParams.controlPoleVector = localNormal;

  // Get the transform of the parent of the root joint in the world, used to associate the
  // frame the target is expressed in with the frame of the joint chain
  GeomUtils::PosQuat globalRootParentTransform;
  globalRootParentTransform.q = rootBodyQuat;
  globalRootParentTransform.t = rootBodyPos;
  GeomUtils::PosQuat rootOffsetT;
  GeomUtils::fromMatrix34PosQuat(rootOffsetT, m_rootOffset);
  GeomUtils::premultiplyInversePosQuat(rootOffsetT, globalRootParentTransform);

  // Get the target transform in PosQuat form
  GeomUtils::PosQuat ikTarget;
  ikTarget.q = targetQuat;
  ikTarget.t = targetPoint;

  // Call the solver
  GeomUtils::PosQuat solutionEE;

  (void) timeDelta;

  if (!m_OP.m_useGuidePose)
  {
    HybridIK::solve(
      m_ikParams,
      m_ikGeometry,
      m_ikJointIndices,
      m_numIKJoints,
      ikTarget,
      solutionEE,
      &globalRootParentTransform);
  }
  else
  {
    // The guide pose fixup consists of a two-pass solve.
    // The first solve is carried out with a weight of zero on the guide pose joints, the second
    // with weights of zero on all but the guide pose joints.
    // The full fixup involves (in fact allows for) non-zero pre-solve comfy weight on the
    // guide pose joints without throwing off the final solution whilst avoiding having the
    // guide pose joints raise when they don't need to (eg. when reaching for stomach).
    // The effect of applying this fix up is to get:
    //
    // 1 guide pose joints preset from guide pose
    // 2 ik solve from the remaining joints to root
    // 3 ik solve on guide pose joints only / "guide pose fixup"

    // Make a copy of user-specified joint weights and zero the weight on the guide pose joints
    float pjWeights[LimbIK::s_maxNumJoints];
    for (uint32_t j = 0; (signed)j < m_numJoints; ++j)
    {
      pjWeights[j] = m_ikParams->perJointParams[j].weight;
      m_ikParams->perJointParams[j].weight = 1.0f - m_OP.m_guidePoseWeights[j];
    }

    // guide pose solve
    HybridIK::solve(
      m_ikParams,
      m_ikGeometry,
      m_ikJointIndices,
      m_numIKJoints,
      ikTarget,
      solutionEE,
      &globalRootParentTransform);

    // restore the guide pose joint weight and zero weights on remaining joints
    for (uint32_t j = 0; (signed)j < m_numJoints; ++j)
    {
      m_ikParams->perJointParams[j].weight = m_OP.m_guidePoseWeights[j];
    }

    // guide pose fixup solve
    HybridIK::solve(
      m_ikParams,
      m_ikGeometry,
      m_ikJointIndices,
      m_numIKJoints,
      ikTarget,
      solutionEE,
      &globalRootParentTransform);

    // restore user-specified weights for next frame
    for (uint32_t j = 1; (signed)j < m_numJoints; ++j)
    {
      m_ikParams->perJointParams[j].weight = pjWeights[j];
    }
  }

  GeomUtils::fromPosQuatMatrix34(m_lastSolutionEndEffectorTM, solutionEE);

  // Move the results into the limit frame for output
  for (uint32_t j = 0; (signed)j < m_numJoints; ++j)
  {
    m_finalQuats[j] = ~m_ikParams->perJointParams[j].limits.frame * m_ikGeometry[j].q;
  }
  // END OF SOLVE

  if (pDebugDrawInst && getDebugDrawFlag(kDrawFinalResult))
  {
    JointDrawData jddStorage[s_maxNumJoints];
    LimbDrawData ldd;
    ldd.jdd = jddStorage;
    calcLimbDrawInfo(m_finalQuats, ldd);
    drawLimb(pDebugDrawInst, ldd, offsetForDebug,
      Vector3(1.0f, 1.0f, 1.0f), false, false, dimensionalScaling);
  }

  // debug error output
  if (solverErrorData)
  {
    const Vector3& ikSolutionEndEffectorPos = m_lastSolutionEndEffectorTM.translation();
    // positional error
    Vector3 posError = ikSolutionEndEffectorPos - target.translation();
    // full ori error
    Matrix34 targInv = target;
    targInv.transpose3x3();
    Matrix34 toCurrent;
    toCurrent.multiply3x3(targInv, m_lastSolutionEndEffectorTM);
    Quat qua = toCurrent.toQuat();
    float fullOriError = qua.angle();
    qua.forRotation(
      m_lastSolutionEndEffectorTM.getRotatedVector(localNormal), target.getRotatedVector(localNormal));
    // normal only orientation error
    float normalOriError = qua.angle();

    // Store the errors
    solverErrorData->m_positionError = posError.magnitude();
    solverErrorData->m_normalError = normalOriError;
    solverErrorData->m_orientationError = fullOriError;
    solverErrorData->m_positionErrorWeight = m_OP.m_positionWeight;
    solverErrorData->m_normalErrorWeight = m_OP.m_normalWeight;
    solverErrorData->m_orientationErrorWeight = m_OP.m_orientationWeight;
  }
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::updateIKTargetWeights()
{
  m_ikParams->targetPositionWeight = m_OP.m_positionWeight;
  m_ikParams->targetOrientationWeight = m_OP.m_orientationWeight;
  m_ikParams->endEffectorPoleVectorParams.weight = m_OP.m_normalWeight;
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::setPriorityOrientationConstraint()
{
  // By default orientation is a secondary task, so even if the orientationWeight is 1 and positionWeight is 0.01
  // orientation task won't compete with the position task. Here we allow the orientation task to compete with the
  // position task if the orientationWeight is greater than than the positionWeight.

  const float orientationOrNormalWeight =
    maximum(m_ikParams->targetOrientationWeight, m_ikParams->endEffectorPoleVectorParams.weight);

  if (m_ikParams->targetPositionWeight < orientationOrNormalWeight)
  {
    if(m_ikParams->endEffectorPoleVectorParams.weight < m_ikParams->targetOrientationWeight)
    {
      m_ikParams->constraints.set(HybridIK::IKCONSTRAINT_PRIMARY_ORIENTATION);
      m_ikParams->constraints.clear(HybridIK::IKCONSTRAINT_PRIMARY_POLEVECTOR);
    }
    else
    {
      m_ikParams->constraints.set(HybridIK::IKCONSTRAINT_PRIMARY_POLEVECTOR);
      m_ikParams->constraints.clear(HybridIK::IKCONSTRAINT_PRIMARY_ORIENTATION);
    }
  }
  else
  {
    m_ikParams->constraints.clear(HybridIK::IKCONSTRAINT_PRIMARY_ORIENTATION);
    m_ikParams->constraints.clear(HybridIK::IKCONSTRAINT_PRIMARY_POLEVECTOR);
  }
}

//----------------------------------------------------------------------------------------------------------------------
void LimbIK::setIKParams()
{
  // those that are changing at runtime, i.e. controlled by behaviour
  updateIKTargetWeights();

  // Set the global IK parameters
  m_ikParams->maxIterations = m_OP.m_maxIterations;
  m_ikParams->traverseOneWayOnly = true;
  m_ikParams->directionHintsFactor = 0.3f;
  m_ikParams->reverseDirectionOfSolve = true;
  m_ikParams->accuracy = 0.0f;
  m_ikParams->orientationAccuracy = 0.0f;
  m_ikParams->endEffectorPoleVectorParams.active = true;
  m_ikParams->endEffectorPoleVectorParams.controlPoleVector.set(1.0f, 0, 0); // Normal is always x-axis
  m_ikParams->endEffectorPoleVectorParams.referencePoleVector.set(1.0f, 0, 0);
  m_ikParams->constraints.clearThenSet(
    HybridIK::IKCONSTRAINT_PRIMARY_POSITION |
    HybridIK::IKCONSTRAINT_SECONDARY_ORIENTATION |
    HybridIK::IKCONSTRAINT_SECONDARY_POLEVECTOR |
    HybridIK::IKCONSTRAINT_SECONDARY_BINDPOSE);
  // Bindpose weight:
  // (ie. the weight assigned to the swiveled guide pose) is taken from the authored limb IK solver
  // setting "Neutral Pose Weight". This is a single scalar for the whole limb (correspondingly per joint
  // bind pose weights below are set to 1).
  m_ikParams->jointBindPoseWeight = m_OP.m_neutralPoseWeight;

  // set the orientation constraint as a primary or leave it as a secondary task depending of the IKTargetWeights.
  setPriorityOrientationConstraint();

  // Set the per-joint parameters
  for (uint32_t j = 0; (signed)j < m_numJoints; ++j)
  {
    HybridIK::PerJointParams& jointParams = m_ikParams->perJointParams[j];

    // Weights
    jointParams.weight = 1.0f;
    jointParams.positionWeight = m_OP.m_positionWeights[j];
    jointParams.orientationWeight = m_OP.m_orientationWeights[j];
    jointParams.endEffectorPoleVectorWeight = m_OP.m_orientationWeights[j];
    jointParams.redundancyControlWeight = m_OP.m_neutralPoseWeight;
    // The per-joint bindpose weights (guide pose appropriately swiveled) are set uniformly across all joints
    jointParams.bindPoseWeight = 1;

    // Always initialise the secondaryOnly parameter as off
    jointParams.secondaryOnly = false;

    // Special for end joint - don't solve for position, just orientation, unless this is a position-only solve
    if ((signed)j == m_numJoints - 1)
    {
      bool doingPosition =
        (m_ikParams->constraints & HybridIK::IKCONSTRAINT_POSITION) && m_ikParams->targetPositionWeight > 0;
      bool doingOrientation = (m_ikParams->constraints & HybridIK::IKCONSTRAINT_ORIENTATION) &&
        m_ikParams->targetOrientationWeight > 0;
      bool doingPoleVector = (m_ikParams->constraints & HybridIK::IKCONSTRAINT_POLEVECTOR) &&
        m_ikParams->endEffectorPoleVectorParams.weight > 0;
      if (doingPosition && (doingOrientation || doingPoleVector))
      {
        jointParams.secondaryOnly = true;
      }
    }

    // Joint limits switching on or off
    jointParams.applyHardLimits = getFeatureFlag(kFeatureUseJointLimits) && m_OP.m_limitsEnabled;

  } // for numJoints
}

} // namespace eph
