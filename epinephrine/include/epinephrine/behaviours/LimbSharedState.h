#pragma once

// Limb shared state: per-limb runtime data cached in the root module for
// global access by behaviour modules (contact state, dynamic state, part
// transforms, reach limits, IK errors), plus the whole-body summary state.

#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/core/ReachLimit.h"
#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Matrix34.h"

namespace eph
{

class Limb;
class DebugInterface;
class MyNetwork;

//----------------------------------------------------------------------------------------------------------------------
/// These classes are used to store data in the root module for global access by behaviour modules.
//----------------------------------------------------------------------------------------------------------------------
class LimbSharedState
{
public:

  void update(
    MyNetwork& myNetwork,
    Limb& limb,
    float timeStep,
    DebugInterface* pDebugDrawInst);

  void initialise(Limb& limb);

  // Data initialised with the network that remains constant.
  //
  int32_t m_numPartsBeforeBase;
  int32_t m_totalNumParts;
  int32_t m_numPartsInChain;

  // Data that is updated on a frame by frame basis.
  //
  float m_externalSupportAmount;  ///< 1.0f if the limb is deemed to be supported by an external constraint or SK/HK 0.0f otherwise, spine is a special case that takes account of gravity compensation
  DynamicState m_dynamicState;    ///< vel, mass etc of limb as a whole
  LimbHandleData m_endData;       ///< vel, angular vel etc of the end part
  LimbHandleData m_rootData;      ///< vel, angular vel etc of the root part
  LimbTransform m_rootTM;         ///< Transform of the root
  ReachLimit m_reachLimit;
  /*Position*/ Vector3 m_basePosition; ///< position of the base joint, the joint from which most motion originates (e.g. the shoulder in the arm)

  bool m_mainPartIsColliding;     ///< Have contact on any part from base to end.
  bool m_limbBarEndIsColliding;   ///< Have contact on any part from root to one before end.
  ContactInfo m_endContact;       ///< Position and normal of contact on end part.

  // Error between IK target and IK solution
  /*Distance*/ float m_IKPositionError;
  /*Angle*/    float m_IKOrientationError;
  /*Angle*/    float m_IKNormalError;
  float m_IKPositionErrorWeight;
  float m_IKOrientationErrorWeight;
  float m_IKNormalErrorWeight;

  // Individual part information
  Matrix34 m_partTMs[NetworkConstants::rigMaxNumPartsPerLimb];
  Vector3 m_jointPositions[NetworkConstants::rigMaxNumPartsPerLimb];
};

class HeadLimbSharedState : public LimbSharedState
{
public:
  void update(
    MyNetwork& myNetwork,
    Limb& limb,
    float timeStep,
    DebugInterface* pDebugDrawInst);

  LimbTransform m_endTM;      ///< Transform of the head
};

class SpineLimbSharedState : public LimbSharedState
{
public:
  void update(
    MyNetwork& myNetwork,
    Limb& limb,
    float timeStep,
    DebugInterface* pDebugDrawInst);

  void updateMainSpineExternalSupportAmount(MyNetwork& myNetwork);

  LimbTransform m_endTM;      ///< Transform of the chest
  ContactInfo m_rootContact;  ///< Contact of external object info (pos, normal etc) for the pelvis
};

class ArmAndLegLimbSharedState : public LimbSharedState
{
public:
  void update(
    MyNetwork& myNetwork,
    Limb& limb,
    float timeStep,
    DebugInterface* pDebugDrawInst);

  HandFootTransform m_endTM;                  ///< Transform of the end effector.
  /*Position*/ Vector3 m_midLimbPartPosition; ///< The elbow or knee joint position.
  /*Position*/ Vector3 m_endLimbPartPosition; ///< The wrist or ankle joint position.
  bool m_isConstrained;
};

class BodyLimbSharedState
{
public:
  void update(
    MyNetwork& myNetwork,
    const ArmAndLegLimbSharedState* armLimbStates,
    const ArmAndLegLimbSharedState* legLimbStates,
    const HeadLimbSharedState* headLimbStates,
    const SpineLimbSharedState* spineLimbStates);

  // Average end effectors.
  HandFootTransform m_averageOfFeetTM;
  HandFootTransform m_averageOfHandsTM;
  HandFootTransform m_averageOfHandsAndFeetTM;

  // Averages of "reference" i.e. "default pose" feet and shoulders wrt world
  // (these are the defaultPoseEndRelativeToRoot values averaged and transformed to world by the current root tm).
  HandFootTransform m_averageOfDefaultPoseFeetTMWorld;
  Matrix34 m_averageOfDefaultPoseShouldersTMWorld;

  float m_averageOfLegsIKOrientationError;

  // Dynamic state
  DynamicState m_dynamicState;
};

} // namespace eph
