#pragma once

// Definition of a limb: the read-only data shared by every instance of the
// limb (topology within the rig, effector offsets, pose data, IK attributes).

#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/core/ReachLimit.h"
#include "epinephrine/core/SharedEnums.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Matrix34.h"

namespace eph
{

class BodyDef;
class Body;

//----------------------------------------------------------------------------------------------------------------------
/// Definition of the limb, i.e. read-only data.
//----------------------------------------------------------------------------------------------------------------------
class LimbDef
{
public:
  ///// Get the index into the physics rig list of parts from 0 < limbPartIndex < m_totalNumParts
  EPH_INLINE int getPhysicsRigPartIndex(int limbPartIndex) const;

  ///// Get the index into the physics rig list of joints from 0 < limbJointIndex < m_numJointsInChain
  EPH_INLINE int getPhysicsRigJointIndex(int limbJointIndex) const;

  /// Returns the transform of the end effector relative to the root, given the local space
  /// transforms of all the parts (for the whole body).
  Matrix34 getRootToEndTransform(const Matrix34* TMs) const;

  //----------------------------------------------------------------------------------------------------------------------
  /// \struct eph::LimbDef::Hamstring
  /// \brief A description of a hamstring
  //----------------------------------------------------------------------------------------------------------------------
  struct Hamstring
  {
    /// a twist, swing1, swing2 weight for each joint in the limb
    Vector3* m_bendScaleWeights;
    /// stiffness of the hamstring
    float m_stiffness;
    /// total rest length (angle) of the hamstring
    float m_thresholdAngle;
    bool m_enabled;
  };

  // Guideline cone relative to the root that we can access
  ReachLimit m_reachLimit;

  typedef LimbTypeEnum::Type LimbType;
  LimbType m_type;

  /// The limb consists of a collection of parts. A subset of these parts will form a contiguous
  /// chain going from m_rootIndex to m_endIndex, and m_baseIndex will be somewhere along that
  /// chain. There may be additional parts, and these will be used to calculate the mass properties
  /// (etc) of the limb.
  /// The physics rig part index for the root of the limb.
  int m_rootIndex;
  /// The physics rig part index for the end of the limb.
  int m_endIndex;
  /// The physics rig part index for the base of the limb.
  int m_baseIndex;
  /// The physics rig part index for the mid of the limb (elbows and knees, remains invalid for other limbtypes).
  int m_midIndex;
  /// The number of parts before the base (including the root)
  int m_numPartsBeforeBase;
  /// for purposes of mass, momentum etc, this indicates if the root part is considered part of the
  /// limb
  bool m_isRootLimb;

  /// The transformation from the effector body to the point/orientation on that body that is
  /// used as the effector target in the rest of the API. It should be orientated so that the x-axis
  /// lies along the effector "normal" (so rotation about this is null-space rotation). The y/z
  /// directions need to be set only according to the conventions of the behaviours.
  Matrix34 m_endOffset, m_rootOffset;

  /// The zero and default pose info (internal format: end wrt root offset)
  Matrix34 m_zeroPoseEndRelativeToRoot;
  Matrix34 m_defaultPoseEndRelativeToRoot;
  Quat m_defaultPoseEndQuatRelativeToRoot;
  float m_defaultPoseLimbLength;

  /// The limb will consist of parts in the chain from the root to the end effector (used for IK),
  /// plus some additional parts. The additional parts have indices from getNumPartsInChain() to
  /// getTotalNumParts()-1
  uint32_t m_totalNumParts;
  uint32_t m_numPartsInChain;
  int* m_physicsRigPartIndices;

  uint32_t m_numJointsInChain;
  int* m_physicsRigJointIndices;

  // IK Attributes
  float m_guidePoseWeight;
  float m_neutralPoseWeight;
  bool* m_activeGuidePoseJoints;
  float* m_positionWeights;
  float* m_orientationWeights;

  /// Guide pose info (internal format: joint angle quats)
  Quat* m_zeroSwivelPoseQuats;
  Quat* m_negativeSwivelPoseQuats;
  Quat* m_positiveSwivelPoseQuats;

  Hamstring m_hamstring;

  /// string indicating the limb name
  char* m_name;

  BodyDef* m_bodyDef;

};

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE int LimbDef::getPhysicsRigPartIndex(int limbPartIndex) const
{
  EPH_ASSERT((uint32_t)limbPartIndex < m_totalNumParts);
  return m_physicsRigPartIndices[limbPartIndex];
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE int LimbDef::getPhysicsRigJointIndex(int limbJointIndex) const
{
  EPH_ASSERT((uint32_t)limbJointIndex < m_numJointsInChain);
  return m_physicsRigJointIndices[limbJointIndex];
}

} // namespace eph
