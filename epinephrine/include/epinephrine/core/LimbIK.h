#pragma once

// Iterative IK solver for a single limb chain. Minimal interface to support
// position, orientation, normal and guide pose constraints in any weighted
// combination. Depends only on the math layer and the debug draw interface,
// so it is re-usable.

#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Matrix34.h"
#include "epinephrine/math/PosQuat.h"
#include "epinephrine/math/JointLimits.h"
#include "epinephrine/math/HybridIK.h"

namespace eph
{

class RigDef;
class DimensionalScaling;
class LimbDef;

//----------------------------------------------------------------------------------------------------------------------
/// Iterative IK solver.
/// Minimal interface to support position, orientation, normal and guide pose constraints in any weighted combination.
//----------------------------------------------------------------------------------------------------------------------
class LimbIK
{
  static const int s_maxNumJoints = 10;
public:
  //--------------------------------------------------------------------------------------------------------------------
  /// Clean extendable interface for debug flags
  //--------------------------------------------------------------------------------------------------------------------
  enum DebugDrawId
  {
    kDrawLimits,
    kDrawTarget,
    kDrawFinalResult,
    kDrawInputPose,
    kDrawEachIteration,
    kDrawJointMatrices,
    kDrawBodyMatrices,
    kDrawGuidePose,
    kDrawRelativeToRoot,
    kNumDebugDrawFlags,
  };
  //--------------------------------------------------------------------------------------------------------------------
  /// Clean extendable interface for feature flags
  //--------------------------------------------------------------------------------------------------------------------
  enum FeatureId
  {
    kFeatureUseJointLimits,
    kNumFeatureFlags,
  };
  //--------------------------------------------------------------------------------------------------------------------
  // Local type definitions
  //--------------------------------------------------------------------------------------------------------------------
  struct OperatingParams
  {
    OperatingParams();

    float m_positionWeight;
    float m_orientationWeight;
    float m_normalWeight;

    float m_positionWeights[s_maxNumJoints];
    float m_orientationWeights[s_maxNumJoints];
    float m_guidePoseWeights[s_maxNumJoints];
    float m_neutralPoseWeight;

    bool m_useGuidePose;
    bool m_limitsEnabled;

    int m_maxIterations;
  };

  //--------------------------------------------------------------------------------------------------------------------
  /// Class for caching LimbIK solver error data
  //--------------------------------------------------------------------------------------------------------------------
  class SolverErrorData
  {
  public:

    /// Initialisation.
    void zeroData()
    {
      m_positionError = m_normalError = m_orientationError = 0.0f;
      m_positionErrorWeight = m_normalErrorWeight = m_orientationErrorWeight = 0.0f;
    }

    // Errors on completion of last solve
    float m_positionError;
    float m_normalError;
    float m_orientationError;

    // Set from limb ctrl (set by behaviours)
    float m_positionErrorWeight;
    float m_normalErrorWeight;
    float m_orientationErrorWeight;
  }; // class SolverErrorData

  //--------------------------------------------------------------------------------------------------------------------
  /// Internal representation of a "joint"
  //--------------------------------------------------------------------------------------------------------------------
  struct JointDefinition
  {
    Matrix34 parentBodyToJoint;
    Matrix34 childBodyToJointInv;
  };

  //----------------------------------------------------------------------------------------------------------------------
  // Minimal amount of info required to draw a joint.
  //----------------------------------------------------------------------------------------------------------------------
  struct JointDrawData
  {
    Matrix34 jTMw;             // TM of fixed joint frame: "j" in world coords
    Matrix34 j_TMw;            // TM of moving joint frame: "j_" in world coords
  };

  //----------------------------------------------------------------------------------------------------------------------
  // Minimal amount of info required to draw a limb
  //----------------------------------------------------------------------------------------------------------------------
  struct LimbDrawData
  {
    Matrix34 root;
    Matrix34 end;
    JointDrawData* jdd;
  };

public:

  // APIs
  //---------------------------------------------------------------------------------
  void init(
    const RigDef* rigDef,
    const LimbDef* limbDef);
  void resetInternalState(); ///< Setting the old IK position to the zero angle state etc.
  void deinit();

  void setRootAndEndOffsets(const Matrix34& rootOffset, const Matrix34& endOffset);
  void setSingleJointLimitScale(int index, float scale);
  void setSingleJointLimits(const int index, const Vector3& limits);
  int getNumJointAngles() const { return m_numJoints; };

  void setInitialJointQuats(Quat* initialPose);
  void setGuidePose(const Quat* guidePose);
  void getGuidePose(Quat* guidePose);

  void getFinalQuat(int i, Quat& q) const;

  // globals

  void solve(
    const Quat& rootBodyQuat, const Vector3& rootBodyPos, const Quat& targetQuat,
    const Vector3& targetNormal, const Vector3& localNormal, const Vector3& targetPoint,
    LimbIK::SolverErrorData*    sed,
    const float                 timeDelta,
    DebugInterface*             pDebugDrawInst,
    const Matrix34&             rootBodyMatrixForDebug,
    const DimensionalScaling&   dimensionalScaling);

  // Simpler access to the flag masks
  bool getDebugDrawFlag(DebugDrawId id) const { return (m_debugDrawFlags & (1u << id)) != 0; }
  void setDebugDrawFlag(DebugDrawId id, bool flag) { setFlagBit(m_debugDrawFlags, id, flag); }
  bool getFeatureFlag(FeatureId id) const { return (m_featureFlags & (1u << id)) != 0; }
  void setFeatureFlag(FeatureId id, bool flag) { setFlagBit(m_featureFlags, id, flag); }

  Matrix34 calcEndEffectorTMFromRootAndJointQuats(
    const Quat& rootQuat,
    const Vector3& rootPos,
    const Quat* jointQuats) const;

  // Debug draw of the limb in a given pose (expressed as joint quats).
  void drawLimb(
    DebugInterface* pDebugDrawInst, const Quat* quats, const Matrix34& offsetForDebug, const Vector3& boneColour,
    bool drawLimits, bool drawJointFrames, const DimensionalScaling& dimensionalScaling) const;

public:
  Matrix34 m_lastSolutionEndEffectorTM;

  LimbIK::OperatingParams m_OP;
  JointDefinition* m_joint;
  Matrix34* m_bodyMatrix;        ///< see the results of where it expects to get to
  Quat* m_finalQuats;

protected:

  /// \brief Sets the parameters for the IK solve, essentially by copying across the appropriate limbIK params
  void setIKParams();
  /// Updates only the parameters changing at runtime, i.e. under control of behaviour
  void updateIKTargetWeights();
  /// set the orientation constraint as a primary or secondary task depending of the IKTargetWeights.
  void setPriorityOrientationConstraint();
  /// Auxiliary function to simplify setting of bits in the flag masks
  static void setFlagBit(uint32_t& mask, uint32_t bit, bool val)
  {
    if (val) mask |= (1u << bit);
    else mask &= ~(1u << bit);
  }

  uint32_t m_numIKJoints;                 /// Number of IK joints (may be more than m_numJoints)
  uint32_t* m_ikJointIndices;             /// The joint indices in order (here they just count up from 0)
  HybridIK::Params* m_ikParams;           /// \brief IK solver parameters
  GeomUtils::PosQuat* m_ikGeometry;       /// \brief The joint geometry as required by the solver
  /// \brief The solver needs a copy of initial limits so they can be modified if parameters change
  /// (such as limit scale)
  JointLimits::Params* m_ikLimits;

private:
  Matrix34 m_rootOffset;
  Matrix34 m_endOffset;
  int m_numJoints;

  // flag masks indexed by the DebugDrawId / FeatureId enums above
  uint32_t m_debugDrawFlags;
  uint32_t m_featureFlags;

  // debug draw functions
private:

  void calcLimbDrawInfo(const Quat* quats, LimbDrawData& ldd) const; ///< aux for public API drawLimb
  void drawLimb(
    DebugInterface* pDebugDrawInst, const LimbDrawData& ldd, const Matrix34& offsetForDebug, const Vector3& boneColour,
    bool drawLimits, bool drawJointFrames, const DimensionalScaling& dimensionalScaling) const;
  void drawLimit(DebugInterface* pDebugDrawInst, int jointId, const JointDrawData& jdd, float size) const;
  void drawTwistSwingPointers(DebugInterface* pDebugDrawInst, const Matrix34& frame1World, const Matrix34& frame2World, float size) const;

}; // class LimbIK

} // namespace eph
