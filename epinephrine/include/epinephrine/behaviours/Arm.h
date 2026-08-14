#pragma once

// Arm module: all controllers and sensors that are specific to just the arms
// (ported from the Arm module implementation). Owns the ArmPose child module
// and combines its control outputs.

#include "epinephrine/core/Module.h"
#include "epinephrine/core/DimensionalScaling.h"
#include "epinephrine/behaviours/ArmBrace.h"
#include "epinephrine/behaviours/ArmPose.h"
#include "epinephrine/behaviours/ArmReachForWorld.h"
#include "epinephrine/behaviours/ArmSpin.h"
#include "epinephrine/behaviours/ArmStandingSupport.h"
#include "epinephrine/behaviours/ArmStep.h"
#include "epinephrine/behaviours/ArmWrithe.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class MyNetwork;
class Junction;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class Arm : public Module
{
public:
  Arm(ModuleCon* moduleCon);
  ~Arm();

  // Module API
  void clearAllData() override;
  void entry() override;
  int32_t getNumChildren() const override { return 7; }
  Module* getChild(int32_t index) const override;
  const char* getChildName(int32_t index) const override;
  const Module* getOwner() const override;
  const char* getClassName() const override { return "Arm"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  // public API
  bool canReachPoint(
    const Vector3& position, bool& canReach, float lookOutOfRangeWeight = 0.0f,
    DebugInterface* pDebugDrawInst = 0) const;

  float lowerTargetWhenBehindBack(
    const Vector3& worldTarget, Vector3& desiredPosition, const Vector3& shoulderOffset,
    DebugInterface* pDebugDrawInst = 0) const;

  Vector3 avoidSpineUsingAngleCoefficient(
    const Vector3& target,
    const Vector3& pelvisPos,
    float selfAvoidanceSlackAngle,
    DebugInterface* pDebugDrawInst,
    float* effectorToTargetAngleOffset = 0,
    Vector3* adjustedApproach = 0) const;

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    int32_t limbRigIndex = -1;     ///< index into all the rig's limbs.
    int32_t limbNetworkIndex = -1; ///< index into all the network's limbs.
    int32_t childIndex = -1;       ///< index into network's array of arms.
    float length = 0.0f;           ///< Length of arm when extended.
    float normalStiffness = 0.0f;         ///< Usual value, e.g. for pointing or lifting a ball.
    float normalDampingRatio = 0.0f;      ///< 1 is critical damping.
    float normalDriveCompensation = 0.0f; ///< Greater gives more internal control / less wobbly.
    DimensionalScaling dimensionalScaling;

    /// +ve for time we've been colliding, -ve for time we've been not colliding.
    float collidingTime = 0.0f;
    /// +ve for time the hand has been colliding with ground, -ve for time we've been not colliding.
    float endGroundCollidingTime = 0.0f;
    /// Amount the hand is on the ground - stays positive for a short while after the hand leaves the ground.
    float endOnGroundAmount = 0.0f;
  };

  struct UpdateInputs
  {
    Vector3 centreOfShoulders{Vector3::InitZero}; ///< Passed in to provide a point to brace underneath.

    float limbStiffnessReduction = 0.0f;           ///< 0 is no reduction, 1 is full reduction so no stiffness.
    float limbControlCompensationReduction = 0.0f; ///< 0 is no reduction, 1 is full reduction.
    float limbDampingRatioReduction = 0.0f;        ///< 0 is no reduction, 1 is full reduction.
  };

  struct Outputs
  {
    LimbControl control;            ///< Default control of the arm.
    float controlImportance = 0.0f;

    EndConstraintControl endConstraint; ///< Controls how to pin the hand to an object.
    float endConstraintImportance = 0.0f;

    // The higher this is, the more probably that a constraint can be broken as long as other arms are still holding on.
    float holdBreakageOpportunity = 0.0f;
    float wristLimitReduction = 0.0f;   ///< If its 1 then IK cannot bend the wrist.
  };

  struct FeedbackOutputs
  {
    bool inContact = false;
    bool supportedByConstraint = false;   ///< Whether any part of the whole arm is supported by a constraint.
    float endOnGroundAmount = 0.0f;       ///< Ramps up and down over time.
    float endGroundCollidingTime = 0.0f;  ///< +ve for time the hand has been colliding with ground.
    Vector3 basePosition{Vector3::InitZero}; ///< Roughly the shoulder.
  };

  Data data;
  UpdateInputs in;
  Outputs out;
  FeedbackOutputs feedOut;

  // module children
  ArmPose m_pose;
  ArmBrace m_brace;
  ArmStandingSupport m_standingSupport;
  ArmStep m_step;
  ArmWrithe m_writhe;
  ArmSpin m_spin;
  ArmReachForWorld m_reachForWorld;

  MyNetwork* m_owner;

private:
  // priority(pose.controlLowImp, spin.control, brace.control, standingSupport.control,
  // step.control, reachForWorld.control, writhe.control, pose.controlHighImp) (spin takes the
  // wtaSpinSwing slot of the original junction, standingSupport takes the
  // wtaSittingStepStandingSupport slot, brace takes the wtaBracePlacementSitting slot; the
  // remaining priority sources - swing/aim/placement/holdingSupport/reachForBodyPart/
  // reachReaction - are other arm child modules, ported in later stages)
  Junction* m_controlJunction;
};

} // namespace eph
