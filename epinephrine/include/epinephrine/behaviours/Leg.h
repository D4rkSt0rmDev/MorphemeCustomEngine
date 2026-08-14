#pragma once

// Leg module: all controllers and sensors that are specific to just the legs
// (ported from the Leg module implementation). Owns the LegPose child module
// and combines its control outputs.

#include "epinephrine/core/Module.h"
#include "epinephrine/core/DimensionalScaling.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LegBrace.h"
#include "epinephrine/behaviours/LegPose.h"
#include "epinephrine/behaviours/LegSpin.h"
#include "epinephrine/behaviours/LegStandingSupport.h"
#include "epinephrine/behaviours/LegStep.h"
#include "epinephrine/behaviours/LegWrithe.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class MyNetwork;
class Junction;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class Leg : public Module
{
public:
  Leg(ModuleCon* moduleCon);
  ~Leg();

  // Module API
  void clearAllData() override;
  void entry() override;
  int32_t getNumChildren() const override { return 6; }
  Module* getChild(int32_t index) const override;
  const char* getChildName(int32_t index) const override;
  const Module* getOwner() const override;
  const char* getClassName() const override { return "Leg"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  // public API
  bool canReachPoint(const Vector3& position, bool& canReach) const;

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    int32_t limbRigIndex = -1;     ///< index into all the rig's limbs
    int32_t limbNetworkIndex = -1; ///< index into all the network's limbs
    int32_t childIndex = -1;       ///< index into network's array of legs

    /// _Current_ leg length as a sum of all the joint-joint distances, ignoring the offset from the root joint
    float length = 0.0f;
    float collidingTime = 0.0f;    ///< +ve for time we've been colliding, -ve for time we've been not colliding
    /// +ve for time the foot has been colliding with ground, -ve for time we've been not colliding
    float endGroundCollidingTime = 0.0f;
    /// Amount the foot is on the ground - stays positive for a short while after the foot leaves the ground
    float endOnGroundAmount = 0.0f;
    float normalStiffness = 0.0f;         ///< Usual stiffness, e.g. for lifting and placing the foot
    float normalDampingRatio = 0.0f;      ///< 1 = critical damping
    float normalDriveCompensation = 0.0f; ///< Larger is more controlled, less spongey
    DimensionalScaling dimensionalScaling;
    float previousExternalSupportAmount = 0.0f; ///< Used for getting the collided flag correct on first frame
  };

  struct UpdateInputs
  {
    Vector3 centreOfHips{Vector3::InitZero};    ///< Calculated from averaging the feedOut.hipPositions
    Vector3 centreOfSupport{Vector3::InitZero}; ///< Average of feet weighted by support amount

    // 1 is full reduction, so no stiffness
    float limbStiffnessReduction = 0.0f;
    float limbControlCompensationReduction = 0.0f;
    float limbDampingRatioReduction = 0.0f;
  };

  struct Outputs
  {
    LimbControl control;            ///< IK control of the leg
    float controlImportance = 0.0f;

    EndConstraintControl endConstraint; ///< Controls grabbing of the foot onto objects
    float endConstraintImportance = 0.0f;

    bool useFullAnkleRange = false; ///< Makes ankles only rotate when from specified modules, such as step and support
  };

  struct FeedbackOutputs
  {
    bool inContact = false;            ///< Whether any part of the whole leg is in contact
    bool supportedByConstraint = false; ///< Whether any part of the whole leg is supported by a constraint
    bool limbBarEndIsColliding = false; ///< Whether any part of the whole leg except the foot is in contact
    Vector3 hipPosition{Vector3::InitZero}; ///< Used for calculating an average of hips
    float collidingTime = 0.0f;        ///< Time any part of the leg is in contact
    float endOnGroundAmount = 0.0f;    ///< Timed ramp of whether foot is contacting an external object
  };

  Data data;
  UpdateInputs in;
  Outputs out;
  FeedbackOutputs feedOut;

  // module children
  LegPose m_pose;
  LegBrace m_brace;
  LegStandingSupport m_standingSupport;
  LegStep m_step;
  LegWrithe m_writhe;
  LegSpin m_spin;

  MyNetwork* m_owner;

private:
  // priority(pose.controlLowImp, spin.control, brace.control, standingSupport.control,
  // step.control, writhe.control, pose.controlHighImp) (spin takes the wtaSpinSwing slot of
  // the original junction; the remaining priority sources - swing/sittingSupport/
  // reachReaction - are other leg child modules, ported in later stages)
  Junction* m_controlJunction;
};

} // namespace eph
