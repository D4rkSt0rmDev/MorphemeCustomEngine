#pragma once

// Head module: all controllers and sensors that are specific to just the
// physical neck and head (ported from the Head module implementation). Owns
// the HeadPose child module and combines its control outputs.

#include "epinephrine/core/Module.h"
#include "epinephrine/core/DimensionalScaling.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/HeadAvoid.h"
#include "epinephrine/behaviours/HeadDodge.h"
#include "epinephrine/behaviours/HeadEyes.h"
#include "epinephrine/behaviours/HeadPoint.h"
#include "epinephrine/behaviours/HeadPose.h"
#include "epinephrine/behaviours/HeadSupport.h"
#include "epinephrine/behaviours/LimbControl.h"

namespace eph
{

class MyNetwork;
class Junction;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class Head : public Module
{
public:
  Head(ModuleCon* moduleCon);
  ~Head();

  // Module API
  void clearAllData() override;
  void entry() override;
  int32_t getNumChildren() const override { return 6; }
  Module* getChild(int32_t index) const override;
  const char* getChildName(int32_t index) const override;
  const Module* getOwner() const override;
  const char* getClassName() const override { return "Head"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  // public API
  bool canReachPointTarget(const Vector3& position, bool& canReach, float lookOutOfRangeWeight) const;

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    int32_t limbRigIndex = -1;     ///< index into all the rig's limbs
    int32_t limbNetworkIndex = -1; ///< index into all the network's limbs
    int32_t childIndex = -1;       ///< index into network's array of heads
    bool headInContact = false;
    bool chestInContact = false;
    float contactForceScalarSqr = 0.0f;
    float length = 0.0f;                ///< Distance from chest to centre of head
    float normalStiffness = 0.0f;       ///< Usual stiffness, e.g. for holding the head up
    float normalDampingRatio = 0.0f;    ///< 1 is critical damping
    float normalDriveCompensation = 0.0f; ///< Larger is more controlled
    DimensionalScaling dimensionalScaling;
  };

  struct UpdateInputs
  {
    float chestControlledAmount = 0.0f; ///< How well controlled the chest is

    // 1 is full reduction so no stiffness / control / damping
    float limbStiffnessReduction = 0.0f;
    float limbControlCompensationReduction = 0.0f;
    float limbDampingRatioReduction = 0.0f;

    bool upperBodyInContact = false; ///< Is any limb in the upper body contacting an external object

    TargetRequest lookTarget; ///< Where the Look behaviour wants the head to look
    float lookTargetImportance = 0.0f;
  };

  struct Outputs
  {
    LimbControl control;  ///< IK control of the head
    float controlImportance = 0.0f;
  };

  struct FeedbackOutputs
  {
    Vector3 currEndPartPosition{Vector3::InitZero}; ///< The centre of the head
    bool inContact = false;
  };

  Data data;
  UpdateInputs in;
  Outputs out;
  FeedbackOutputs feedOut;

  // module children
  HeadPose m_pose;
  HeadSupport m_support;
  HeadEyes m_eyes;
  HeadPoint m_point;
  HeadDodge m_dodge;
  HeadAvoid m_avoid;

  MyNetwork* m_owner;

private:
  // priority(pose.controlLowImp, support.control, average(point.control, dodge.control,
  // avoid.control), pose.controlHighImp) (aim.control sits between support and the average in
  // the reference junction; the Aim behaviour is not ported)
  Junction* m_controlJunction;
  // average(point.control, dodge.control, avoid.control), feeding the priority junction above
  Junction* m_averageJunction;
  LimbControl m_averagedControl;      ///< combine target for m_averageJunction
  float m_averagedControlImportance = 0.0f;
};

} // namespace eph
