#pragma once

// Spine module: all controllers and sensors that are specific to the spine
// (ported from the Spine module implementation). Owns the SpinePose child
// module and combines its control outputs.

#include "epinephrine/core/Module.h"
#include "epinephrine/core/DimensionalScaling.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/LimbControl.h"
#include "epinephrine/behaviours/SpineControl.h"
#include "epinephrine/behaviours/SpinePose.h"
#include "epinephrine/behaviours/SpineSupport.h"
#include "epinephrine/behaviours/SpineWrithe.h"

namespace eph
{

class MyNetwork;
class Junction;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class Spine : public Module
{
public:
  Spine(ModuleCon* moduleCon);
  ~Spine();

  // Module API
  void clearAllData() override;
  void entry() override;
  int32_t getNumChildren() const override { return 4; }
  Module* getChild(int32_t index) const override;
  const char* getChildName(int32_t index) const override;
  const Module* getOwner() const override;
  const char* getClassName() const override { return "Spine"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    int32_t childIndex = -1;                  ///< index into the root module's spines array
    int32_t limbRigIndex = -1;                ///< index into all the rig's limbs
    int32_t limbNetworkIndex = -1;            ///< index into all the network's limbs
    float spineLength = 0.0f;                 ///< From chest to pelvis
    float timeSinceStep = 0.0f;               ///< Affects drive compensation
    /// +ve for time we've been colliding, -ve for time we've been not colliding
    float collidingTime = 0.0f;
    /// +ve for time the chest has been colliding with ground, -ve for time we've been not colliding
    float endGroundCollidingTime = 0.0f;
    /// +ve for time the pelvis has been colliding with ground, -ve for time we've been not colliding
    float rootGroundCollidingTime = 0.0f;
    /// Amount the chest is on the ground - stays positive for a short while after the chest leaves the ground
    float endOnGroundAmount = 0.0f;
    /// Amount the pelvis is on the ground - stays positive for a short while after the pelvis leaves the ground
    float rootOnGroundAmount = 0.0f;
    float normalStiffness = 0.0f;             ///< Usual stiffness, e.g. for supporting or turning to look
    float normalDampingRatio = 0.0f;          ///< 1 = critical damping
    float normalDriveCompensation = 0.0f;     ///< Larger is more controlled
    DimensionalScaling dimensionalScaling;

    // Objects for processing a request and storing the resulting stiffness/importance in affecting the request
    ProcessRequest processEndRotation;
    ProcessRequest processRootRotation;
    ProcessRequest processEndTranslation;
    ProcessRequest processRootTranslation;

    // Stored so update and feedback can use the same data
    RotationRequest upperRotationRequest;
    RotationRequest lowerRotationRequest;
    TranslationRequest upperTranslationRequest;
    TranslationRequest lowerTranslationRequest;

    // Importances stored as we can't write directly to a child anymore
    float upperRotationRequestImp = 0.0f;
    float lowerRotationRequestImp = 0.0f;
    float upperTranslationRequestImp = 0.0f;
    float lowerTranslationRequestImp = 0.0f;
  };

  struct UpdateInputs
  {
    float defaultPoseWeight = 0.0f;       ///< Desired amount to use the default pose if there's no "real" input pose.
    float chestControlledAmount = 0.0f;   ///< 1 means chest can move with normalStiffness
    float pelvisControlledAmount = 0.0f;  ///< 1 means pelvis can move with normalStiffness
    bool isStepping = false;

    // Desired rotation and offset of the end of the spine relative to the root (in root's space)
    RotationRequest endRotationRequest;
    float endRotationRequestImportance = 0.0f;
    RotationRequest rootRotationRequest;
    float rootRotationRequestImportance = 0.0f;
    TranslationRequest endTranslationRequest;
    float endTranslationRequestImportance = 0.0f;
    TranslationRequest rootTranslationRequest;
    float rootTranslationRequestImportance = 0.0f;

    // 1 is full reduction so no strength
    float limbStiffnessReduction = 0.0f;
    float limbControlCompensationReduction = 0.0f;
    float limbDampingRatioReduction = 0.0f;
  };

  struct Outputs
  {
    LimbControl control;  ///< IK control of spine
    float controlImportance = 0.0f;
  };

  struct FeedbackOutputs
  {
    bool inContact = false;    ///< Spine contacting an external object

    State chestState;          ///< Pos, vel etc of the chest
    // Calculated from the feedIns
    float pelvisControlledAmount = 0.0f;
    float chestControlledAmount = 0.0f;

    // Data forwarded on from inputs
    RotationRequest upstreamOnlyRotationRequest;
    float upstreamOnlyRotationRequestImportance = 0.0f;
    RotationRequest downstreamOnlyRotationRequest;
    float downstreamOnlyRotationRequestImportance = 0.0f;
    TranslationRequest upstreamOnlyTranslationRequest;
    float upstreamOnlyTranslationRequestImportance = 0.0f;
    TranslationRequest downstreamOnlyTranslationRequest;
    float downstreamOnlyTranslationRequestImportance = 0.0f;

    // These are the default relative TMs for the bind pose
    Quat desiredEndRotationRelRoot;
    float desiredEndRotationRelRootImportance = 0.0f;
    Vector3 desiredEndTranslationRelRoot{Vector3::InitZero};
    float desiredEndTranslationRelRootImportance = 0.0f;

    float endOnGroundAmount = 0.0f;
    float rootOnGroundAmount = 0.0f;

    float externalSupportAmount = 0.0f;
  };

  Data data;
  UpdateInputs in;
  Outputs out;
  FeedbackOutputs feedOut;

  // module children
  SpineSupport m_support;
  SpinePose m_pose;
  SpineControl m_control;
  SpineWrithe m_writhe;

  MyNetwork* m_owner;

private:
  // priority(pose.controlLowImp, control.control, writhe.control, pose.controlHighImp)
  // (the remaining priority sources - aim/reachReaction - are ported in later stages)
  Junction* m_controlJunction;
};

} // namespace eph
