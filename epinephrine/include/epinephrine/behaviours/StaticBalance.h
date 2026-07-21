#pragma once

// StaticBalance module: static balance control/management (ported from the
// StaticBalance module implementation). Computes the pelvis-relative balance
// pose (clamped to the support transform) and the limb end poses relative to
// the support.

#include "epinephrine/core/Module.h"
#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

class BalanceManagement;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class StaticBalance : public Module
{
public:
  StaticBalance(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "StaticBalance"; }

  void create(BalanceManagement* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct UpdateInputs
  {
    // Note that the transforms will be set, even if the importances are 0, since we require a standing pose
    Matrix34 headPoseEndRelativeToRoot[NetworkConstants::networkMaxNumHeads];
    float headPoseEndRelativeToRootImportance[NetworkConstants::networkMaxNumHeads] = {};
    Matrix34 spinePoseEndRelativeToRoot[NetworkConstants::networkMaxNumSpines];
    float spinePoseEndRelativeToRootImportance[NetworkConstants::networkMaxNumSpines] = {};
    Matrix34 legPoseEndRelativeToRoot[NetworkConstants::networkMaxNumLegs];
    float legPoseEndRelativeToRootImportance[NetworkConstants::networkMaxNumLegs] = {};
    Matrix34 armPoseEndRelativeToRoot[NetworkConstants::networkMaxNumArms];
    float armPoseEndRelativeToRootImportance[NetworkConstants::networkMaxNumArms] = {};

    Quat targetPelvisOrientation;
    float targetPelvisOrientationImportance = 0.0f;

    // Desired offset for the balance so it doesn't always balance perfectly over the CoM
    float balanceOffsetFwd = 0.0f;
    float balanceOffsetRight = 0.0f;

    // Desired direction for the pelvis
    Vector3 targetPelvisDirection{Vector3::InitZero};
    float targetPelvisDirectionImportance = 0.0f;

    /// If 1 then the incoming horizontal pelvis offset from support should be kept. If 0 then the CoM will be used
    float balanceUsingAnimationHorizontalPelvisOffsetAmount = 0.0f;

    float stabilisingCrouchDownAmount = 0.0f;
    float stabilisingCrouchPitchAmount = 0.0f;
  };

  struct Outputs
  {
    /// The desired rotation and offset of the pelvis relative to the centre and direction of support.
    Matrix34 pelvisRelSupport;
    float pelvisRelSupportImportance = 0.0f;

    /// The desired end transforms relative to the support. Note that these are unaffected by any pose modifications.
    Matrix34 legPoseEndRelSupport[NetworkConstants::networkMaxNumLegs];
    float legPoseEndRelSupportImportance[NetworkConstants::networkMaxNumLegs] = {};
    Matrix34 averageLegPoseEndRelSupport;
    float averageLegPoseEndRelSupportImportance = 0.0f;
    Matrix34 armPoseEndRelSupport[NetworkConstants::networkMaxNumArms];
    float armPoseEndRelSupportImportance[NetworkConstants::networkMaxNumArms] = {};
    Matrix34 averageArmPoseEndRelSupport;
    float averageArmPoseEndRelSupportImportance = 0.0f;

    /// The desired rotation of the spine relative to the pelvis (sent to SpineSupport)
    Quat chestRelPelvisOrientation[NetworkConstants::networkMaxNumSpines];
    float chestRelPelvisOrientationImportance[NetworkConstants::networkMaxNumSpines] = {};
    /// The desired translation of the spine relative to the pelvis (sent to SpineSupport)
    Vector3 chestRelPelvisTranslation[NetworkConstants::networkMaxNumSpines];
    float chestRelPelvisTranslationImportance[NetworkConstants::networkMaxNumSpines] = {};
    /// The desired rotation of the head relative to the spine
    Quat headRelChestOrientation[NetworkConstants::networkMaxNumHeads];
    float headRelChestOrientationImportance[NetworkConstants::networkMaxNumHeads] = {};
  };

  struct FeedbackInputs
  {
    RotationRequest pelvisRotationRequest;
    float pelvisRotationRequestImportance = 0.0f;
    DirectionRequest pelvisDirectionRequest;
    float pelvisDirectionRequestImportance = 0.0f;
    TranslationRequest pelvisTranslationRequest;
    float pelvisTranslationRequestImportance = 0.0f;

    DirectionRequest chestDirectionRequest;
    float chestDirectionRequestImportance = 0.0f;

    LimbTransform supportTM;
    float supportTMImportance = 0.0f;
    Vector3 currHeadEndPositions[NetworkConstants::networkMaxNumHeads];
  };

  UpdateInputs in;
  Outputs out;
  FeedbackInputs feedIn;

  BalanceManagement* m_owner;
};

} // namespace eph
