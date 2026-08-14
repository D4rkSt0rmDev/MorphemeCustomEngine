#pragma once

// MyNetwork: the root container module for the behaviour network (ported from
// the MyNetwork module implementation). It caches the per-limb shared state,
// owns the body-level and limb-level modules, distributes the combined limb
// controls to the physical limbs before physics, and gathers the results back
// into the network after physics.

#include <malloc.h>

#include "epinephrine/core/Module.h"
#include "epinephrine/core/DimensionalScaling.h"
#include "epinephrine/behaviours/Arm.h"
#include "epinephrine/behaviours/BalanceBehaviourFeedback.h"
#include "epinephrine/behaviours/BalanceBehaviourInterface.h"
#include "epinephrine/behaviours/BalanceManagement.h"
#include "epinephrine/behaviours/BodyFrame.h"
#include "epinephrine/behaviours/BodySection.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/Head.h"
#include "epinephrine/behaviours/Leg.h"
#include "epinephrine/behaviours/LimbControl.h"
#include "epinephrine/behaviours/LimbSharedState.h"
#include "epinephrine/behaviours/HazardManagement.h"
#include "epinephrine/behaviours/CharacteristicsBehaviourInterface.h"
#include "epinephrine/behaviours/EyesBehaviourInterface.h"
#include "epinephrine/behaviours/HeadAvoidBehaviourInterface.h"
#include "epinephrine/behaviours/HeadDodgeBehaviourInterface.h"
#include "epinephrine/behaviours/IdleAwakeBehaviourInterface.h"
#include "epinephrine/behaviours/LookBehaviourInterface.h"
#include "epinephrine/behaviours/ObserveBehaviourInterface.h"
#include "epinephrine/behaviours/PropertiesBehaviourInterface.h"
#include "epinephrine/behaviours/RandomLook.h"
#include "epinephrine/behaviours/ReachForWorldBehaviourInterface.h"
#include "epinephrine/behaviours/ShieldActionBehaviourInterface.h"
#include "epinephrine/behaviours/ShieldBehaviourInterface.h"
#include "epinephrine/behaviours/Spine.h"
#include "epinephrine/behaviours/WritheBehaviourInterface.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// Network-global data (the ported equivalent of the generated MyNetworkData block).
//----------------------------------------------------------------------------------------------------------------------
struct MyNetworkData
{
  // Note - indices into the network arrays
  enum FirstLimbNetworkIndices
  {
    firstArmNetworkIndex = 0,
    firstHeadNetworkIndex = NetworkConstants::networkMaxNumArms,
    firstLegNetworkIndex = NetworkConstants::networkMaxNumArms + NetworkConstants::networkMaxNumHeads,
    firstSpineNetworkIndex =
      NetworkConstants::networkMaxNumArms + NetworkConstants::networkMaxNumHeads + NetworkConstants::networkMaxNumLegs
  };

  float relaxStiffness = 0.0f;  ///< Stiffness when the character is awake but relaxed
  float minDamping = 0.0f;      ///< Damping when the character is awake but relaxed, and also minimum damping
  float relaxDriveCompensation = 0.0f;
  Vector3 gravity{Vector3::InitZero}; ///< Gravity vector
  float gravityMagnitude = 0.0f;
  Vector3 down{Vector3::InitZero};    ///< Unit length in direction of gravity
  Vector3 up{Vector3::InitZero};      ///< Unit length opposing gravity
  float minStiffnessForActing = 0.0f; ///< Used to decide when to start an action based on the stiffness needed
  float maxStiffness = 0.0f;          ///< This should generally be fixed per character, it is a physical limit
  float normalStiffness = 0.0f;       ///< This could potentially vary with time (e.g. with health)
  float normalDampingRatio = 0.0f;    ///< 1 is critical damping
  float normalDriveCompensation = 0.0f; ///< Larger is more controlled, less spongey
  DimensionalScaling dimensionalScaling;
  float minInterestingRelativeMass = 0.0f; ///< Unitless, e.g. <0.01 of character mass is not interesting
  float totalMass = 0.0f;             ///< Mass of whole character, e.g. approx 75kg for an adult male
  float collidingSupportTime = 0.0f;  ///< When a supporting contact is lost, the character still considers
                                      ///< itself partially supported during this time period.
  float awarenessPredictionTime = 0.0f; ///< Interact with objects when they're predicted to reach us within this time.
  float cosMaxSlopeForGround = 0.0f;  ///< If a surface slopes more than cos(angle in degrees), then it will not
                                      ///< be considered "ground" for the purposes of balance etc.

  // These are indices etc into the rig limbs, so not typically useful as most network processing works on
  uint32_t numArms = 0;
  uint32_t numHeads = 0;
  uint32_t numLegs = 0;
  uint32_t numSpines = 0;
  uint32_t armRigIndices[NetworkConstants::networkMaxNumArms] = {};
  uint32_t headRigIndices[NetworkConstants::networkMaxNumHeads] = {};
  uint32_t legRigIndices[NetworkConstants::networkMaxNumLegs] = {};
  uint32_t spineRigIndices[NetworkConstants::networkMaxNumSpines] = {};

  // Note - indices into the rig limbs
  uint32_t firstArmRigIndex = 0;
  uint32_t firstHeadRigIndex = 0;
  uint32_t firstLegRigIndex = 0;
  uint32_t firstSpineRigIndex = 0;

  // These will be calculated once at initialisation, and will then be available to all modules. Each module can get
  // them via either the limbRigIndex in the limb module, or using offsets and the first*NetworkIndex above.
  Matrix34 defaultPoseEndsRelativeToRoot[NetworkConstants::networkMaxNumLimbs];
  Matrix34 zeroPoseEndsRelativeToRoot[NetworkConstants::networkMaxNumLimbs];
  float defaultPoseLimbLengths[NetworkConstants::networkMaxNumLimbs] = {};
  float baseToEndLength[NetworkConstants::networkMaxNumLimbs] = {};
  Matrix34 averageLegDefaultPoseEndRelativeToRoot;
  Matrix34 averageArmDefaultPoseEndRelativeToRoot;
  float selfAvoidanceRadius = 0.0f;   ///< Used for self avoidance in reaching

  // Average end effector positions
  Vector3 averageOfAllHandPositions{Vector3::InitZero};
  Vector3 averageOfAllFootPositions{Vector3::InitZero};

  // Limb state info
  HeadLimbSharedState       headLimbSharedStates[NetworkConstants::networkMaxNumHeads];
  SpineLimbSharedState      spineLimbSharedStates[NetworkConstants::networkMaxNumSpines];
  ArmAndLegLimbSharedState  armLimbSharedStates[NetworkConstants::networkMaxNumArms];
  ArmAndLegLimbSharedState  legLimbSharedStates[NetworkConstants::networkMaxNumLegs];
  BodyLimbSharedState       bodyLimbSharedState;
};

//----------------------------------------------------------------------------------------------------------------------
class MyNetwork : public RootModule
{
public:

  MyNetwork(ModuleCon* moduleCon = 0);
  virtual ~MyNetwork();

  // private API functions declared in module definition
  const LimbControl* getLimbControl(uint32_t iLimb) const;
  void setStrengths();
  void setProperties();
  void adjustLimbSoftLimits(uint32_t limbIndex, const LimbControl* limbControl, float stiffnessScale);

  // public API functions declared in module definition
  bool rampDownLargeAccelerations(Vector3& acc) const;
  Vector3 smoothAcceleration(const Vector3& currentAcc, const Vector3& newAcc, float timeStep) const;
  Vector3 smoothAngularVelocity(const Vector3& currentAngVel, const Vector3& newAngVel, float timeStep) const;

  // Module / RootModule API
  virtual void update(float timeStep) override;
  virtual void feedback(float timeStep) override;
  virtual void executeNetworkUpdate(float timeStep) override;
  virtual void executeNetworkFeedback(float timeStep) override;
  virtual void initLimbIndices() override;

  virtual void clearAllData() override;
  virtual void entry() override;
  virtual void create(Module* parent, int childIndex = -1) override;
  virtual const char* getClassName() const override { return "MyNetwork"; }

  // module data
  MyNetworkData data;

  // owner access
  virtual const Module* getOwner() const override { return 0; }

  // module children
  BalanceBehaviourInterface balanceBehaviourInterface;
  LookBehaviourInterface lookBehaviourInterface;
  WritheBehaviourInterface writheBehaviourInterface;
  RandomLook randomLook;
  HeadDodgeBehaviourInterface headDodgeBehaviourInterface;
  HeadAvoidBehaviourInterface headAvoidBehaviourInterface;
  CharacteristicsBehaviourInterface characteristicsBehaviourInterface;
  PropertiesBehaviourInterface propertiesBehaviourInterface;
  IdleAwakeBehaviourInterface idleAwakeBehaviourInterface;
  ObserveBehaviourInterface observeBehaviourInterface;
  EyesBehaviourInterface eyesBehaviourInterface;
  ShieldBehaviourInterface shieldBehaviourInterface;
  ShieldActionBehaviourInterface shieldActionBehaviourInterface;
  ReachForWorldBehaviourInterface reachForWorldBehaviourInterface;
  HazardManagement hazardManagement;
  BalanceManagement balanceManagement;
  BodyFrame bodyFrame;
  BodySection upperBody;
  BodySection lowerBody;
  Arm arms[NetworkConstants::networkMaxNumArms];
  Head heads[NetworkConstants::networkMaxNumHeads];
  Leg legs[NetworkConstants::networkMaxNumLegs];
  Spine spines[NetworkConstants::networkMaxNumSpines];
  BalanceBehaviourFeedback balanceBehaviourFeedback;

  // child module access
  virtual Module* getChild(int32_t index) const override { return m_childModules[index]; }
  virtual const char* getChildName(int32_t index) const override;
  virtual int32_t getNumChildren() const override { return kNumChildModules; }

  // The network's modules contain 16-byte aligned math types, which plain new
  // does not guarantee in 32-bit builds.
  static void* operator new(size_t size) { return _aligned_malloc(size, 16); }
  static void operator delete(void* ptr) { _aligned_free(ptr); }

  enum
  {
    kNumChildModules = 26, // balanceBehaviourInterface, lookBehaviourInterface,
                           // writheBehaviourInterface, randomLook, headDodge/AvoidBIs,
                           // characteristics/properties/idleAwake/observe/eyesBIs,
                           // shieldBI, shieldActionBI, reachForWorldBI,
                           // hazardManagement, balanceManagement,
                           // bodyFrame, upperBody, lowerBody, 2 arms, 1 head, 2 legs, 1 spine,
                           // balanceBehaviourFeedback
    kNumModules = 78       // root + children + grand-children (+ head.eyes/point/dodge/avoid
                           // per head,
                           // + arm/leg/spine.writhe per limb, + arm/leg.brace per limb,
                           // + arm/leg.spin per limb, + arm.reachForWorld per arm,
                           // + hazardManagement.{chestImpactPredictor,hazardResponse,braceChooser,
                           //   freeFallManagement,shieldManagement})
  };

private:
  // Copies the behaviour interface outputs into the balance management and body frame child module
  // inputs before their update (update phase).
  void combineBalanceUpdateInputs();
  // Copies the (junction-combined) input values into the limb modules before their update.
  void combineUpdateInputs();
  // Copies the (junction-combined) feedback input values between modules before their feedback.
  void combineFeedbackInputs();

  Module* m_childModules[kNumChildModules];
  Module* m_allModulesStorage[kNumModules];
};

} // namespace eph
