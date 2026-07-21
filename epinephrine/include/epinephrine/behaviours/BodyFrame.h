#pragma once

// BodyFrame module: overall module dealing with applying overall body control,
// or passing up overall body state (ported from the BodyFrame module
// implementation). Feedback-only: it converts the body limb shared state into
// smoothed chest and centre-of-mass body states.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BalanceAssistant.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/BodyBalance.h"
#include "epinephrine/behaviours/SupportPolygon.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class BodyFrame : public Module
{
public:
  BodyFrame(ModuleCon* moduleCon) :
    Module(moduleCon),
    m_supportPolygon(moduleCon),
    m_sittingSupportPolygon(moduleCon),
    m_bodyBalance(moduleCon),
    m_balanceAssistant(moduleCon),
    m_owner(0)
  {
  }

  // Module API
  void clearAllData() override { data = Data(); feedOut = FeedbackOutputs(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 4; }
  Module* getChild(int32_t index) const override;
  const char* getChildName(int32_t index) const override;
  const Module* getOwner() const override;
  const char* getClassName() const override { return "BodyFrame"; }

  void create(MyNetwork* owner, int childIndex);

  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct Data
  {
    BodyState chestState;
  };

  struct UpdateInputs
  {
    float instabilityPreparation = 0.0f; ///< value is size of instability, importance is urgency
    float instabilityPreparationImportance = 0.0f;
  };

  struct Outputs
  {
    RotationRequest pelvisRotationRequest;
    float pelvisRotationRequestImportance = 0.0f;
  };

  struct FeedbackInputs
  {
    float externalSpineSupportAmount = 0.0f;
    float supportAmount = 0.0f;
    Vector3 averageOfSupportingFeet{Vector3::InitZero};
    float averageOfSupportingFeetImportance = 0.0f;
    Vector3 averageOfSupportingHands{Vector3::InitZero};
    float averageOfSupportingHandsImportance = 0.0f;
    Vector3 averageOfSupportingHandsAndFeet{Vector3::InitZero};
    float averageOfSupportingHandsAndFeetImportance = 0.0f;
    State chestState;
    Vector3 averageShoulders{Vector3::InitZero};
    bool legsInContact = false;
    bool spineInContact = false;
    Vector3 averageHips{Vector3::InitZero};
    float maxLegCollidingTime = 0.0f;    ///< max collision time from all legs
    bool isBodyBarFeetContacting = false; ///< any of body in contact apart from feet
    bool isInContact = false;            ///< Any of body in contact.
  };

  struct FeedbackOutputs
  {
    float impendingInstability = 0.0f;   ///< value is size of instability, importance is urgency
    float impendingInstabilityImportance = 0.0f;
    BodyState centreOfMassBodyState;
    BodyState chestState;
    float supportAmount = 0.0f;          ///< If the body as a whole is supported (standing, stepping, sitting etc)
    float externalSpineSupportAmount = 0.0f;
    Vector3 leanVector{Vector3::InitZero};
    float leanVectorImportance = 0.0f;
    Vector3 armsSupportDirection{Vector3::InitZero};
  };

  Data data;
  UpdateInputs in;
  Outputs out;
  FeedbackInputs feedIn;
  FeedbackOutputs feedOut;

  // module children
  SupportPolygon m_supportPolygon;         ///< standing support polygon
  SupportPolygon m_sittingSupportPolygon;  ///< sitting support polygon
  BodyBalance m_bodyBalance;
  BalanceAssistant m_balanceAssistant;

  MyNetwork* m_owner;
};

} // namespace eph
