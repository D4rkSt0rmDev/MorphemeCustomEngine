#pragma once

// BodySection module: one for upper body, one for lower body, transports data
// which operates equivalently on upper and lower body (ported from the
// BodySection module implementation). It is a junction hub with no update or
// feedback logic of its own; it owns the RotateCore/PositionCore children and
// combines their outputs (plus the bodyFrame pelvis rotation request) into the
// requests consumed by the limb modules. The BraceChooser child is ported in a
// later stage.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/PositionCore.h"
#include "epinephrine/behaviours/RotateCore.h"

namespace eph
{

class MyNetwork;
class BodyFrame;
class Junction;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class BodySection : public Module
{
public:
  BodySection(ModuleCon* moduleCon);
  ~BodySection();

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 2; }
  Module* getChild(int32_t index) const override;
  const char* getChildName(int32_t index) const override;
  const Module* getOwner() const override;
  const char* getClassName() const override { return "BodySection"; }

  void create(MyNetwork* owner, int childIndex, bool isUpper, BodyFrame* bodyFrame);

  // Junction combining of the core children's inputs/outputs (update phase).
  void combineInputs();
  void combineOutputs();

  //--------------------------------------------------------------------------------------------------------------------
  struct UpdateInputs
  {
    /// Request for rotation of chest or pelvis depending on if this is the upper or lower body section
    RotationRequest rotationRequest;
    float rotationRequestImportance = 0.0f;
    TranslationRequest translationRequest; ///< Request for translation of chest or pelvis
    float translationRequestImportance = 0.0f;
  };

  struct Outputs
  {
    // Passing on the incoming requests to the limbs of this body section
    RotationRequest rotationRequest;
    float rotationRequestImportance = 0.0f;
    RotationRequest oneWayRotationRequest;
    float oneWayRotationRequestImportance = 0.0f;
    TranslationRequest translationRequest;
    float translationRequestImportance = 0.0f;
    TranslationRequest oneWayTranslationRequest;
    float oneWayTranslationRequestImportance = 0.0f;
    RotationRequest intermediateRR; ///< just used as intermediate value in junction tree
    float intermediateRRImportance = 0.0f;
    Vector3 contactDirectionRequest{Vector3::InitZero};
    float contactDirectionRequestImportance = 0.0f;
  };

  struct FeedbackInputs
  {
    /// How much the chest or pelvis is controlled by the supporting limbs, 1 means it should move with normalStiffness.
    float controlledAmount = 0.0f;
    float externallyControlledAmount = 0.0f; ///< Means externally to that body section
    // Incoming requests to the limbs of this body section
    RotationRequest rotationRequest;
    float rotationRequestImportance = 0.0f;
    RotationRequest oneWayRotationRequest;   ///< Comes from the spine.
    float oneWayRotationRequestImportance = 0.0f;
    TranslationRequest translationRequest;
    float translationRequestImportance = 0.0f;
    TranslationRequest oneWayTranslationRequest; ///< Comes from the spine
    float oneWayTranslationRequestImportance = 0.0f;
    bool inContact = false;                  ///< Are any of the limbs in this body section in contact
    ContactInfo closestContact;              ///< Used by grab, to find the closest contact to a certain normal
  };

  struct FeedbackOutputs
  {
    float controlledAmount = 0.0f; ///< Feeds out how controlled the chest/pelvis is
  };

  UpdateInputs in;
  Outputs out;
  FeedbackInputs feedIn;
  FeedbackOutputs feedOut;

  // module children
  RotateCore m_rotate;
  PositionCore m_position;

  MyNetwork* m_owner;
  bool m_isUpper;

private:
  Junction* m_positionInJunction;    // priority(feedIn.translationRequest, in.translationRequest)
  Junction* m_rotateInJunction;      // priority(feedIn.rotationRequest, in.rotationRequest)
  Junction* m_translationReqJunction; // average(position.translationUnsupportedRequest, position.translationRequest)
  Junction* m_intermediateRRJunction; // average(rotate.rotationUnsupportedRequest, rotate.rotationRequest)
  Junction* m_oneWayRRJunction;      // priority(rotate.oneWayRotationRequest, bodyFrame.pelvisRotationRequest) (lower body only)
};

} // namespace eph
