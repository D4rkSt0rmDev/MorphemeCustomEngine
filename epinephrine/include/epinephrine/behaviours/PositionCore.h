#pragma once

// PositionCore module: receives and transmits data related to positioning a
// core (which is a chest or a pelvis) - ported from the PositionCore module
// implementation.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

class BodySection;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class PositionCore : public Module
{
public:
  PositionCore(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "PositionCore"; }

  void create(BodySection* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct UpdateInputs
  {
    TranslationRequest translationRequest;            ///< Requested translation from higher level modules
    float translationRequestImportance = 0.0f;
  };

  struct FeedbackInputs
  {
    TranslationRequest oneWayTranslationRequest;      ///< Requested translation from lower level modules
    float oneWayTranslationRequestImportance = 0.0f;
  };

  struct Outputs
  {
    TranslationRequest translationRequest;            ///< Translation request forwarded on from lowerlevel modules
    float translationRequestImportance = 0.0f;
    TranslationRequest translationUnsupportedRequest; ///< Separate request for when body is unsupported.
    float translationUnsupportedRequestImportance = 0.0f;
    TranslationRequest oneWayTranslationRequest;      ///< Request forwarded from feedIn.oneWayTranslationRequest
    float oneWayTranslationRequestImportance = 0.0f;
  };

  struct FeedbackOutputs
  {
    TranslationRequest translationRequest;            ///< Translation request forwarded up from lowerlevel modules
    float translationRequestImportance = 0.0f;
  };

  UpdateInputs in;
  FeedbackInputs feedIn;
  Outputs out;
  FeedbackOutputs feedOut;

  BodySection* m_owner;
};

} // namespace eph
