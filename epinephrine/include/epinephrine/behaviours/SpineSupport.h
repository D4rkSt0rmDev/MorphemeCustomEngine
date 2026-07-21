#pragma once

// SpineSupport module: keeps the spine end supported above its root in a good
// posture (ported from the SpineSupport module implementation). Produces the
// local-space posture requests for the spine control, and the spine root
// support point for the support polygon.

#include "epinephrine/core/Module.h"
#include "epinephrine/core/LimbTransforms.h"
#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

class Spine;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class SpineSupport : public Module
{
public:
  SpineSupport(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "SpineSupport"; }

  void create(Spine* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  //--------------------------------------------------------------------------------------------------------------------
  struct UpdateInputs
  {
    // Desired rotation of the end of the spine relative to the root (in root's space)
    Quat desiredEndRotationRelRoot;
    float desiredEndRotationRelRootImportance = 0.0f;
    Vector3 desiredEndTranslationRelRoot{Vector3::InitZero};
    float desiredEndTranslationRelRootImportance = 0.0f;
  };

  struct FeedbackInputs
  {
    LimbTransform targetPelvisTM;
    float targetPelvisTMImportance = 0.0f;
  };

  struct Outputs
  {
    // these below are generated from local space requests
    RotationRequest upperRotationRequestLocal;
    float upperRotationRequestLocalImportance = 0.0f;
    RotationRequest lowerRotationRequestLocal;
    float lowerRotationRequestLocalImportance = 0.0f;
    TranslationRequest upperTranslationRequestLocal;
    float upperTranslationRequestLocalImportance = 0.0f;
    TranslationRequest lowerTranslationRequestLocal;
    float lowerTranslationRequestLocalImportance = 0.0f;
    // these below come from the world space requests
    RotationRequest upperRotationRequestWorld;
    float upperRotationRequestWorldImportance = 0.0f;
    RotationRequest lowerRotationRequestWorld;
    float lowerRotationRequestWorldImportance = 0.0f;
    TranslationRequest upperTranslationRequestWorld;
    float upperTranslationRequestWorldImportance = 0.0f;
    TranslationRequest lowerTranslationRequestWorld;
    float lowerTranslationRequestWorldImportance = 0.0f;
  };

  struct FeedbackOutputs
  {
    Vector3 rootSupportPoint{Vector3::InitZero}; ///< Position of spine root.
    float rootSupportPointImportance = 0.0f;
  };

  UpdateInputs in;
  FeedbackInputs feedIn;
  Outputs out;
  FeedbackOutputs feedOut;

  Spine* m_owner;
};

} // namespace eph
