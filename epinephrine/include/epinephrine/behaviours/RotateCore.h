#pragma once

// RotateCore module: reads requests for rotations of a core (chest or pelvis)
// and forwards them on to be used by swing/spine etc - ported from the
// RotateCore module implementation.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"

namespace eph
{

class BodySection;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class RotateCore : public Module
{
public:
  RotateCore(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override {}
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "RotateCore"; }

  void create(BodySection* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct UpdateInputs
  {
    RotationRequest rotationRequest;              ///< Requested rotation from higher level modules
    float rotationRequestImportance = 0.0f;
  };

  struct FeedbackInputs
  {
    RotationRequest oneWayRotationRequest;        ///< Requested rotation from lower level modules
    float oneWayRotationRequestImportance = 0.0f;
  };

  struct Outputs
  {
    RotationRequest rotationRequest;              ///< Rotation request forwarded on from lowerlevel modules
    float rotationRequestImportance = 0.0f;
    RotationRequest rotationUnsupportedRequest;   ///< Separate request for when body is unsupported.
    float rotationUnsupportedRequestImportance = 0.0f;
    RotationRequest oneWayRotationRequest;        ///< Request forwarded from feedIn.oneWayRotationRequest
    float oneWayRotationRequestImportance = 0.0f;
  };

  struct FeedbackOutputs
  {
    RotationRequest rotationRequest;              ///< Rotation request forwarded up from lowerlevel modules
    float rotationRequestImportance = 0.0f;
  };

  UpdateInputs in;
  FeedbackInputs feedIn;
  Outputs out;
  FeedbackOutputs feedOut;

  BodySection* m_owner;
};

} // namespace eph
