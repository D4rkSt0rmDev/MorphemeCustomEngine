#pragma once

// ArmBrace module: reaches the hand out to intercept an incoming hazard
// (ported, in simplified form, from the ArmBrace module implementation - see
// Brace.h for the intercept-only scope note).

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/Brace.h"

namespace eph
{

class Arm;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class ArmBrace : public Module
{
public:
  ArmBrace(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = BraceData(); placePos = Vector3(Vector3::InitZero); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "ArmBrace"; }

  void create(Arm* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct FeedbackOutputs
  {
    RotationRequest rootRotationRequest; ///< spine twist to help aim the brace
    float rootRotationRequestImportance = 0.0f;
  };

  BraceUpdateInputs in;
  BraceData data;
  Vector3 placePos{Vector3::InitZero}; ///< where the hand is aiming (world space)
  BraceOutputs out;
  FeedbackOutputs feedOut;

  Arm* m_owner;
};

} // namespace eph
