#pragma once

// LegBrace module: reaches the foot out to intercept an incoming hazard, and
// reports a BraceState so BraceChooser can decide which leg should actually
// do it (ported, in simplified form, from the LegBrace module implementation
// - see Brace.h for the intercept-only scope note).

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/Brace.h"

namespace eph
{

class Leg;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class LegBrace : public Module
{
public:
  LegBrace(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override
  {
    data = BraceData();
    protectPoint = Vector3(Vector3::InitZero);
    placePos = Vector3(Vector3::InitZero);
  }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "LegBrace"; }

  void create(Leg* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);
  void feedback(float timeStep, DebugInterface* pDebugDrawInst);

  struct FeedbackOutputs
  {
    BraceState braceState;
  };

  BraceUpdateInputs in;
  BraceData data;
  Vector3 protectPoint{Vector3::InitZero}; ///< point along body being protected (interpolated towards the pelvis)
  Vector3 placePos{Vector3::InitZero};     ///< where the foot is aiming (world space)
  BraceOutputs out;
  FeedbackOutputs feedOut;

  Leg* m_owner;
};

} // namespace eph
