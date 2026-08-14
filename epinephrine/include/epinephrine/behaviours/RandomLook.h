#pragma once

// RandomLook module: generates random, low-importance look targets around the
// head and forwards them down to the head/eyes pipeline (ported from the
// RandomLook module implementation). The reference has no behaviour control
// params of its own - the parameters arrive as an input pin (combined by
// priority from the IdleAwake and Writhe behaviour interfaces), so the plain
// POD Params struct lives inside UpdateInputs here.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/math/RNG.h"

namespace eph
{

class MyNetwork;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class RandomLook : public Module
{
public:
  //--------------------------------------------------------------------------------------------------------------------
  // Look parameters (ported from the RandomLookParameters type). In the reference the
  // behaviour interfaces pre-scale times/distances with the network's DimensionalScaling
  // before sending them, so callers here must do the same (see IdleAwake /
  // WritheBehaviourInterfaceImpl in the reference).
  struct Params
  {
    float lookTimescale = 1.0f;      ///< Scale time used to modify the look targets.
    float lookAmount = 1.0f;         ///< Weight (importance) of the look request.
    float lookRangeUpDown = 0.5f;    ///< Max vertical deflection of the target, radians.
    float lookRangeSideways = 0.5f;  ///< Max horizontal deflection of the target, radians.
    float lookWithWholeBody = 0.5f;  ///< How much of the body to move when looking, 0 to 1.
    float lookFocusDistance = 5.0f;  ///< Distance in front of the head to place the target.
    float lookVerticalOffset = 0.0f; ///< Vertical offset applied to every target.
    float lookTransitionTime = 0.5f; ///< Time to blend between consecutive look targets.
  };

  RandomLook(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override;
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "RandomLook"; }

  void create(MyNetwork* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
    Vector3 lookTarget{Vector3::InitZero};       ///< Current random look target, world space.
    Vector3 lastLookTarget{Vector3::InitZero};   ///< Smoothed look target, world space.
    Vector3 lastLookTargetRate{Vector3::InitZero}; ///< Rate of change of the smoothed target.
    ModuleRNG rng;
    float lookTargetTimer = -1.0f;               ///< Time until a new random target is picked.
    bool needToInitialise = true;                ///< Snap the smoothed target to the next new target.
  };

  struct UpdateInputs
  {
    Params randomLookParameters;
    float randomLookParametersImportance = 0.0f;
  };

  struct Outputs
  {
    TargetRequest lookTarget; ///< Forwarded to HeadEyes (via the network's look junction).
    float lookTargetImportance = 0.0f;
  };

  struct FeedbackInputs
  {
    Vector3 headPosition{Vector3::InitZero}; ///< The centre of the head (heads[0].feedOut).
    float headPositionImportance = 0.0f;
  };

  Data data;
  UpdateInputs in;
  Outputs out;
  FeedbackInputs feedIn;

  MyNetwork* m_owner;
};

} // namespace eph
