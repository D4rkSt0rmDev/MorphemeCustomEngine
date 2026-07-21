#pragma once

// SupportPolygon module: collects support points and builds them into a
// polygon structure (ported from the SupportPolygon module implementation).
// The network owns two instances: the standing support polygon and the
// sitting support polygon.

#include "epinephrine/core/Module.h"
#include "epinephrine/behaviours/BehaviourTypes.h"
#include "epinephrine/behaviours/EnvironmentSupportPoly.h"

namespace eph
{

class BodyFrame;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class SupportPolygon : public Module
{
public:
  enum Constants
  {
    rigMaxNumSupports =
      NetworkConstants::networkMaxNumLegs + NetworkConstants::networkMaxNumArms + NetworkConstants::networkMaxNumSpines
  };

  SupportPolygon(ModuleCon* moduleCon) : Module(moduleCon), m_owner(0) {}

  // Module API
  void clearAllData() override { data = Data(); }
  void entry() override {}
  int32_t getNumChildren() const override { return 0; }
  Module* getChild(int32_t) const override { return 0; }
  const char* getChildName(int32_t) const override { return 0; }
  const Module* getOwner() const override;
  const char* getClassName() const override { return "SupportPolygon"; }

  void create(BodyFrame* owner, int childIndex);

  void update(float timeStep, DebugInterface* pDebugDrawInst);

  struct Data
  {
    Environment::SupportPoly polygon; ///< set of 3d points.
  };

  struct UpdateInputs
  {
    bool includeLegSupportPoints = false;
    bool includeArmSupportPoints = false;
    bool includeSpineSupportPoints = false;
  };

  struct FeedbackInputs
  {
    Vector3 supportPoints[rigMaxNumSupports]; ///< Incoming points which define the support.
    float supportPointsImportance[rigMaxNumSupports] = {};
    float fullySupported = 0.0f; ///< Affects lean vector and makes inside-support-polygon return true.
  };

  struct Outputs
  {
    Environment::SupportPoly polygon; ///< The calculated polygon of support.
    float polygonImportance = 0.0f;
    Vector3 offsetFromPolygon{Vector3::InitZero}; ///< Offset of test position from polygon.
    float offsetFromPolygonImportance = 0.0f;
  };

  Data data;
  UpdateInputs in;
  FeedbackInputs feedIn;
  Outputs out;

  BodyFrame* m_owner;
};

} // namespace eph
