#include "epinephrine/core/DebugDraw.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
Vector3 getDefaultColourForControl(DebugControl control)
{
  switch (control)
  {
  case aimControl:             return Vector3(0.6f, 0.3f, 0.1f);   // brown
  case animateControl:         return Vector3(1.0f, 0.0f, 1.0f);   // purple
  case avoidControl:           return Vector3(0.4f, 1.0f, 1.0f);   // pale aqua
  case bufferControl:          return Vector3(0.5f, 0.0f, 0.0f);   // dark red
  case dodgeControl:           return Vector3(1.0f, 0.9f, 0.0f);   // yellow
  case freefallControl:        return Vector3(1.0f, 0.4f, 1.0f);   // lilac
  case grabControl:            return Vector3(1.0f, 1.0f, 1.0f);   // white
  case holdingSupportControl:  return Vector3(0.0f, 0.2f, 0.1f);   // dark blue green
  case interceptControl:       return Vector3(1.0f, 0.0f, 0.0f);   // red
  case objectSeenControl:      return Vector3(0.0f, 0.8f, 0.0f);   // green
  case objectSweepSucceededControl: return Vector3(1.0f, 0.6f, 0.6f); // light pink
  case placementControl:       return Vector3(1.0f, 1.0f, 0.7f);   // pale yellow
  case pointControl:           return Vector3(0.0f, 0.0f, 0.5f);   // dark blue
  case poseControl:            return Vector3(0.0f, 0.3f, 0.7f);   // blue turquoise
  case reachControl:           return Vector3(0.0f, 0.5f, 0.5f);   // turquoise
  case sitControl:             return Vector3(1.0f, 0.3f, 0.0f);   // dark orange
  case sittingSupportControl:  return Vector3(0.0f, 0.4f, 0.0f);   // dark green
  case spinControl:            return Vector3(0.7f, 0.5f, 0.0f);   // dark yellow
  case standingSupportControl: return Vector3(0.4f, 0.8f, 0.0f);   // yellow green
  case stepControl:            return Vector3(0.0f, 0.0f, 1.0f);   // blue
  case supportControl:         return Vector3(0.0f, 1.0f, 0.0f);   // green
  case swingControl:           return Vector3(1.0f, 0.9f, 0.0f);   // yellow
  case writheControl:          return Vector3(1.0f, 0.6f, 0.6f);   // pink
  case debugControlMax:        break; // no default: missing enums get caught by the compiler
  }

  return Vector3(1.0f, 1.0f, 1.0f);
}

//----------------------------------------------------------------------------------------------------------------------
const char* getDebugControlTypeName(uint32_t control)
{
  switch (control)
  {
  case aimControl:                  return "Aim";
  case animateControl:              return "Animate";
  case avoidControl:                return "Avoid";
  case bufferControl:               return "Buffer";
  case dodgeControl:                return "Dodge";
  case freefallControl:             return "Freefall";
  case grabControl:                 return "Grab";
  case holdingSupportControl:       return "HoldingSupport";
  case interceptControl:            return "Intercept";
  case objectSeenControl:           return "ObjectSeen";
  case objectSweepSucceededControl: return "ObjectSweepSucceeded";
  case placementControl:            return "Placement";
  case pointControl:                return "Point";
  case poseControl:                 return "Pose";
  case reachControl:                return "Reach";
  case sitControl:                  return "Sit";
  case sittingSupportControl:       return "SittingSupport";
  case spinControl:                 return "Spin";
  case standingSupportControl:      return "StandingSupport";
  case stepControl:                 return "Step";
  case supportControl:              return "Support";
  case swingControl:                return "Swing";
  case writheControl:               return "Writhe";
  case debugControlMax:             break;
  }

  return "Unknown control";
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 convertControlAmountsToDefaultColour(const LimbControlAmounts& controlAmounts)
{
  Vector3 result(Vector3::InitZero);
  float total = 0.0f;
  for (uint32_t i = 0; i != debugControlMax; ++i)
  {
    result += getDefaultColourForControl((DebugControl)i) * controlAmounts.m_controlAmounts[i];
    total += controlAmounts.m_controlAmounts[i];
  }
  if (total > 0.0f)
    result /= total;
  return result;
}

} // namespace eph
