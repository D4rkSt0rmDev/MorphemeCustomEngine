#pragma once

// Debug drawing support: control-type enum, per-limb control amounts and the
// DebugInterface the behaviour network writes debug geometry through.
// The default implementation is a no-op; the engine can install a real one.

#include <cstdint>
#include <cstring>

#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Matrix34.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// Minimal debug-draw interface used by the behaviour network. All methods have
// no-op defaults so modules can call it unconditionally.
class DebugInterface
{
public:
  virtual ~DebugInterface() {}

  virtual void drawLine(const Vector3&, const Vector3&, const Vector3&) {}
  virtual void drawPoint(const Vector3&, float, const Vector3&) {}
  virtual void drawSphere(const Vector3&, float, const Vector3&) {}
  virtual void drawVector(const Vector3&, const Vector3&, const Vector3&, float = 1.0f) {}
  virtual void drawMatrix(const Matrix34&, float = 1.0f) {}
  virtual void drawText(const Vector3&, const char*, const Vector3&) {}
};

//----------------------------------------------------------------------------------------------------------------------
enum DebugControl
{
  aimControl,
  animateControl,
  avoidControl,
  bufferControl,
  dodgeControl,
  freefallControl,
  grabControl,
  holdingSupportControl,
  interceptControl,
  objectSeenControl,
  objectSweepSucceededControl,
  placementControl,
  pointControl,
  poseControl,
  reachControl,
  sitControl,
  sittingSupportControl,
  spinControl,
  standingSupportControl,
  stepControl,
  supportControl,
  swingControl,
  writheControl,
  debugControlMax
};

//----------------------------------------------------------------------------------------------------------------------
// How much of each control type a limb is currently applying. Used both for
// debug colouring and by modules that blend limb control requests.
class LimbControlAmounts
{
public:
  void setControlAmount(uint32_t control, float amount) { m_controlAmounts[control] = amount; }
  void setToZero() { memset(m_controlAmounts, 0, sizeof(m_controlAmounts)); }

  LimbControlAmounts operator*(float f) const
  {
    LimbControlAmounts result = *this;
    result *= f;
    return result;
  }
  void operator*=(float f)
  {
    for (uint32_t i = 0; i != MAX_NUM_DEBUG_CONTROLS; ++i)
      m_controlAmounts[i] *= f;
  }
  LimbControlAmounts operator+(const LimbControlAmounts& other) const
  {
    LimbControlAmounts result = *this;
    result += other;
    return result;
  }
  void operator+=(const LimbControlAmounts& other)
  {
    for (uint32_t i = 0; i != MAX_NUM_DEBUG_CONTROLS; ++i)
      m_controlAmounts[i] += other.m_controlAmounts[i];
  }

  // Fixed array size; in practice only controls up to debugControlMax are processed.
  static const uint32_t MAX_NUM_DEBUG_CONTROLS = 28;
  float m_controlAmounts[MAX_NUM_DEBUG_CONTROLS];
};

static_assert(debugControlMax <= LimbControlAmounts::MAX_NUM_DEBUG_CONTROLS,
              "control enum fits in the amounts array");

/// Gets the default colour for the specified control type.
Vector3 getDefaultColourForControl(DebugControl control);

/// Converts to a colour using all the control amounts and the default colours.
Vector3 convertControlAmountsToDefaultColour(const LimbControlAmounts& controlAmounts);

/// Returns the display name for the control type.
const char* getDebugControlTypeName(uint32_t control);

} // namespace eph
