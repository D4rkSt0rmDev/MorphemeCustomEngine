#pragma once

// Dimensional scaling: converts values appropriate for the reference character
// into values suitable for the actual character, by multiplying by the scale
// of the relevant units.

namespace eph
{

class DimensionalScaling
{
public:
  // Each of these takes an unscaled value (e.g. one appropriate for use on the
  // reference character) and converts it to a scaled one.
  float scaleTime(float val) const { return val * m_timeScale; }
  float scaleFrequency(float val) const { return val / m_timeScale; }
  float scaleImminence(float val) const { return val / m_timeScale; }
  template<typename T> T scaleDist(const T& val) const { return val * m_distScale; }
  float scaleArea(float val) const { return val * m_distScale * m_distScale; }
  float scaleVolume(float val) const { return val * m_distScale * m_distScale * m_distScale; }
  float scaleAng(float val) const { return val; }
  float scaleMass(float val) const { return val * m_massScale; }
  template<typename T> T scaleVel(const T& val) const { return val * (m_distScale / m_timeScale); }
  template<typename T> T scaleAccel(const T& val) const { return val * (m_distScale / (m_timeScale * m_timeScale)); }
  template<typename T> T scaleAngVel(const T& val) const { return val / m_timeScale; }
  template<typename T> T scaleAngAccel(const T& val) const { return val / (m_timeScale * m_timeScale); }
  template<typename T> T scaleInertia(const T& val) const { return val * (m_massScale * m_distScale * m_distScale); }
  template<typename T> T scaleForce(const T& val) const { return val * (m_massScale * m_distScale / (m_timeScale * m_timeScale)); }
  template<typename T> T scaleTorque(const T& val) const { return val * (m_massScale * m_distScale * m_distScale / (m_timeScale * m_timeScale)); }
  template<typename T> T scaleImpulse(const T& val) const { return val * (m_massScale * m_distScale / m_timeScale); }
  template<typename T> T scaleAngImpulse(const T& val) const { return val * (m_massScale * m_distScale * m_distScale / m_timeScale); }
  template<typename T> T scaleStiffness(const T& val) const { return val / m_timeScale; }
  template<typename T> T scaleStrength(const T& val) const { return val / (m_timeScale * m_timeScale); }
  template<typename T> T scaleDamping(const T& val) const { return val / m_timeScale; }

  void setToDefault() { m_timeScale = m_distScale = m_massScale = 1.0f; }

  // Note that in principle there is an angScale... but it's always 1.
  float m_timeScale = 1.0f;
  float m_distScale = 1.0f;
  float m_massScale = 1.0f;
};

} // namespace eph
