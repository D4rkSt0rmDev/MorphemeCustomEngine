#pragma once

// Helper functions + SCALE_* macros that pull the DimensionalScaling from a
// SCALING_SOURCE expression defined before including this header.

#include "epinephrine/core/DimensionalScaling.h"

namespace eph
{
// These are just helper functions - normally use the macros below in behaviour code.
template<typename T> T scaleFrequency(const T& val, const DimensionalScaling& ds) { return ds.scaleFrequency(val); }
template<typename T> T scaleTime(const T& val, const DimensionalScaling& ds)      { return ds.scaleTime(val); }
template<typename T> T scaleDist(const T& val, const DimensionalScaling& ds)      { return ds.scaleDist(val); }
template<typename T> T scaleArea(const T& val, const DimensionalScaling& ds)      { return ds.scaleArea(val); }
template<typename T> T scaleVolume(const T& val, const DimensionalScaling& ds)    { return ds.scaleVolume(val); }
template<typename T> T scaleAng(const T& val, const DimensionalScaling& ds)       { return ds.scaleAng(val); }
template<typename T> T scaleMass(const T& val, const DimensionalScaling& ds)      { return ds.scaleMass(val); }
template<typename T> T scaleVel(const T& val, const DimensionalScaling& ds)       { return ds.scaleVel(val); }
template<typename T> T scaleAccel(const T& val, const DimensionalScaling& ds)     { return ds.scaleAccel(val); }
template<typename T> T scaleAngVel(const T& val, const DimensionalScaling& ds)    { return ds.scaleAngVel(val); }
template<typename T> T scaleAngAccel(const T& val, const DimensionalScaling& ds)  { return ds.scaleAngAccel(val); }
template<typename T> T scaleInertia(const T& val, const DimensionalScaling& ds)   { return ds.scaleInertia(val); }
template<typename T> T scaleForce(const T& val, const DimensionalScaling& ds)     { return ds.scaleForce(val); }
template<typename T> T scaleTorque(const T& val, const DimensionalScaling& ds)    { return ds.scaleTorque(val); }
template<typename T> T scaleImpulse(const T& val, const DimensionalScaling& ds)   { return ds.scaleImpulse(val); }
template<typename T> T scaleAngImpulse(const T& val, const DimensionalScaling& ds){ return ds.scaleAngImpulse(val); }
template<typename T> T scaleStiffness(const T& val, const DimensionalScaling& ds) { return val / ds.m_timeScale; }
template<typename T> T scaleStrength(const T& val, const DimensionalScaling& ds)  { return val / (ds.m_timeScale * ds.m_timeScale); }
template<typename T> T scaleDamping(const T& val, const DimensionalScaling& ds)   { return val / ds.m_timeScale; }
} // namespace eph

// The following macros let you call the scaling function from different places
// in the behaviour code. Define SCALING_SOURCE to indicate where the
// dimensional scaling comes from before including this header, e.g.:
//   #define SCALING_SOURCE data->dimensionalScaling
//   #define SCALING_SOURCE owner->data->dimensionalScaling

#ifndef SCALING_SOURCE
#error "#define SCALING_SOURCE before including DimensionalScalingHelpers.h"
#endif

#ifdef SCALE_TIME
#undef SCALE_TIME
#undef SCALE_DIST
#undef SCALE_AREA
#undef SCALE_VOLUME
#undef SCALE_ANG
#undef SCALE_MASS
#undef SCALE_VEL
#undef SCALE_ANGVEL
#undef SCALE_ACCEL
#undef SCALE_ANGACCEL
#undef SCALE_INERTIA
#undef SCALE_FORCE
#undef SCALE_TORQUE
#undef SCALE_IMPULSE
#undef SCALE_ANGIMPULSE
#undef SCALE_FREQUENCY
#undef SCALE_STIFFNESS
#undef SCALE_STRENGTH
#undef SCALE_DAMPING
#endif

#define       SCALE_TIME(v) eph::scaleTime(v,       SCALING_SOURCE)
#define       SCALE_DIST(v) eph::scaleDist(v,       SCALING_SOURCE)
#define       SCALE_AREA(v) eph::scaleArea(v,       SCALING_SOURCE)
#define     SCALE_VOLUME(v) eph::scaleVolume(v,     SCALING_SOURCE)
#define        SCALE_ANG(v) v
#define       SCALE_MASS(v) eph::scaleMass(v,       SCALING_SOURCE)
#define        SCALE_VEL(v) eph::scaleVel(v,        SCALING_SOURCE)
#define     SCALE_ANGVEL(v) eph::scaleAngVel(v,     SCALING_SOURCE)
#define      SCALE_ACCEL(v) eph::scaleAccel(v,      SCALING_SOURCE)
#define   SCALE_ANGACCEL(v) eph::scaleAngAccel(v,   SCALING_SOURCE)
#define    SCALE_INERTIA(v) eph::scaleInertia(v,    SCALING_SOURCE)
#define      SCALE_FORCE(v) eph::scaleForce(v,      SCALING_SOURCE)
#define     SCALE_TORQUE(v) eph::scaleTorque(v,     SCALING_SOURCE)
#define    SCALE_IMPULSE(v) eph::scaleImpulse(v,    SCALING_SOURCE)
#define SCALE_ANGIMPULSE(v) eph::scaleAngImpulse(v, SCALING_SOURCE)
#define  SCALE_FREQUENCY(v) eph::scaleFrequency(v,  SCALING_SOURCE)
#define  SCALE_STIFFNESS(v) eph::scaleStiffness(v,  SCALING_SOURCE)
#define   SCALE_STRENGTH(v) eph::scaleStrength(v,   SCALING_SOURCE)
#define    SCALE_DAMPING(v) eph::scaleDamping(v,    SCALING_SOURCE)

// imminence is defined as 1/time
#define SCALE_IMMINENCE SCALE_FREQUENCY
