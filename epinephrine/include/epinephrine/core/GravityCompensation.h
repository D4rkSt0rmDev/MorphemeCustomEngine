#pragma once

// Gravity compensation: counteracts the sagging effect of gravity on a
// physically simulated character. For each limb that is flagged as supported
// (either at its end, e.g. a planted foot, or at its root) the module works
// out which gravity vector applies, then walks the limb's joint chain
// accumulating subtree masses and applies the compensating torques needed to
// hold the character up against gravity.

#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"

namespace eph
{

class Rig;
class Limb;
class DebugInterface;

/// Class devoted to compensating for the sagging effects of gravity.
class GravityCompensation
{
public:
  void init(int numLimbs, Limb* limbRef);
  void deinit();
  void apply(Rig* rig, DebugInterface* debugDraw);
  void setLimbLength(int limb, int length);
  void setLimbBodyIndex(int limb, int count, int bodyIndex);
  EPH_INLINE void setGravity(const Vector3& gravity) { m_gravity = gravity; }
  /// This scales the torques that are applied.
  EPH_INLINE void setLimbGravityCompensationMultiplier(uint32_t limb, float compensation)
  {
    EPH_ASSERT(limb < m_numLimbs);
    EPH_ASSERT(compensation >= 0.0f);
    m_limb[limb].gravityCompensationMultiplier = compensation;
  }
  EPH_INLINE void setLimbRootSupported(uint32_t limb, float rootSupported)
  {
    EPH_ASSERT(limb < m_numLimbs);
    m_limb[limb].rootSupported = rootSupported;
  }
  EPH_INLINE float getLimbRootSupported(uint32_t limb) const { return m_limb[limb].rootSupported; }
  EPH_INLINE bool getLimbEndSupported(uint32_t limb)
  {
    EPH_ASSERT(limb < m_numLimbs);
    return m_limb[limb].endSupported;
  }
  EPH_INLINE void setLimbEndSupported(uint32_t limb, bool endSupported)
  {
    EPH_ASSERT(limb < m_numLimbs);
    m_limb[limb].endSupported = endSupported;
  }
  /// This function below scales up joint force to account for the resistance of the ground in
  /// achieving an acceleration it is an approximation based on the masses on either side of each
  /// joint 1 is default, which gives no force multiplication at all. Higher values will increase
  /// the maximum multiplication factor... a factor which only gets really high if the feet have
  /// very low mass and are touching the ground
  EPH_INLINE void setSupportForceMultiplier(uint32_t limb, float supportForceMultipler)
  {
    EPH_ASSERT(limb < m_numLimbs);
    m_limb[limb].supportForceMultipler = supportForceMultipler;
  }
  EPH_INLINE void setTotalMass(float totalMass) { m_totalMass = totalMass; }

  static bool getDebugDrawTorquesFlag();
  static void setDebugDrawTorquesFlag(bool b);
  static bool getDebugDrawGravityFlag();
  static void setDebugDrawGravityFlag(bool b);
  EPH_INLINE void setOrderedLimbIndices(int order, int limbIndex) { m_orderedLimbIndices[order] = limbIndex; }
  EPH_INLINE void setZMPOffset(const Vector3& ZMPOffset) { m_ZMPOffset = ZMPOffset; }
  /// Set away from -1 for spine when front and back limbs are supporting.
  EPH_INLINE void setBridgeSupportLimb(int limbIndex) { m_bridgeSupportLimb = limbIndex; }
  EPH_INLINE void setLimbIsLeg(int limbIndex) { m_limb[limbIndex].isLeg = true; }

private:
  struct PartData
  {
    Vector3 subtreeCOM;
    Vector3 partTorque;
    float subtreeMass;
    float subtreePartMass; // mass of the part only - not including extra held objects
    bool isSupported;
    bool hasIterated;
  };

  typedef struct
  {
    int* bodyIndex;
    int length;
    float rootSupported;
    float gravityCompensationMultiplier;
    float supportForceMultipler;
    bool endSupported;
    bool isLeg;
  } LimbData;

  int m_orderedLimbIndices[32];
  Vector3 m_gravity;
  Vector3 m_ZMPOffset;
  Vector3 m_centreOfMass;
  LimbData* m_limb;
  uint32_t m_numLimbs;

  /// Total mass of the parts plus held objects.
  float m_totalMass;
  /// Total mass of the parts.
  float m_totalPartMass;
  Limb* m_limbRef;
  int m_bridgeSupportLimb;

  void applyGravityCompensation(
    DebugInterface* debugDraw,
    int limbIndex,
    Rig* rig,
    PartData* partData,
    const Vector3* grav);
};

} // namespace eph
