#pragma once

// Definition unique per body type. Each body type has a single topology: the
// set of limbs, their kinds, the physics rig they map onto and the default
// pose data. Instances of a body type are created from this definition.

#include <cstdint>

namespace eph
{

class AnimRigDef; // animation rig definition
class Body;
class DataBuffer; // raw animation data buffer
class LimbDef;
class RigDef;

//----------------------------------------------------------------------------------------------------------------------
/// Definition unique per body type. Each body type is 1 topology.
//----------------------------------------------------------------------------------------------------------------------
class BodyDef
{
public:

  struct SelfAvoidance
  {
    float radius;
  };

  RigDef* getPhysicsRigDef() const { return m_physicsRigDef; }
  void setPhysicsRigDef(RigDef* physicsRigDef) { m_physicsRigDef = physicsRigDef; }
  AnimRigDef* getRig() const { return m_rigRef; }
  void setRig(AnimRigDef* rig) { m_rigRef = rig; }

  AnimRigDef* m_rigRef;
  RigDef* m_physicsRigDef;
  uint32_t m_numLimbs;
  uint32_t m_rootLimbIndex;
  DataBuffer* m_defaultPoseAnimData;
  LimbDef** m_limbDefs;

  uint32_t m_numArmLimbs;
  uint32_t m_numHeadLimbs;
  uint32_t m_numLegLimbs;
  uint32_t m_numSpineLimbs;

  SelfAvoidance m_selfAvoidance;

  int32_t getFirstArmLimbIndex() const { return 0; }
  int32_t getFirstHeadLimbIndex() const { return m_numArmLimbs; }
  int32_t getFirstLegLimbIndex() const { return m_numArmLimbs + m_numHeadLimbs; }
  int32_t getFirstSpineLimbIndex() const { return m_numArmLimbs + m_numHeadLimbs + m_numLegLimbs; }

  int32_t getLastArmLimbIndex() const { return m_numArmLimbs - 1; }
  int32_t getLastHeadLimbIndex() const { return m_numArmLimbs + m_numHeadLimbs - 1; }
  int32_t getLastLegLimbIndex() const { return m_numArmLimbs + m_numHeadLimbs + m_numLegLimbs - 1; }
  int32_t getLastSpineLimbIndex() const { return m_numArmLimbs + m_numHeadLimbs + m_numLegLimbs + m_numSpineLimbs - 1; }

  uint32_t getLimbIndexFromName(const char* limbName, bool matchPartial = false) const;
  const char* getLimbNameFromIndex(uint16_t i) const;
  uint32_t getLimbNames(char* names, uint16_t nameLength) const;
  uint32_t getNumLimbs() const { return m_numLimbs; }

protected:
  friend class Body;
};

} // namespace eph
