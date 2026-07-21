#pragma once

// CharacterDef: one per character type. Holds the shared definition data and
// creates/destroys Character instances.

#include <cstdint>

#include "epinephrine/core/Defines.h"

namespace physx { class PxScene; }

namespace eph
{

class BodyDef;
class Character;
class DebugInterface;
class Rig;
class RootModule;
struct BehaviourDefsBase;

//----------------------------------------------------------------------------------------------------------------------
class CharacterDef
{
  friend class Character;
public:
  CharacterDef() : m_behaviourDefs(0), m_bodyDef(0) {}
  virtual ~CharacterDef() {}

  virtual void create(BodyDef* bodyDef, BehaviourDefsBase* behaviourDefs);
  virtual void destroy();

  virtual Character* createInstance(
    Rig*            physicsRig,
    physx::PxScene* physicsScene,
    RootModule*     module,
    uint32_t        collisionIgnoreGroups,
    bool            addPartsToScene,
    DebugInterface* debugInterface);

  virtual void destroyInstance(Character* character);

protected:
  void deleteInstance(Character* character);

  BehaviourDefsBase* m_behaviourDefs; // may be shared by many character defs
  BodyDef*           m_bodyDef;
};

} // namespace eph
