#include "epinephrine/core/CharacterDef.h"

#include "epinephrine/core/Body.h"
#include "epinephrine/core/Character.h"
#include "epinephrine/core/Module.h"
#include "epinephrine/core/NetworkInterface.h"
#include "epinephrine/rig/Rig.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void CharacterDef::create(BodyDef* bodyDef, BehaviourDefsBase* behaviourDefs)
{
  m_behaviourDefs = behaviourDefs;
  m_bodyDef = bodyDef;
}

//----------------------------------------------------------------------------------------------------------------------
void CharacterDef::destroy()
{
}

//----------------------------------------------------------------------------------------------------------------------
Character* CharacterDef::createInstance(
  Rig*            physicsRig,
  physx::PxScene* physicsScene,
  RootModule*     module,
  uint32_t        collisionIgnoreGroups,
  bool            addPartsToScene,
  DebugInterface* debugInterface)
{
  Character* character = new Character();
  character->create(this, module);

  Body* body = Body::createInstance(m_bodyDef, physicsRig, physicsScene, 0, addPartsToScene);
  EPH_ASSERT(body);

  character->initialise(collisionIgnoreGroups, body, debugInterface);
  return character;
}

//----------------------------------------------------------------------------------------------------------------------
void CharacterDef::destroyInstance(Character* character)
{
  EPH_ASSERT(character); // can't destroy a null pointer

  Body::destroyInstance(&character->getBody());
  character->destroy();
  deleteInstance(character);
}

//----------------------------------------------------------------------------------------------------------------------
void CharacterDef::deleteInstance(Character* character)
{
  delete character;
}

} // namespace eph
