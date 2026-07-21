#include "epinephrine/core/Behaviour.h"

#include "epinephrine/core/Character.h"
#include "epinephrine/core/Module.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
Behaviour* BehaviourDef::createInstance()
{
  Behaviour* behaviour = newInstance();
  behaviour->create(this);
  return behaviour;
}

//----------------------------------------------------------------------------------------------------------------------
void Behaviour::create(BehaviourDef* behaviourDef)
{
  m_definition = behaviourDef;
}

//----------------------------------------------------------------------------------------------------------------------
void Behaviour::initialise(Character* owner)
{
  m_owner = owner;
  m_priority = 0;
  m_enabled = 0;
}

//----------------------------------------------------------------------------------------------------------------------
void Behaviour::destroy()
{
}

//----------------------------------------------------------------------------------------------------------------------
void Behaviour::start()
{
  EPH_LOG("Starting behaviour %s (m_enabled = %d)\n", getBehaviourName(), (int)m_enabled);

  m_enabled++;
  uint32_t numToEnable = 0;
  const BehaviourDef::ModuleToEnable* mte = getDefinition()->getModulesToEnable(numToEnable);

  for (uint32_t i = 0; i < numToEnable; i++)
  {
    m_owner->m_rootModule->enableOwners(mte[i].m_moduleIndex); // make sure owners are enabled first

    if (mte[i].m_enableWithChildren)
    {
      m_owner->m_rootModule->enableModuleAndChildren(mte[i].m_moduleIndex); // recursively enable the children
    }
    else
    {
      m_owner->m_rootModule->enable(mte[i].m_moduleIndex); // enable single module only
    }
  }

  clearOutputControlParamsData();
}

//----------------------------------------------------------------------------------------------------------------------
void Behaviour::stop()
{
  EPH_LOG("Stopping behaviour %s (m_enabled = %d)\n", getBehaviourName(), (int)m_enabled);

  EPH_ASSERT(m_enabled > 0);
  if (m_enabled <= 0)
    return;
  --m_enabled;
  uint32_t numToEnable = 0;
  const BehaviourDef::ModuleToEnable* mte = getDefinition()->getModulesToEnable(numToEnable);

  for (uint32_t i = 0; i < numToEnable; i++)
  {
    if (mte[i].m_enableWithChildren)
    {
      m_owner->m_rootModule->disableModuleAndChildren(mte[i].m_moduleIndex);
    }
    else
    {
      m_owner->m_rootModule->disable(mte[i].m_moduleIndex);
    }

    m_owner->m_rootModule->disableOwners(mte[i].m_moduleIndex); // then disable up the chain
  }
}

//----------------------------------------------------------------------------------------------------------------------
int32_t Behaviour::getHighestPriority()
{
  return m_priority;
}

//----------------------------------------------------------------------------------------------------------------------
void Behaviour::setHighestPriority(int32_t priority)
{
  m_priority = priority;
}

} // namespace eph
