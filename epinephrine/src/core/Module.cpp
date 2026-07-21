#include "epinephrine/core/Module.h"

#include <cstring>
#include <ctime>

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
Module::~Module()
{
}

//----------------------------------------------------------------------------------------------------------------------
void Module::initialise()
{
  clearAllData();
  int32_t number = getNumChildren();
  for (int32_t i = 0; i < number; i++)
    getChild(i)->initialise();
}

//----------------------------------------------------------------------------------------------------------------------
void Module::getModuleNames(char* names, char* parentNames, int32_t nameLength, int32_t& numModules)
{
  for (int32_t i = 0; i < numModules; i++)
  {
    if (!strcmp(getClassName(), &names[nameLength * i])) // already considered this module type
      return;
  }

  strcpy_s(&names[nameLength * numModules], nameLength, getClassName());
  const char* parentName = getOwner() ? getOwner()->getClassName() : "";
  strcpy_s(&parentNames[nameLength * numModules], nameLength, parentName);
  numModules++;

  int32_t numChildren = getNumChildren();
  for (int32_t i = 0; i < numChildren; ++i)
  {
    Module* module = getChild(i);
    module->getModuleNames(names, parentNames, nameLength, numModules);
  }
}

//----------------------------------------------------------------------------------------------------------------------
RootModule::RootModule() :
  Module(0),
  m_debugInterface(0),
  m_character(0),
  m_allModules(0),
  m_numModules(0),
  m_moduleEnableStates(0)
{
  time_t t = time(0);
  m_networkSeed = (uint32_t)t;
}

//----------------------------------------------------------------------------------------------------------------------
const RootModule* Module::getRootModule() const
{
  const Module* result = this;
  while (result->getOwner())
  {
    result = result->getOwner();
  }
  return (const RootModule*)result;
}

//----------------------------------------------------------------------------------------------------------------------
int32_t RootModule::getAllDebugEnabledModuleNames(char* names, int nameLength) const
{
  int32_t numModules = 0;
  for (uint32_t i = 0; i < m_numModules; i++)
  {
    const char* modClass = m_allModules[i]->getClassName();
    const ModuleEnableState& mes = m_moduleEnableStates[i];
    if (!mes.m_enabled)
      continue;

    // horrendous O(n-sq) but n is tiny
    bool alreadyEncountered = false;
    for (int c = 0; c < numModules; c++)
    {
      if (!strcmp(modClass, &names[nameLength * c]))
      {
        alreadyEncountered = true;
        break;
      }
    }
    if (!alreadyEncountered)
    {
      strcpy_s(&names[nameLength * numModules], nameLength, modClass);
      numModules++;
    }
  }
  return numModules;
}

//----------------------------------------------------------------------------------------------------------------------
int32_t RootModule::getAllEnabledModules(Module** modules)
{
  int32_t numModules = 0;
  getEnabledModules(modules, numModules);
  return numModules;
}

//----------------------------------------------------------------------------------------------------------------------
bool RootModule::isModuleEnabled(const char* name)
{
  // Search through all the enabled modules.
  const int32_t maxModules = 128;
  Module* enabledModules[maxModules];
  int32_t numEnabledModules = getAllEnabledModules(enabledModules);
  EPH_ASSERT(numEnabledModules < maxModules);
  for (int32_t i = 0; i < numEnabledModules; ++i)
  {
    Module* module = enabledModules[i];
    if (strcmp(module->getClassName(), name) == 0)
    {
      return true;
    }
  }

  return false;
}

//----------------------------------------------------------------------------------------------------------------------
void RootModule::setCharacter(Character* myCharacter)
{
  m_character = myCharacter;
  initLimbIndices();
}

//----------------------------------------------------------------------------------------------------------------------
void RootModule::enable(uint32_t moduleIndex)
{
  EPH_ASSERT(moduleIndex < m_numModules);
  ModuleEnableState& mes = m_moduleEnableStates[moduleIndex];

  if (!mes.m_enabled) // each module should recursively enable its children and its owner
  {
    m_allModules[moduleIndex]->clearAllData();
    m_allModules[moduleIndex]->entry();
  }
  mes.m_enabled++;
}

//----------------------------------------------------------------------------------------------------------------------
void RootModule::enableOwners(uint32_t moduleIndex)
{
  EPH_ASSERT(moduleIndex < m_numModules);
  Module* owner = (Module*)m_allModules[moduleIndex]->getOwner(); // we have to force it to be non-const here
  if (owner)
  {
    enableOwners(owner->getManifestIndex());
    enable(owner->getManifestIndex());
  }
}

//----------------------------------------------------------------------------------------------------------------------
void RootModule::enableModuleAndChildren(uint32_t moduleIndex)
{
  EPH_ASSERT(moduleIndex < m_numModules);
  enable(moduleIndex);

  Module* md = m_allModules[moduleIndex];

  int32_t number = md->getNumChildren();
  for (int32_t i = 0; i < number; i++)
  {
    enableModuleAndChildren(md->getChild(i)->getManifestIndex());
  }
}

//----------------------------------------------------------------------------------------------------------------------
void RootModule::disable(uint32_t moduleIndex)
{
  EPH_ASSERT(moduleIndex < m_numModules);
  ModuleEnableState& mes = m_moduleEnableStates[moduleIndex];

  EPH_ASSERT(mes.m_enabled > 0);
  mes.m_enabled--;
}

//----------------------------------------------------------------------------------------------------------------------
void RootModule::disableOwners(uint32_t moduleIndex)
{
  EPH_ASSERT(moduleIndex < m_numModules);
  Module* owner = (Module*)m_allModules[moduleIndex]->getOwner();
  if (owner)
  {
    disable(owner->getManifestIndex());
    disableOwners(owner->getManifestIndex());
  }
}

//----------------------------------------------------------------------------------------------------------------------
void RootModule::disableModuleAndChildren(uint32_t moduleIndex)
{
  EPH_ASSERT(moduleIndex < m_numModules);
  Module* md = m_allModules[moduleIndex];

  int32_t number = md->getNumChildren();
  for (int32_t i = 0; i < number; i++)
  {
    disableModuleAndChildren(md->getChild(i)->getManifestIndex());
  }

  disable(moduleIndex);
}

//----------------------------------------------------------------------------------------------------------------------
void RootModule::getEnabledModules(Module** modules, int& numModules)
{
  for (uint32_t i = 0; i < m_numModules; i++)
  {
    if (isEnabled(i))
    {
      modules[numModules] = m_allModules[i];
      numModules++;
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void RootModule::setDebugInterface(DebugInterface* debugInterface)
{
  m_debugInterface = debugInterface;
}

} // namespace eph
