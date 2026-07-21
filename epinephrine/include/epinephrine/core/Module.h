#pragma once

// The Module is the base type that the entire behaviour network derives from.
//
// Differences from the reference framework this is ported from:
//  - no serialisation (storeState/restoreState were specific to the old runtime)
//  - no ModuleDataAllocator: hand-written modules own their data as members
//  - debug drawing goes through eph::DebugInterface (no-op by default)

#include <cstdint>

#include "epinephrine/core/Defines.h"

namespace eph
{

class Junction;
class ModuleCon;
class Character;
class RootModule;
class DebugInterface;

//----------------------------------------------------------------------------------------------------------------------
class Module
{
public:

  Module(ModuleCon* moduleCon) :
    m_moduleCon(moduleCon),
    m_childIndex(-1),
    m_manifestIndex(-1)
  {
  }

  virtual ~Module();

  virtual void clearAllData() = 0;

  virtual void create(Module* EPH_UNUSED(parent), int childIndex = -1) { m_childIndex = childIndex; }
  virtual void entry() = 0;

  virtual int32_t getNumChildren() const = 0;
  virtual Module* getChild(int32_t index) const = 0;
  virtual const char* getChildName(int32_t index) const = 0;

  // This clears all the data in this module and calls initialise on all its children
  void initialise();

  ModuleCon* getConnections() { return m_moduleCon; }
  virtual const Module* getOwner() const { return 0; }
  virtual const char* getClassName() const { return 0; }

  EPH_INLINE int getChildIndex() const { return m_childIndex; }
  EPH_INLINE int getManifestIndex() const { return m_manifestIndex; }

  // called from the root module during construction
  EPH_INLINE void assignManifestIndex(int index) { EPH_ASSERT(m_manifestIndex == -1); m_manifestIndex = index; }

  // Step up the owner hierarchy until we find the root (the behaviour network).
  const RootModule* getRootModule() const;

  // Gets all the module names (active or not). numModules should be set to 0, and on return will
  // contain the number of unique module names. The name of each module's parent is also returned
  // (with the same index as the associated module name).
  void getModuleNames(char* names, char* parentNames, int32_t nameLength, int32_t& numModules);

protected:

  ModuleCon* m_moduleCon;

private:

  int m_childIndex;     // if in an array of child modules, which index into the array this instance is. -1 if not in an array
  int m_manifestIndex;  // unique index into the root module table

  Module();
};

//----------------------------------------------------------------------------------------------------------------------
class ModuleCon
{
public:
  virtual ~ModuleCon() {}

  virtual void create(Module* module, Module* owner) = 0;

  // Combiner functions are optionally overridden by subclasses with relevant
  // connections and hence the need for an associated combiner. Otherwise they
  // are not, so the following are provided as a set of no-op defaults.
  virtual void combineInputs(Module* EPH_UNUSED(modulePtr))         {}
  virtual void combineOutputs(Module* EPH_UNUSED(modulePtr))        {}
  virtual void combineFeedbackInputs(Module* EPH_UNUSED(modulePtr)) {}
  virtual void combineFeedbackOutputs(Module* EPH_UNUSED(modulePtr)){}
};

//----------------------------------------------------------------------------------------------------------------------
class RootModule : public Module
{
public:

  RootModule();

  int32_t getAllDebugEnabledModuleNames(char* names, int nameLength) const;
  int32_t getAllEnabledModules(Module** modules);
  bool isModuleEnabled(const char* name);
  uint32_t getNumModules() const { return m_numModules; }

  void setCharacter(Character* myCharacter);
  Character* getCharacter() const { return m_character; }

  virtual void update(float timeStep) = 0;
  virtual void feedback(float timeStep) = 0;

  virtual void initLimbIndices() = 0;

  const char* getModuleName(uint32_t moduleIndex) const { return m_allModules[moduleIndex]->getClassName(); }
  Module* getModule(uint32_t moduleIndex) const { return m_allModules[moduleIndex]; }

  // control of module enabling / disabling
  void enable(uint32_t moduleIndex);
  void disable(uint32_t moduleIndex);
  void enableOwners(uint32_t moduleIndex);
  void disableOwners(uint32_t moduleIndex);
  void enableModuleAndChildren(uint32_t moduleIndex);
  void disableModuleAndChildren(uint32_t moduleIndex);
  void setDebugInterface(DebugInterface* debugInterface);
  DebugInterface* getDebugInterface() const { return m_debugInterface; }

  // The network's random number generator seed is initialised to a value that will be different for
  // all characters and from run to run. If the game wants determinism then they can subsequently
  // call setNetworkRandomSeed().
  inline void setNetworkRandomSeed(uint32_t seed) { m_networkSeed = seed; }
  // This gets the network random seed and then modifies it, so that if modules contain RNGs and
  // start at the same time, their random numbers won't be identical, but also if the seed is
  // initialised to a constant then the behaviour can be made deterministic.
  inline uint32_t getAndBumpNetworkRandomSeed() const { return m_networkSeed++; }

  EPH_INLINE bool isEnabled(uint32_t moduleIndex) const
  {
    EPH_ASSERT(moduleIndex < m_numModules);
    const ModuleEnableState& mes = m_moduleEnableStates[moduleIndex];
    return (mes.m_enabled && mes.m_enabledByOwner);
  }

  EPH_INLINE void setEnabledByOwner(uint32_t moduleIndex, bool enabled)
  {
    EPH_ASSERT(moduleIndex < m_numModules);
    ModuleEnableState& mes = m_moduleEnableStates[moduleIndex];
    mes.m_enabledByOwner = enabled;
  }
  EPH_INLINE bool isEnabledByOwner(uint32_t moduleIndex) const
  {
    EPH_ASSERT(moduleIndex < m_numModules);
    const ModuleEnableState& mes = m_moduleEnableStates[moduleIndex];
    return mes.m_enabledByOwner != 0;
  }

  void getEnabledModules(Module** modules, int& numModules);

  // execution of the network, implemented by the concrete behaviour network
  virtual void executeNetworkUpdate(float timeStep) = 0;
  virtual void executeNetworkFeedback(float timeStep) = 0;

protected:

  DebugInterface* m_debugInterface;

  Character*      m_character;

  // flattened list of all modules held in this network (owned by the derived class)
  Module**         m_allModules;
  uint32_t         m_numModules;
  mutable uint32_t m_networkSeed;

  struct ModuleEnableState
  {
    int32_t m_enabled;
    // This flag is cleared on limbs that exist in the network but not in the rig.
    // This is just so they can be discarded from updates etc.
    bool m_enabledByOwner;
  };
  ModuleEnableState* m_moduleEnableStates;
};

} // namespace eph
