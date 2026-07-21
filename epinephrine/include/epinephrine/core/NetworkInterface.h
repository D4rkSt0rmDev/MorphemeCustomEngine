#pragma once

// Interface to a behaviour network library: the description of the network,
// the table of behaviour defs it supports, and creation/destruction of network
// (root module) instances.

#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/core/Behaviour.h"

namespace eph
{

class Module;
class RootModule;

//----------------------------------------------------------------------------------------------------------------------
// Container arrangement that lets a concrete network interface allocate all the
// defs it needs without needing two allocation calls.
struct BehaviourDefsBase
{
  virtual ~BehaviourDefsBase() {}
  virtual unsigned int getNumBehaviourDefs() const = 0;
  virtual BehaviourDef* getBehaviourDef(unsigned int index) const = 0;
};

//----------------------------------------------------------------------------------------------------------------------
template <unsigned int Size>
struct BehaviourDefs : public BehaviourDefsBase
{
  virtual BehaviourDef* getBehaviourDef(unsigned int index) const { EPH_ASSERT(index < Size); return m_defs[index]; }
  virtual unsigned int getNumBehaviourDefs() const { return Size; }

  BehaviourDef* m_defs[Size];
};

//----------------------------------------------------------------------------------------------------------------------
class NetworkInterface
{
public:

  NetworkInterface() : m_defs(0) {}
  virtual ~NetworkInterface() {}

  // call getDesc() to see if this is a network you want to / can use
  struct Description
  {
    uint32_t m_uid;
    uint8_t  m_numLimbsSupported;
  };

  virtual const Description& getDesc() const = 0;

  /// Call init() on derived instances to build instances of behaviour defs.
  virtual void init() = 0;

  /// Returns managed array of BehaviourDefs describing all available behaviours, instantiated during init().
  virtual BehaviourDefsBase* getBehaviourDefs() const { EPH_ASSERT(m_defs); return m_defs; }

  /// Creates an instance of the behaviour network, returns the root module.
  virtual RootModule* createNetwork() const = 0;

  /// Destroys an instance of the behaviour network.
  virtual bool destroyNetwork(Module** rootModuleOut) const = 0;

  /// Call term() to tidy up and delete the behaviour def instances.
  virtual void term() {}

protected:
  BehaviourDefsBase* m_defs;
};

} // namespace eph
