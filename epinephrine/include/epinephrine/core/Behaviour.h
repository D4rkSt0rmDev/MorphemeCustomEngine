#pragma once

// BehaviourDef / Behaviour: the definition of a behaviour (shared, creates
// instances) and the base interface every concrete behaviour implements.

#include <cstddef>
#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/core/BehaviourParams.h"

namespace eph
{

class Body;
class Character;
class Behaviour;

//----------------------------------------------------------------------------------------------------------------------
// Definition of a behaviour, unique per behaviour type. Used to create instances
// and to describe which network modules the behaviour switches on while running.
class BehaviourDef
{
public:

  struct ModuleToEnable
  {
    unsigned int m_moduleIndex;
    bool         m_enableWithChildren;
  };

  virtual ~BehaviourDef() {}
  Behaviour* createInstance();
  virtual Behaviour* newInstance() const = 0;
  virtual const ModuleToEnable* getModulesToEnable(uint32_t& numToEnable) = 0;
};

//----------------------------------------------------------------------------------------------------------------------
// General interface to any behaviour.
class Behaviour
{
public:
  virtual ~Behaviour() {}
  virtual void create(BehaviourDef* behaviourDef);
  virtual void initialise(Character* owner);
  virtual void destroy();
  virtual bool isAnimationRequired(int32_t animationID) const = 0;
  virtual void interpretControlParams(const BehaviourControlParams* data) = 0;
  virtual void interpretMessageData(const BehaviourParameters* data) = 0;
  virtual void interpretAnimationMessage(const AnimationData* animationData, Body* body) = 0;
  virtual void handleOutputControlParams(BehaviourParameters::OutputControlParam* outputControlParams, size_t numOutputControlParams) = 0;
  virtual void handleEmittedMessages(uint32_t& messages) = 0;
  virtual void start();
  virtual void stop();
  virtual const char* getBehaviourName() const = 0;
  virtual int getBehaviourID() const = 0;
  virtual int getHighestPriority();
  virtual void setHighestPriority(int32_t priority);
  // Overridden by behaviours that have output control parameters. The base
  // class calls this on itself, therefore it is not pure virtual.
  virtual void clearOutputControlParamsData() {}

  BehaviourDef* getDefinition() const { return m_definition; }
  bool getEnabled() const { return m_enabled > 0; }

protected:
  const Character* m_owner;
  BehaviourDef* m_definition;
  int32_t m_priority;
  int32_t m_enabled; // int so it works with multiple enables and disables
};

} // namespace eph
