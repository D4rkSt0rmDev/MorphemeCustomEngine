#pragma once

// Character: container for everything a single character instance needs to
// operate. This is the main access point for the behaviour system - through it
// you can reach individual behaviours and the Body (and from there the limbs).

#include <cstddef>
#include <cstdint>
#include <map>

#include "epinephrine/core/Defines.h"
#include "epinephrine/core/BehaviourParams.h"

namespace eph
{

class Behaviour;
class Body;
class CharacterDef;
class DebugInterface;
class RootModule;

//----------------------------------------------------------------------------------------------------------------------
class Character
{
public:
  typedef std::map<int, Behaviour*> Behaviours;

  Character();
  virtual ~Character();

  virtual void create(CharacterDef* definition, RootModule* network);
  virtual void initialise(uint32_t collisionIgnoreGroups, Body* body, DebugInterface* debugInterface);
  virtual void destroy();

  // Access to the body.
  Body& getBody() { return *m_body; }
  const Body& getBody() const { return *m_body; }

  // Access to behaviours.
  Behaviour* getBehaviour(uint32_t behaviourID) const; /// Returns the behaviour with the specified ID.
  const Behaviours& getBehaviours() const;             /// Returns a map of behaviour IDs to behaviour pointers.
  virtual void disableBehaviourEffects();              /// Prevent behaviours from affecting the character.
  EPH_INLINE bool isBehaviourUpdateDisabled() const { return m_disableBehaviourUpdates; }
  bool isAnimationRequiredByBehaviour(int behaviourID, int32_t animationID) const; /// Is animation used by a behaviour.
  void startBehaviour(int behaviourID);                /// Enable the specified behaviour.
  void stopBehaviour(int behaviourID);                 /// Disable the specified behaviour.
  /// Forces all behaviours to stop and clears any internal state - e.g. just prior to assigning to a new network.
  void reset();

  /// The debug interface can be added after creation if it was not available at the time. This
  /// propagates the debug interface down through the modules too.
  void setDebugInterface(DebugInterface* debugInterface);

  virtual void prePhysicsStep(float timeDelta);  /// Called before every physics update.
  virtual void postPhysicsStep(float timeDelta); /// Called after every physics update.

  /// Get / set the priority of the highest priority node of the supplied behaviour's type. This
  /// priority is used to determine which instance of a behaviour node should configure that
  /// behaviour this frame.
  int32_t getHighestPriority(uint32_t id);
  void setHighestPriority(uint32_t id, int32_t priority);

  /// Copies output control parameter values from the behaviour to the outputControlParams array so
  /// that they can then be passed to the connected nodes in the network.
  void handleOutputControlParams(
    uint32_t behaviourID,
    BehaviourParameters::OutputControlParam* outputControlParams,
    size_t numOutputControlParams);

  /// Adds any messages emitted by this behaviour to the set of emitted messages for the highest
  /// priority node of this behaviour type.
  void handleEmitMessages(const uint32_t behaviourID, uint32_t& messages);

  /// Allows the specified behaviour to influence any joints that are enabled in the supplied joint
  /// mask (one flag per rig joint).
  void handlePhysicsJointMask(uint32_t behaviourID, const bool* useJointFlags, int numJoints);

  DebugInterface* getDebugInterface() const { return m_debugInterface; }

  CharacterDef* m_definition;            /// Definition data for this character that doesn't change at runtime.
  uint32_t      m_collisionIgnoreGroups; /// Copy of the rig's physics collision groups.
  RootModule*   m_rootModule;            /// Single reference to the network.

protected:
  virtual void updateNetwork(float timeStep);
  virtual void feedbackNetwork(float timeStep, bool clearUserInputs);

  /// The Body always exists and remains assigned to this character. In the future we might support
  /// multiple bodies - e.g. for different physics levels of detail.
  Body* m_body;

  DebugInterface* m_debugInterface;

  Behaviours m_behaviours;               /// List of behaviours that we own (and are responsible for creating/deleting).
  bool       m_disableBehaviourUpdates;  /// When set, behaviour updates are suspended.
  bool       m_behavioursActiveLastUpdate;
};

} // namespace eph
