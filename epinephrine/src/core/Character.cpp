#include "epinephrine/core/Character.h"

#include "epinephrine/core/Behaviour.h"
#include "epinephrine/core/Body.h"
#include "epinephrine/core/CharacterDef.h"
#include "epinephrine/core/Module.h"
#include "epinephrine/core/NetworkInterface.h"
#include "epinephrine/core/RigPartUserData.h"
#include "epinephrine/rig/Rig.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// Reset the per-part contact accumulation that is still being reported by the physics callbacks.
static void resetReportedContacts(Body* body)
{
  Rig* rig = body->getPhysicsRig();
  if (!rig)
    return;

  const uint32_t numParts = rig->getNumParts();
  for (uint32_t i = 0; i < numParts; ++i)
  {
    RigPartUserData* userData = RigPartUserData::getFromPart(rig->getPart(i));
    if (userData)
      userData->reset();
  }
}

//----------------------------------------------------------------------------------------------------------------------
Character::Character() :
  m_definition(0),
  m_collisionIgnoreGroups(0),
  m_rootModule(0),
  m_body(0),
  m_debugInterface(0),
  m_disableBehaviourUpdates(false),
  m_behavioursActiveLastUpdate(false)
{
}

//----------------------------------------------------------------------------------------------------------------------
Character::~Character()
{
}

//----------------------------------------------------------------------------------------------------------------------
void Character::create(CharacterDef* definition, RootModule* network)
{
  m_definition = definition;
  EPH_ASSERT(m_behaviours.empty());

  const uint32_t numBehaviours = m_definition->m_behaviourDefs->getNumBehaviourDefs();
  for (uint32_t i = 0; i < numBehaviours; ++i)
  {
    BehaviourDef* behaviourDef = m_definition->m_behaviourDefs->getBehaviourDef(i);
    Behaviour* behaviour = behaviourDef->createInstance();
    behaviour->create(behaviourDef);
    m_behaviours.insert(Behaviours::value_type(behaviour->getBehaviourID(), behaviour));
  }

  network->create(0);
  m_rootModule = network;
}

//----------------------------------------------------------------------------------------------------------------------
void Character::setDebugInterface(DebugInterface* debugInterface)
{
  m_debugInterface = debugInterface;
  m_rootModule->setDebugInterface(debugInterface);
}

//----------------------------------------------------------------------------------------------------------------------
void Character::initialise(uint32_t collisionIgnoreGroups, Body* body, DebugInterface* debugInterface)
{
  m_collisionIgnoreGroups = collisionIgnoreGroups;
  m_body = body;
  m_disableBehaviourUpdates = false;
  m_behavioursActiveLastUpdate = false;

  for (Behaviours::const_iterator it = m_behaviours.begin(); it != m_behaviours.end(); ++it)
  {
    Behaviour* behaviour = it->second;
    behaviour->initialise(this);
  }

  m_rootModule->initialise();
  m_rootModule->setCharacter(this);
  m_rootModule->enable(0);

  setDebugInterface(debugInterface);
}

//----------------------------------------------------------------------------------------------------------------------
void Character::destroy()
{
  // There's no need to destroy the modules themselves; they are owned by the network.
  for (Behaviours::const_iterator it = m_behaviours.begin(); it != m_behaviours.end(); ++it)
  {
    Behaviour* behaviour = it->second;
    behaviour->destroy();
    delete behaviour;
  }
  m_behaviours.clear();
}

//----------------------------------------------------------------------------------------------------------------------
Behaviour* Character::getBehaviour(uint32_t behaviourID) const
{
  Behaviours::const_iterator it = m_behaviours.find((int)behaviourID);
  if (it != m_behaviours.end())
  {
    return it->second;
  }

  EPH_ASSERT_FAIL();
  EPH_LOG("Unable to find behaviour ID %d\n", (int)behaviourID);
  return 0;
}

//----------------------------------------------------------------------------------------------------------------------
const Character::Behaviours& Character::getBehaviours() const
{
  return m_behaviours;
}

//----------------------------------------------------------------------------------------------------------------------
void Character::disableBehaviourEffects()
{
  m_body->disableBehaviourEffects();
  m_behavioursActiveLastUpdate = false;

  // Also need to reset the contacts that still get reported.
  resetReportedContacts(m_body);
}

//----------------------------------------------------------------------------------------------------------------------
bool Character::isAnimationRequiredByBehaviour(int behaviourID, int32_t animationID) const
{
  if (m_disableBehaviourUpdates)
  {
    return false;
  }

  Behaviours::const_iterator it = m_behaviours.find(behaviourID);
  if (it != m_behaviours.end())
  {
    return it->second->isAnimationRequired(animationID);
  }

  EPH_LOG("Invalid behaviour ID %d\n", behaviourID);
  return false;
}

//----------------------------------------------------------------------------------------------------------------------
void Character::startBehaviour(int behaviourID)
{
  Behaviours::iterator it = m_behaviours.find(behaviourID);
  if (it != m_behaviours.end())
  {
    it->second->start();
  }
  else
  {
    EPH_LOG("Invalid behaviour ID %d\n", behaviourID);
  }
  // force a feedback update
  m_behavioursActiveLastUpdate = false;
}

//----------------------------------------------------------------------------------------------------------------------
void Character::stopBehaviour(int behaviourID)
{
  Behaviours::iterator it = m_behaviours.find(behaviourID);
  if (it != m_behaviours.end())
  {
    it->second->stop();
  }
  else
  {
    EPH_LOG("Invalid behaviour ID %d\n", behaviourID);
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Character::reset()
{
  for (Behaviours::iterator it = m_behaviours.begin(); it != m_behaviours.end(); ++it)
  {
    Behaviour* behaviour = it->second;
    if (behaviour->getEnabled())
    {
      behaviour->stop();
    }
  }
  m_behavioursActiveLastUpdate = false;
}

//----------------------------------------------------------------------------------------------------------------------
void Character::prePhysicsStep(float timeDelta)
{
  if (m_disableBehaviourUpdates)
  {
    // Just need to reset the contacts that still get reported.
    resetReportedContacts(m_body);
    return;
  }

  // May need to prepare behaviours by running a feedback pass.
  if (!m_behavioursActiveLastUpdate)
  {
    m_body->postPhysicsStep(timeDelta);
    feedbackNetwork(timeDelta, false);
  }
  m_behavioursActiveLastUpdate = true;

  updateNetwork(timeDelta);                       // This is the 'network update'.
  m_body->prePhysicsStep(timeDelta, m_debugInterface); // This is the 'behaviour tech' (minus the 'dynamic state').
}

//----------------------------------------------------------------------------------------------------------------------
void Character::postPhysicsStep(float timeDelta)
{
  if (m_disableBehaviourUpdates)
  {
    return;
  }

  m_body->postPhysicsStep(timeDelta);
  feedbackNetwork(timeDelta, true);

  // The contacts accumulated during this physics step have now been consumed
  // by the feedback pass above (getNumContacts()/inContact reads throughout
  // Leg/Arm/Head/LimbSharedState etc.). Clear them so a part that stops
  // touching anything decays back to "not in contact" instead of the last
  // positive count sticking forever - previously this reset only happened on
  // the disabled-behaviour path, so once any part first touched something its
  // getNumContacts() never returned to 0 again.
  resetReportedContacts(m_body);
}

//----------------------------------------------------------------------------------------------------------------------
int32_t Character::getHighestPriority(uint32_t behaviourID)
{
  Behaviours::iterator it = m_behaviours.find((int)behaviourID);
  if (it != m_behaviours.end())
  {
    return it->second->getHighestPriority();
  }

  EPH_LOG("Invalid behaviour ID %d\n", (int)behaviourID);
  return -1;
}

//----------------------------------------------------------------------------------------------------------------------
void Character::setHighestPriority(uint32_t behaviourID, int32_t priority)
{
  Behaviours::iterator it = m_behaviours.find((int)behaviourID);
  if (it != m_behaviours.end())
  {
    it->second->setHighestPriority(priority);
  }
  else
  {
    EPH_LOG("Invalid behaviour ID %d\n", (int)behaviourID);
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Character::handleOutputControlParams(
  uint32_t behaviourID,
  BehaviourParameters::OutputControlParam* outputControlParams,
  size_t numOutputControlParams)
{
  if (m_disableBehaviourUpdates)
  {
    return;
  }

  Behaviours::iterator it = m_behaviours.find((int)behaviourID);
  if (it != m_behaviours.end())
  {
    it->second->handleOutputControlParams(outputControlParams, numOutputControlParams);
  }
  else
  {
    EPH_LOG("Character::handleOutputControlParams Invalid behaviour ID %d\n", (int)behaviourID);
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Character::handleEmitMessages(const uint32_t behaviourID, uint32_t& messages)
{
  if (m_disableBehaviourUpdates)
  {
    return;
  }

  Behaviours::iterator it = m_behaviours.find((int)behaviourID);
  if (it != m_behaviours.end())
  {
    it->second->handleEmittedMessages(messages);
  }
  else
  {
    EPH_LOG("Character::handleEmitMessages Invalid behaviour ID %d\n", (int)behaviourID);
  }
}

//----------------------------------------------------------------------------------------------------------------------
namespace
{
// Adapts a plain bool-per-joint mask to the JointChooser interface.
class FlagJointChooser : public Rig::JointChooser
{
public:
  FlagJointChooser(const bool* flags, int numFlags) : m_flags(flags), m_numFlags(numFlags) {}
  bool useJoint(int32_t index) const override
  {
    return index >= 0 && index < m_numFlags && m_flags[index];
  }
  const bool* m_flags;
  int m_numFlags;
};
} // anonymous namespace

//----------------------------------------------------------------------------------------------------------------------
void Character::handlePhysicsJointMask(
  uint32_t EPH_UNUSED(behaviourID),
  const bool* useJointFlags,
  int numJoints)
{
  if (m_body)
  {
    FlagJointChooser chooser(useJointFlags, numJoints);
    chooser.m_rigDef = m_body->getPhysicsRig()->getRigDef();
    m_body->handlePhysicsJointMask(chooser);
  }
}

//----------------------------------------------------------------------------------------------------------------------
void Character::updateNetwork(float timeStep)
{
  EPH_ASSERT(timeStep >= 0.0f);
  if (timeStep == 0.0f)
  {
    return; // Nothing needs updating.
  }

  m_rootModule->update(timeStep);
}

//----------------------------------------------------------------------------------------------------------------------
void Character::feedbackNetwork(float timeStep, bool EPH_UNUSED(clearUserInputs))
{
  // Note, this timeStep early-out relies on the fact that feedback control parameters are not
  // cleared each frame, hence there will still be valid feedback data when timeStep=0.
  EPH_ASSERT(timeStep >= 0.0f);
  if (timeStep == 0.0f)
  {
    return; // Nothing needs updating.
  }

  m_rootModule->feedback(timeStep);
}

} // namespace eph
