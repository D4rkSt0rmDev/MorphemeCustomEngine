#pragma once

// GetUpController: engine-side procedural "get up from the ground" controller
// for the epinephrine (eph::) character stack.
//
// Euphoria itself has no get-up behaviour (NaturalMotion's own get-up systems
// live in the game integration, not in euphoriaCoreBehaviours - confirmed by
// grepping the reference SDK: the only "get up" references are a leftover
// comment in Limb.cpp about external-compliance scaling, no dedicated
// module). This is new engine-level logic, not a port.
//
// Approach: when the character is lying down, settled and not balanced, this drives a two-phase
// scripted recovery, both dynamics-only (no kinematic puppeting - that was tried for the roll and
// reliably crashed inside PhysX's setKinematicTarget, see GetUpController.cpp):
//  - Tuck: hips/knees/spine are driven towards a curled pose, ground friction is temporarily
//    lowered so the body can slide/roll instead of catching, and a small "upright assist" torque
//    on the pelvis (the same kind of simplification the reference calls a "cheat torque", e.g.
//    FreeFall's unported wrench impulse - see PROGRESO.md) nudges it towards vertical.
//  - Extend: hips/knees/spine are driven back towards standing (identity), friction is restored,
//    and a vertical lift assist plus the same upright torque get the pelvis up to a height Balance
//    can take over from.
// See GetUpController.cpp for the known limitation: from a starting orientation close to flat on
// the back, a single attempt often only partially recovers, so it keeps retrying automatically.
//
// Joint targets and the pelvis torque/lift are written each frame *after*
// EphCharacterSystem::prePhysicsStep() so they override whatever the eph behaviour network
// computed for those joints/that part that step; the eph network keeps running underneath the
// whole time (arms, head, ankles are left to it), and control is handed back to it simply by no
// longer overwriting once the sequence ends - Balance already knows how to hold/refine a standing
// pose, it just can't reach one from flat-on-the-ground on its own.

namespace CustomEngine
{

class EphCharacterSystem;

class GetUpController
{
public:
  GetUpController() = default;

  // Call once per frame, after EphCharacterSystem::prePhysicsStep(timeStep) and before the
  // physics scene simulates the step, so any joint targets written here win over this frame's
  // eph network output for the joints under get-up control.
  void update(float timeStep, EphCharacterSystem& character);

  // True while actively driving a get-up attempt (tuck or extend phase).
  bool isActive() const { return m_phase == Phase::Tuck || m_phase == Phase::Extend; }

private:
  enum class Phase
  {
    Idle,     // not fallen, or waiting to see if the character has genuinely settled
    Tuck,     // curl hips/knees/spine into a crouch
    Extend,   // drive hips/knees/spine back out towards standing
    Cooldown, // brief pause after an attempt before allowing another
  };

  void enterPhase(Phase phase);

  Phase m_phase = Phase::Idle;
  float m_phaseTimer = 0.0f;  // seconds since entering m_phase
  float m_settleTimer = 0.0f; // seconds the "fallen and still" condition has held, while Idle
  int   m_debugFrame = 0;     // throttles [GetUpDbg] printing (CE_DEBUG_GETUP=1)
};

} // namespace CustomEngine
