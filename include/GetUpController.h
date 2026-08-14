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
//  - Roll: from supine ("dead beetle" - flat on the back, which is where a knocked-down ragdoll
//    usually ends up) the body is rolled about its own head-to-toe axis until it is face down.
//    This has to happen first: rolling like a log barely lifts the centre of mass, whereas the
//    upright assist below is a sit-up about a horizontal axis and cannot win from flat on the back.
//  - Tuck: hips/knees/spine are driven towards a curled pose so the knees come under the body,
//    ground friction is temporarily lowered so it can slide instead of catching, and an "upright
//    assist" torque on the pelvis and chest (the same kind of simplification the reference calls
//    a "cheat torque", e.g. FreeFall's unported wrench impulse - see PROGRESO.md) plus a partial
//    lift unweight the hips.
//  - Rise: the hips *extend* while the knees stay folded, which is what actually brings the torso
//    up over the knees - a kneel. Doing this in the same phase as the knee extension (as an
//    earlier version did) just fights itself: hip flexion is what holds the chest down.
//  - Lunge: one hip stays flexed with its knee opening, planting that foot ahead of the body,
//    while the other leg keeps kneeling. Extending both legs straight out of the kneel instead
//    (as an earlier version did) has nothing under the centre of mass and simply tips the
//    character onto its face - measured, repeatedly.
//  - Extend: both legs drive out, friction is restored, and a vertical lift assist plus the same
//    upright torque get the pelvis up over that foot, to a height Balance can take over from.
// Balance's "support with arms" is switched on for the duration (and restored afterwards) so the
// network plants the hands and pushes with them, instead of leaving the arms splayed out.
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

  // True while actively driving a get-up attempt (roll, tuck or extend phase).
  bool isActive() const
  {
    return m_phase != Phase::Idle && m_phase != Phase::Cooldown;
  }

private:
  enum class Phase
  {
    Idle,     // not fallen, or waiting to see if the character has genuinely settled
    Roll,     // roll about the head-to-toe axis until face down
    Tuck,     // curl hips/knees/spine to bring the knees under the body
    Rise,     // extend the hips (knees still folded) so the torso comes up over the knees
    Lunge,    // plant one foot ahead of the body, the other leg still kneeling
    Extend,   // drive up over that foot, to a height Balance can take over from
    Cooldown, // brief pause after an attempt before allowing another
  };

  void enterPhase(Phase phase);

  Phase m_phase = Phase::Idle;
  float m_phaseTimer = 0.0f;  // seconds since entering m_phase
  float m_settleTimer = 0.0f; // seconds the "fallen and still" condition has held, while Idle
  int   m_debugFrame = 0;     // throttles [GetUpDbg] printing (CE_DEBUG_GETUP=1)

  // Rig joint/part indices, resolved once from the character def's limb tables (rig-agnostic:
  // Fred's RigPhysXDef-order literals or the retargeted rig's own indices - see
  // GetUpController.cpp). -1 = not resolved yet.
  int m_jointHipL = -1, m_jointKneeL = -1;
  int m_jointHipR = -1, m_jointKneeR = -1;
  int m_jointSpine[3] = { -1, -1, -1 };
  int m_pelvisPartIndex = -1;

  // Tuck pose angles, clamped once into this rig's own joint limits (see GetUpController.cpp):
  // a retargeted rig's limits come from its PhysicsAsset and can be much tighter than the
  // default rig's, and driving past a hard limit only makes the joint jitter against it.
  bool  m_tuckAnglesResolved = false;
  float m_hipFlex = 0.0f;
  float m_kneeFlex = 0.0f;
  float m_spineCurl[3] = { 0.0f, 0.0f, 0.0f };

  int  m_chestPartIndex = -1;
  bool m_savedSupportWithArms = false; // Balance's own value, restored when the attempt ends

  // The spine chain's parts (pelvis..chest), which the roll turns as one piece.
  static const int kMaxTorsoParts = 8;
  int m_torsoParts[kMaxTorsoParts] = { -1, -1, -1, -1, -1, -1, -1, -1 };
  int m_numTorsoParts = 0;

  // This character's own standing pelvis height, sampled the first time it is seen balanced.
  // All the get-up height thresholds are fractions of it, so they follow the rig instead of
  // being the default rig's absolute numbers (see GetUpController.cpp).
  float m_standingPelvisHeight = 0.0f;
};

} // namespace CustomEngine
