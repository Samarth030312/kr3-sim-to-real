# ADR-0008: L1 finger-contact grasp (`grasp:=contact`)

Status: proposed (opt-in), 2026-11-08. Issue #20. Extends ADR-0006.

## Context

ADR-0006 carries a grasped part rigidly: the dynamic part waits on a parking platform while a
visual ghost follows the gripper, and the grasp decision is geometric (the part's width fits
between the open fingers). That is right for planning-level evidence but leaves the last physics
gap at L1: nothing checks that the fingers can actually hold the part, that it does not slip
during fast moves, or where it really sits in the fingers at release. It also gave the finger
joints two publishers at L1 (Gazebo's broadcaster with the fingers held open, and the virtual
gripper's own simulated closure).

## Decision

`grasp:=contact` (L1 only; default `rigid` until validated):

- The finger joints are commanded by `finger_controller` (JointGroupPositionController on both
  fingers). Gazebo's position path drives the joint velocity with the force capped by the URDF
  joint effort, which is the gripper's grip force (`grip_force`, 20 N per finger by default):
  closing on a part is a force-limited squeeze, as with a pneumatic gripper.
- The virtual gripper commands the fingers (fully closed for a grasp), reads them back from
  `/joint_states` and does not publish finger states itself. Grasped = the fingers stalled within
  `stall_margin` (3 mm) of the part width; closed further = missed. A grasped part is still
  attached in MoveIt, for collision-aware planning only.
- The scene bridge (`contact_grasp`) leaves a held part a physics body: no parking platform, no
  ghost, no teleport. At release the part is where the fingers left it and is measured to rest
  like any other.

Required squeeze: holding the 31.5 g part against gravity with friction 0.8 needs
m g / (2 mu) = 0.19 N per finger; 20 N leaves a factor 100 for accelerations at 25 % speed.

## Consequences

- Slip, mis-grasps and release poses become physical outcomes, measured like the rest.
- Contact parameters (friction, stiffness) now affect results; they are the next calibration
  item once the real gripper and parts are chosen (P7).
- Validation before it becomes the default: the C04 applications at L1 with `grasp:=contact`,
  compared with the rigid baseline (success, place error, cycle time).

## First measurements (2026-11-08, L1, 25 % speed, pick-and-place seed 21)

| grasp | success | notes |
|---|---|---|
| rigid (default) | 5/5 | unchanged |
| contact | 4/5 | every grasp closes to exactly the 30.0 mm part width and lifts the part by friction (recorded); every part lands on its target within 0.4 mm (measured rest pose) |

Open before contact can become the default:

- MoveIt's carried-part pose is 10.0 mm off the physical part along the finger axis on every
  trial (exactly the per-finger clearance, (50 - 30) / 2 mm): the part ends up against one
  finger's open position during the approach or the closing, not centred as MoveIt assumes. The
  close-up recording shows the part carried against one finger. Planning around the part is off
  by that much until the attach pose is corrected from the measured finger openings.
- One trial in five fails the place check although its measured rest pose is on target: the
  check still read MoveIt's release pose in that trial (ordering of the bridge's "moving" / "at
  rest" reports around a release is to be instrumented).
- Gazebo Fortress ignores the URDF `<mimic>`: the fingers move independently (a real parallel
  gripper couples them). The node measures the gap as left + right; coupling the fingers in the
  simulation is part of the fix.
