# ADR-0006: L1 physical cell - MoveIt scene mirrored into Gazebo, rigid carry while grasped

- Status: accepted (2026-11-07)
- Context: L1 must answer "does the part end up where it should" with physics (drop, slide,
  tip, stack), not with MoveIt's kinematic bookkeeping. Parts are created at runtime
  (palletizing infeed `pal_*`, conveyor `part_*`), not only from the scene file.
- Decision: `kr3_gz/gz_scene_bridge` mirrors every MoveIt world object into Gazebo: static
  if the footprint does not fit the gripper (<= 60 mm), dynamic otherwise (density 700
  kg/m^3, mu 0.8). While the virtual gripper holds a part (attached in MoveIt), the bridge
  carries it rigidly with the attach link; after release Gazebo owns the pose and, once the
  part has been still for 0.5 s of simulated time, writes the measured rest pose back into
  MoveIt. Objects moved in MoveIt (conveyor, trial resets) are moved in Gazebo.
- Alternative rejected: Gazebo Fortress `DetachableJoint`. It needs one plugin instance per
  object compiled into the robot description (fixed names), and it attaches as soon as the
  child model exists, which would weld every part spawned at runtime to the arm for a few
  steps. A friction grasp with actuated fingers was postponed to the gripper selection
  (P7): it needs contact tuning that only pays off with the real finger geometry.
- Consequences: the carried part does not load the arm dynamically (31.5 g block vs 3 kg
  payload: negligible) and does not collide while carried (paths are planned collision-free);
  release, settling, stacking and placement error are physical. Fingers are held open in
  Gazebo (`gz_fingers`), the grasp decision stays the virtual gripper's (same as L0).
- Measured during bring-up: real-time factor 0.17 with the Gazebo GUI vs 0.96-1.0 headless
  (`gz_gui:=false`); experiments run headless and are only timing evidence at RTF ~ 1.
- World file (2026-11-08): L1 runs in `kr3_gz/worlds/kr3_cell.sdf` instead of Gazebo's stock
  `empty.sdf`, so every physics parameter is versioned: 1 ms step (4 steps per 4 ms control
  cycle), real-time factor 1, DART explicit, Contact system loaded, gravity 9.788 m/s^2 (local g
  at the cell instead of the 9.8 default: 0.12 % lower weight forces), GUI camera framed on the
  cell. Runs before this change used g = 9.8; the difference is below every reported resolution.
- Measured 2026-11-08 with hardware OpenGL (NVIDIA, `sim.sh` passes the GPU): RTF 0.91-0.997
  with the Gazebo GUI and RViz open, pick cycle 12-14 s at 25 % speed as in the headless
  campaigns. Experiments still run headless (`gz_gui:=false`) to keep RTF at 1.
- Payload check (2026-11-08, #19): the largest part, 30 x 30 x 50 mm at 700 kg/m^3, weighs
  31.5 g. Held at the datasheet reach of 0.541 m it adds 0.0315 kg x 9.788 m/s^2 x 0.541 m =
  0.17 Nm of gravity torque at A2: 1.1 % of what the rated 3 kg payload adds at the same reach
  (15.9 Nm) and 0.11 % of the A2 effort limit in the model (150 Nm). Its inertia changes the arm's
  dynamics by less than the uncertainty of the link inertias themselves (CAD estimates until P4
  identifies them), so the rigid carry is not a simplification that can change a result. A
  gripper with a heavier part (P7) is modelled through `$LOAD` and the URDF payload link instead.
