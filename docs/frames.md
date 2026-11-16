# Frames and conventions

```
world -> base_link (robot mount, measured in P4)
base_link -> base        KUKA $ROBROOT (identity here)
base_link -> link_1 ... link_6   joint_a1..a6 (= KUKA A1..A6)
link_6 -> flange         KUKA $FLANGE: x axis = flange normal
flange -> tool0          ROS-I tool frame: z axis = flange normal (rpy 0, pi/2, 0)
tool0 -> gripper_base    ATTACH GRIPPER HERE (fixed)
gripper_base -> gripper_tcp   = KUKA TOOL_DATA[n]
```

| Convention | KUKA | ROS | Code |
|---|---|---|---|
| Joint values | degrees | radians, same sign (axis directions in the URDF encode KUKA's signs) | `math.radians` |
| Positions | mm | m | `kuka_frame_to_matrix` |
| Orientation | A, B, C = rotate Z, then Y', then X'' | RPY about fixed X, Y, Z (same matrix) | **A = yaw, B = pitch, C = roll** - `kr3_common.kuka_frames` |

At all-zero the arm is stretched horizontally (flange at x = 615 mm, z = 365 mm in this
model). KUKA HOME {0, -90, 90, 0, 0, 0}: upper arm vertical, forearm horizontal.
The platform's "home" adds A5 = 90 deg so the tool points down.

## Kinematic offsets (identical to the ROS-I KR 3 R540 description; P1 confirms on your arm)

| Offset | Value | Meaning |
|---|---|---|
| d1 | 345 mm | base_link to A2 height |
| a1 | 20 mm | A1 to A2 horizontal |
| a2 | 260 mm | upper arm |
| a3 | 20 mm | A3 to A4 vertical |
| d4 | 260 mm | forearm to wrist centre |
| d6 | 75 mm | wrist centre to flange (matches the ROS-I KR 3 R540 description) |

`a1 + a2 + d4 = 540 mm` is consistent with the datasheet reach of 541 mm (tested).
Run `ros2 run kr3_tools fk_validate` against smartPAD readings: errors that grow with reach mean a
link length; a constant offset means the base frame; a sign flip means an axis direction.

**Measured on the KR C4 (P1, 2026-11-08/09).** The smartPAD Cartesian display with tool and base
$NULLFRAME is the URDF frame **`tool0`** in `base` (12 jogged poses: < 0.08 deg against `tool0`, a
constant 90 deg against `flange`); `fk_validate` compares against `tool0` by default. With a tool
active, the display shows that tool's TCP: `fk_validate --tool x,y,z,a,b,c` (its TOOL_DATA)
converts back. 20 exact poses (`krc_files/kr3_p1/`, A1 -150..150 deg) with TOOL_DATA[1] active:
max 0.009 mm, 0.0084 deg, i.e. the display resolution (`docs/figures/P1_fk_errors.svg`).
Note: the programs on this controller keep tool 1 ("HO1", 36.7/0.24/32.4 mm, -3.98/-4.59/0 deg)
active even when tool 0 is picked in the jog options; read the T/B field in the status bar.

## Mirroring into the controller

| Quantity | ROS (truth) | KR C4 |
|---|---|---|
| TCP | `tcp_joint` origin in `parallel_gripper.xacro` | TOOL_DATA[n] |
| Payload | `<inertial>` of gripper + part | LOAD_DATA[n] |
| Workpiece frame | frames under `world` | BASE_DATA[n] |

Entering tool/load data on the controller is a configuration change: lab owner present,
before/after screenshots, entry in `krc_files/CHANGELOG.md`.
