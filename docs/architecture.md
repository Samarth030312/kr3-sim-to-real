# Architecture

**The application code never knows whether it is talking to a simulator or to steel.**
Only the ros2_control hardware plugin changes (launch argument `mode`).

## SIL -> HIL ladder

```mermaid
flowchart LR
    subgraph L0["L0 Pure SIL (mode:=mock) - tested in CI"]
      A0["MoveIt 2 / apps"] --> B0[ros2_control<br/>mock_components]
    end
    subgraph L1["L1 Physics SIL (mode:=gz)"]
      A1["MoveIt 2 / apps"] --> B1[ign_ros2_control<br/>Gazebo Fortress]
    end
    subgraph L2["L2 Protocol SIL (mode:=rsisim) - tested in CI"]
      A2["MoveIt 2 / apps"] --> B2["kr3_rsi driver (C++)"] -->|UDP XML 4 ms| C2["kr3_rsi_sim (C)"]
    end
    subgraph L3["L3 Controller-in-the-loop (mode:=real)"]
      A3["MoveIt 2 / apps"] --> B3["kr3_rsi driver (C++)"] -->|UDP 4 ms, wired| C3[KR C4 + KR3<br/>T1, reduced speed]
      C3 -.joint states.-> D3["Twin: virtual objects,<br/>virtual gripper"]
    end
    subgraph L4["L4 Full HIL"]
      A4[same stack] --> B4[driver] --> C4[KR C4 + KR3] --> E4["Real gripper via KR C4 I/O"]
    end
    L0 ==> L1 ==> L2 ==> L3 ==> L4
```

## Packages (all C++17, ament_cmake; launch files XML; tests gtest)

| Package | Role |
|---|---|
| `kr3_description` | KR3 R540 xacro (kinematics = ROS-I KR 3 R540 description, real KUKA meshes), one ros2_control switch for mock/gz/rsisim/real |
| `kr3_common` | KUKA A,B,C <-> ROS RPY/quaternion, URDF forward kinematics, Phase 1 FK validation |
| `kr3_interfaces` | `CellStatus.msg`, `RequestMode.srv` |
| `kr3_supervisor` | cell state machine; activates the motion controller only in ARMED/MOVING; watchdog -> FAULT |
| `kr3_moveit_config` | SRDF, KDL, OMPL + Pilz (PTP/LIN/CIRC), T1 Cartesian limit 250 mm/s, Servo |
| `kr3_bringup` | `cell.launch.xml` + `hw_<mode>.launch.xml`, controllers (250 Hz = 4 ms RSI cycle), C++ end-to-end tests |
| `kr3_rsi` | RSI over UDP: C protocol library (no allocation in the hot path), C KR C4 RSI simulator (lag/delay/timeout/packet loss), C++ ros2_control hardware interface |
| `kr3_apps` | C++ welding (LIN/CIRC/weave, arc on/off), dispensing, conveyor (belt sim + photo-eye) picking, palletizing; each run writes CSV/JSON (+ bag) |
| `kr3_gripper_sim` | parametric parallel gripper xacro, virtual gripper action server, grip-force sizing |
| `kr3_cell` | table/walls/tray/objects -> MoveIt planning scene, reset service |
| `kr3_pick_place` | Pilz-based pick-and-place state machine + randomized trial runner |
| `kr3_metrics` | twin RMSE node, jitter from bags, command-to-motion lag, SQLite experiment DB |
| `kr3_tools` | C++ CLIs: `fk_validate`, `kuka_cli`, `kuka_net_check` |
| `kr3_learning` | placeholder for the HPC learning track (P5+, MuJoCo C API + LibTorch) |

## Runtime graph (teleop + shadow twin)

```mermaid
flowchart TB
    vg[virtual_gripper] -->|"/apply_planning_scene"| mg[move_group]
    vg -->|"finger /joint_states"| js
    sup[cell_supervisor] -->|switch_controller| cm[controller_manager<br/>+ hardware plugin]
    mg -->|FollowJointTrajectory| cm
    servo[servo_node] -->|"/forward_position_controller/commands"| cm
    cm --> js[/joint_states/]
    js --> rsp[robot_state_publisher] --> tf[/tf/]
    js --> sup
    js --> tm[twin_metrics]
    real[/real/joint_states/] --> tm
    sup --> st[/cell/status/]
    st --> app["pick_place / HMI"]
```

## Cell supervisor

```mermaid
stateDiagram-v2
    [*] --> OFFLINE
    OFFLINE --> SIM_ONLY: no KLI link (real mode)
    OFFLINE --> LINK_OK: ping OK / simulated link
    LINK_OK --> SHADOW: joint states flowing
    SHADOW --> ARMED: operator request (sim: auto-arm once)
    ARMED --> MOVING: motion detected
    MOVING --> ARMED: settled
    MOVING --> SHADOW: operator disarms (stop)
    MOVING --> FAULT: watchdog / link lost
    ARMED --> FAULT: watchdog / link lost
    ARMED --> SHADOW: operator disarms
    FAULT --> SHADOW: acknowledged (fresh states required)
    SHADOW --> LINK_OK: driver deactivated
    SIM_ONLY --> OFFLINE
```

Enforcement: the gated controller (`joint_trajectory_controller`, or
`forward_position_controller` with `teleop:=true`) is spawned **inactive** and only the
supervisor activates it, so in any other mode MoveIt/Servo commands cannot reach the arm.
Auto-arm exists only in simulation, fires once, and is refused for `mode:=real`.

## Safety layers (defence in depth)

| Layer | Owner | Here |
|---|---|---|
| 1 KR C4 safety controller, e-stop, enabling switch, T1 250 mm/s | KUKA - never bypassed | - |
| 2 KUKA software limits, RSI correction limits in .rsix | KUKA config | `krc_files/` (versioned) |
| 3 ros2_control limits, command clamping | ours | URDF limits = datasheet (tested) |
| 4 supervisor modes, watchdog, speed scaling, operator confirmation | ours | `kr3_supervisor`, launch policy (real: max_speed <= 0.25) |
| 5 planning scene, Pilz Cartesian limits | ours | `kr3_cell`, `pilz_cartesian_limits.yaml` |
| 6 process: training gates, two-person rule, checklists | lab | `docs/templates/safety_sop.md` |
