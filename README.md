# KR3 sim-to-real

**A simulation-first ROS 2 cell for the KUKA KR 3 R540 industrial arm and its KR C4 controller.
One code base, one launch argument, four levels of reality: a mock arm, Gazebo physics, a
simulator of KUKA's real-time RSI protocol and the real controller. Every claim in this README
has a committed measurement behind it.**

[![CI](https://github.com/Samarth030312/kr3-sim-to-real/actions/workflows/ci.yml/badge.svg)](https://github.com/Samarth030312/kr3-sim-to-real/actions/workflows/ci.yml)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E)
![Code](https://img.shields.io/badge/code-C%2B%2B17%20%7C%20C11-blue)
![Gazebo](https://img.shields.io/badge/Gazebo-Fortress-orange)
![Tests](https://img.shields.io/badge/tests-228%20passing-brightgreen)
![License](https://img.shields.io/badge/license-Apache--2.0-green)

<p align="center">
  <img src="docs/media/l1_conveyor.gif" width="900"
       alt="Gazebo (left) and RViz (right) side by side: the arm takes parts off a conveyor belt and stacks them 2x2x2 on a pallet while RViz shows the safety supervisor's mode MOVING.">
  <br><sub>Gazebo physics (left) and RViz (right): parts from a conveyor onto a 2x2x2 pallet.
  The same application, unchanged, drives the real KR C4.</sub>
</p>

> `ros2 launch kr3_bringup cell.launch.xml mode:=mock | gz | rsisim | real`
> The application code never knows whether it is talking to a simulator or to steel.

## Results at a glance

| | |
|---|---|
| **Robot model vs the real controller** | 20 poses over the whole base-axis range: **0.009 mm, 0.008°** (gate: 1 mm, 0.1°) |
| **Moves driven over RSI on the real arm** | ~760, in T1 and in automatic mode, every one within **0.0021°** of its target |
| **Real-time link** | ~830 000 RSI packets at 4 ms, **none missed** |
| **Digital twin vs the real arm** | **0.0008-0.0071° RMS** on sessions it was not fitted to (15-35x closer than before calibration) |
| **Fault stops on the real arm** | operator disarm 34 ms (0.05 rad/s) / 56 ms (0.2 rad/s); silent software caught in 0.10-0.12 s |
| **Simulation campaigns** | C01-C08: every application and fault at three simulated levels, all runs on recorded commits |
| **Tests** | 228 (unit, model, end-to-end launch tests at L0/L1/L2), sanitizers, static analysis |

## What we found

**1. Simulation caught the bug that would have stopped the first real session.**
The night before the robot was first connected, a rehearsal at the protocol level (L2) showed reply
latencies of up to 3.4 ms on a 4 ms cycle. Cause: the 1 kHz control loop had silently run on a
fixed 250 Hz grid, because a launch parameter never applied (a wildcard lost against a
node-specific value). On one PC the phase never moves; a real controller's crystal drifts. With a
clock only 50 ppm fast, the real-time link failed after **30 s**. Fixed and proven in simulation
before the arm was touched; on the real link: 0 missed packets in 830 000
([C06](experiments/campaigns/C06_report.md)).

**2. The real arm is a 31 ms dead time, and the twin now knows it.**
Fitting the recorded commands and positions directly (`sysid_from_bag`) shows that the KR C4 follows
every RSI command ~31 ms late: the same on all six axes (A1 carries the arm, A6 only the flange),
at every speed from 0.05 to 0.4 rad/s, with small and large moves and changing gravity loads. It is
the controller's RSI pipeline, not the drives. A pure dead time explains the real motion to
0.0006-0.0047° RMS. With it, the simulated twin tracks like the real arm
([C08](experiments/campaigns/C08_twin_identification.md)):

<p align="center">
  <img src="docs/figures/P4_tracking_twin_vs_real.svg" width="760" alt="Bar chart per axis: tracking error while moving is about 0.16 degrees for the real arm and the corrected twin, 0.02 degrees for the old twin.">
</p>

**3. The model is this robot.** The URDF's forward kinematics against the controller's own
position display on 20 poses (A1 -150° to +150°): every error at the display's resolution. The
display always showed the tip of a tool left active on the controller; the check converts it back
to the flange instead of trusting the setting ([figure](docs/figures/P1_fk_errors.svg),
[frames](docs/frames.md)).

**4. The physics level was measuring the simulator, not the robot.** Tracking error at L1 came
from a 40 ms servo lag hidden in Gazebo's position interface; an explicit servo model cut it
five-fold ([ADR-0007](docs/adr/0007-l1-servo-lag.md)). And physics time is not wall time:
conveyor cycles grew from 13 to 16 s per part until every application ran on simulated time; now
L0, L1 and L2 agree within 0.03 s per part ([C04](experiments/campaigns/C04_report.md)).

**5. Stops on steel are slower than in simulation, and now measured.** A disarm stops the
simulated arm in 6-13 ms; the real KR C4 needs 34 ms at 0.05 rad/s and 56 ms at 0.2 rad/s
(stop distance grows with speed squared: the controller's braking ramp)
([session report](experiments/sessions/2026-11-09_L3_first_session.md)).

## HPC and CUDA

The digital twin has two unknown constants: the KR C4's dead time and its first-order lag. They
are found, not guessed, by a grid search over (delay, lag) — every candidate pair is scored by the
tracking RMSE it produces against the recorded commands and positions, and the pair with the
smallest error is kept. The search is written as a CUDA kernel: one GPU thread evaluates one
(delay, lag) candidate, so the whole grid is swept in parallel, while a CPU reference computes the
same grid serially. The two agree to **2e-17** — the GPU result *is* the CPU result, not an
approximation of it — so the kernel is trusted for the large sweeps. These sweeps and the
simulation campaigns run in Apptainer containers under Slurm on a university HPC cluster; the same
recorded bags and git commits feed both the cluster runs and the desktop ones, so a result moves
between the two without changing.

## How it is built

```mermaid
flowchart LR
  subgraph apps["Applications (unchanged at every level)"]
    A1[pick-and-place] --- A2[palletizing] --- A3[conveyor] --- A4["welding / dispensing"] --- A5[teleop]
  end
  apps --> M["MoveIt 2 / Servo"]
  M --> J[joint trajectory controller]
  S[cell supervisor<br/>modes, watchdog, speed limit] -. gates .-> J
  J --> H{ros2_control<br/>hardware interface}
  H -->|"mode:=mock"| L0[L0 mock arm]
  H -->|"mode:=gz"| L1[L1 Gazebo physics]
  H -->|"mode:=rsisim"| L2[L2 RSI driver + KR C4 protocol simulator]
  H -->|"mode:=real"| L3[L3 RSI driver + real KR C4]
  R[(session bags + experiment DB<br/>commit, model and config hashes)] -.-> H
```

- **One driver for L2 and L3.** Our RSI protocol stack (C) and ros2_control driver (C++) talk to a
  C simulator of the KR C4's side at L2 and to the real controller at L3: the protocol, timing and
  every fault path are tested before the arm is connected.
- **A supervisor in front of every motion**: SIM_ONLY, LINK_OK, SHADOW (read-only), ARMED, MOVING,
  FAULT; a watchdog on stale joint states; a speed limit that real mode caps at 25 %.
- **Two envelopes on the real arm.** The driver clamps every correction around the RSI start, and
  the controller's own RSI objects clamp it again and stop RSI above a monitor limit
  ([`krc_files/`](krc_files/)). KUKA's safety controller, emergency stop, enabling switch and the
  cell's guard stay in charge.

## How we work

- **Fidelity ladder with gates.** L0 mock → L1 physics → L2 protocol → L3 real controller → L4 real
  gripper. A phase starts on the arm only after its simulation twin passed
  ([roadmap](docs/roadmap.md)). The next rung, L4 — a custom end-effector for the cell — is in
  progress in a separate repository, not yet public, and follows the same measured workflow.
- **No tick without evidence.** Every gate names the committed file that proves it.
- **Every run recorded**: MCAP bags and an SQLite experiment database tied by run id, with the git
  commit, URDF hash and controller-config hash; failed setups are flagged, not averaged.
- **Rehearse, then run.** Each real session was rehearsed at L2 with the controller's exact
  settings (C05, C07); each campaign states its hypothesis before it runs.
- **Reports with their data**: [campaigns](experiments/campaigns/), [sessions](experiments/sessions/),
  [figures](docs/figures/) (each with its CSV), [raw values](data/2026-11-09/).

## Try it (no robot needed)

```bash
git clone https://github.com/Samarth030312/kr3-sim-to-real.git && cd kr3-sim-to-real
docker build -f docker/Dockerfile --target dev -t kr3:dev .          # L0 and L2
docker build -f docker/Dockerfile --target dev-gz -t kr3:dev-gz .    # + Gazebo for L1
scripts/in_docker.sh "colcon build"                                  # builds into ~/.cache/kr3_ws
scripts/sim.sh launch kr3_apps conveyor.launch.xml mode:=gz rviz:=true rviz_config:=view app_delay:=20
```

Other levels: `mode:=mock` (fast), `mode:=rsisim` (our RSI driver against the controller
simulator; add `rsi_delay_cycles:=6 rsi_lag_ms:=3` for the calibrated twin). Tests:
`scripts/test_all.sh` (`KR3_IMAGE=kr3:dev-gz` adds the Gazebo tests). Native build: Ubuntu 22.04,
ROS 2 Humble, `rosdep install --from-paths . --ignore-src -y && colcon build`.

<p align="center">
  <img src="docs/media/l1_welding.gif" width="290" alt="Welding at L1: the torch follows two straight seams and an arc on the plate.">
  <img src="docs/media/l1_watchdog_fault.gif" width="290" alt="Silent driver at L1: the label goes ARMED, MOVING, FAULT and the arm stops.">
  <img src="docs/media/l2_palletizing.gif" width="290" alt="Palletizing at L2 over the RSI protocol simulator: eight blocks stacked 2x2x2.">
  <br><sub>Welding at L1 (seam deviation RMS <= 0.002 mm); a silent driver at L1 (FAULT, the arm
  stops without drift); palletizing at L2 over the RSI protocol (8/8).</sub>
</p>

## Data

A sample of the real-arm recordings is attached to the [release](https://github.com/Samarth030312/kr3-sim-to-real/releases):
two real sessions and the calibrated twin running the same commands, as ROS 2 bags (MCAP, 33 MB).
Reproduce the twin identification from them, or open them in Foxglove with
[`docs/foxglove/kr3_cell_layout.json`](docs/foxglove/kr3_cell_layout.json). Every value in the
reports is in [`data/2026-11-09/`](data/2026-11-09/). Large simulation sweeps run on an HPC
cluster with Apptainer and Slurm ([`hpc/`](hpc/)).

## Repository

| Path | What |
|---|---|
| `kr3_description`, `kr3_moveit_config` | URDF/xacro (real meshes), MoveIt 2 configuration |
| `kr3_rsi` | RSI protocol stack (C), ros2_control driver (C++), KR C4 protocol simulator (C) |
| `kr3_supervisor` | the cell supervisor: modes, motion gate, watchdog |
| `kr3_apps`, `kr3_pick_place`, `kr3_gripper_sim`, `kr3_gz` | applications, virtual gripper, Gazebo bridge |
| `kr3_metrics`, `kr3_tools` | recorder, experiment DB, figures, `sysid_from_bag`, `fk_validate`, `fault_inject`, `pose_sweep` |
| `krc_files/` | the controller side: RSI contexts and KRL programs (based on ROS-Industrial's, BSD) |
| `experiments/`, `data/`, `docs/` | campaigns and sessions, measured values, runbooks, ADRs, figures |

## Safety and scope

An engineering and research platform, not a safety-certified system. On the real arm it runs only
with KUKA's safety controller, emergency stop and enabling switch active, in T1 or in automatic
mode behind a working cell guard, inside the RSI envelope enforced by both the PC and the
controller. Nothing here bypasses or replaces them.

## Credits

Built by **Samarth Bankar** at the robotics lab of Ahmedabad University. The KR C4 RSI context
and KRL program are based on [ROS-Industrial `kuka_experimental`](https://github.com/ros-industrial/kuka_experimental)
(BSD, NTNU); the KR 3 R540 meshes come from ROS-Industrial (BSD, see
`kr3_description/meshes/kr3r540/NOTICE`). KUKA, KR C4 and KR 3 AGILUS are trademarks of KUKA AG;
this project is not affiliated with or endorsed by KUKA. Code: Apache-2.0
([LICENSE](LICENSE)). To cite: [`CITATION.cff`](CITATION.cff).
