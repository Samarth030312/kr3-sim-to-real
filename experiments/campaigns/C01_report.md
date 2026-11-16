# C01 - SIL baseline: results (2026-11-07 22:01 - 2026-11-08 00:34)

Every application at L0 (mock hardware), L1 (Gazebo Fortress physics, headless) and L2 (our RSI
driver against the C KR C4 RSI simulator over UDP), same seeds and parameters on every level,
25 % of the supervisor speed limit. Code: `f922611` (clean tree, every run). Runner:
`scripts/experiment.sh`; data: `/data/kr3/runs/sil/2026-11-0{7,8}/`, daily reports
`/data/kr3/reports/2026-11-0{7,8}_experiments.md` (generated from the experiment DBs).

## Verdict

| Gate | Criterion | Result |
|---|---|---|
| P2 | same launch at L0/L1/L2, only `mode` changes | **pass**: 15 of 15 experiments valid on all three levels with identical commands (E221 after its re-run) |
| P5 (simulation) | >= 95 % of 200 randomized picks at L1 | **pass: 200/200 (100 %)**, mean cycle 13.5 s |

The three invalid runs are the conveyor experiment on every level, a campaign configuration
error (10 parts requested for an 8-slot output pallet); `conveyor_pick` stopped before moving and
the runner correctly marked the runs invalid. Fixed (pattern size as launch arguments, checked at
start, 8 parts) and re-run on 2026-11-08 04:02-04:11 (commit 2d2677c): 8/8 parts on every level.

## Results

| Experiment | L0 mock | L1 Gazebo | L2 RSI |
|---|---|---|---|
| E210 pick-and-place, 200 trials | 200/200, 12.8 s | **200/200, 13.5 s** (max 25.4 s) | 200/200, 12.8 s |
| E220 palletizing 2x2x2 | 8/8, place error < 0.001 mm | 8/8, z error 0.001 mm (measured rest poses) | 8/8, < 0.001 mm |
| E221 conveyor, 8 parts (re-run) | 8/8, 12.6 s, place error < 0.001 mm | 8/8, **16.4 s**, place error 0.001 mm | 8/8, 12.6 s, place error < 0.001 mm |
| E230 welding, 3 seams | 3/3, max dev 0.013 mm | 3/3, max dev **0.37 mm** | 3/3, max dev 0.020 mm |
| E231 dispensing, 1 bead | 1/1, max dev 0.025 mm | 1/1, max dev **0.12 mm** | 1/1, max dev 0.008 mm |

Joint tracking error (reference - feedback) while moving, RMS / max [deg], pick-and-place:

| Axis | L0 | L1 | L2 |
|---|---|---|---|
| A1 | 0.061 / 0.17 | **0.611 / 1.59** | 0.061 / 0.24 |
| A2 | 0.068 / 0.17 | **0.679 / 1.59** | 0.068 / 0.19 |
| A3 | 0.032 / 0.17 | **0.321 / 1.59** | 0.032 / 0.16 |

## Interpretation

- **L0 and L2 track identically** (RMS equal to 0.0001 deg). The RSI simulator answers with the
  commanded position, so L2 proves the protocol, the 4 ms loop and the fault handling, not
  dynamics. The residual 0.06 deg is the controller's one-cycle interpolation lag.
- **L1's 10x tracking error is a simulator servo lag, not arm dynamics** (ADR-0007, measured
  after this report was first written): 99.5 % of it is a 40 ms first-order lag of Gazebo's
  position interface (default gain, not configurable in gz_ros2_control 0.7.21); dynamics
  explain < 1 % at 25 % speed. It shows up as 0.37 mm on the weld seams and 0.12 mm on the glue
  bead; every application still met its tolerance. The real arm's lag is identified in P4 with
  the same tool and L1 corrected to it (target: within 0.2 deg RMS of the arm).
- **Physical stacking works**: 8 blocks stacked under gravity at L1, placement error below 0.01 mm;
  the rest poses measured in Gazebo are written back to the planner.

## Data quality notes (what not to read into these numbers)

- **`joint_states_period_*` in the pick/palletizing runs is wrong**: the gripper publishes its
  finger joints on `/joint_states` as well, and the recorder timed both publishers together (3.3 ms
  "period", inflated late counts; welding/dispensing without gripper show the true 4.0 ms).
  Fixed in the recorder (arm messages only, plus a header-stamp period); C01 timing figures are
  not used for any gate.
- Two arrival gaps (L0 pick 568 ms, L2 pick 124 ms) coincide with heavy host work during the
  campaign (bag conversion, repository maintenance); the runs' results are unaffected. The new
  stamp-based period separates host load from driver timing in future runs.
- Session bags and application results were two DB runs per experiment; from the next campaign
  they share one run (`/cell/session`).
- Resolved: the identical 1.59 deg L1 maximum on A1, A2 and A3 is the 40 ms servo lag at the
  common velocity cap of these 25 % runs (0.69 rad/s x 40 ms); `tracking_from_bag` fits it with
  r^2 0.995. An attempt to stiffen the servo (E212, gain 0.5) had no effect because the plugin
  ignores the setting (ADR-0007).

## Host

Lenovo Legion Y540, 6 cores / 12 threads, 24 GB, GTX 1650 (idle: headless physics is CPU).
CPU package 78-86 C during L1 (limit 100 C), 49 C at the end; at most 5 GB RAM in use.
Temperatures and load logged every 30 s (`/data/kr3/logs/host_monitor_2026-11-07.csv`).
