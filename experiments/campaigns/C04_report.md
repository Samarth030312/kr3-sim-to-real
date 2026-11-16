# C04 - SIL verification: results (2026-11-08 13:21 - 14:43)

Every application and both injected faults on L0 (mock), L1 (Gazebo physics) and L2 (RSI
protocol simulator) on one commit, after the review of 2026-11-08 (PR #24): L1 world file with
explicit physics, L1 on simulated time, scene-bridge rest handshake hardened, data-quality fixes.
Code: `e6e353f` on every run. 25 % speed; faults with A1 at 0.5 rad/s, 5 repeats each.
Script: `experiments/campaigns/C04_sil_verification.sh`; figures and tables:
`experiments/campaigns/C04_figures.sh` -> `docs/figures/C04_*`.

## Verdict

**23 of 23 runs valid.** 150 randomized picks (seed 401) and E213's 50 (seed 210) all succeed,
every pallet block, conveyor part, weld seam and glue bead within tolerance on every level, and
every injected fault ends in a stop without drift. The loop-timing pre-check for the P3 gate
passes on this PC. Two L1 defects found by the campaign itself are fixed in PR #26 (below).

## Results

| Application | Metric | L0 mock | L1 Gazebo | L2 RSI |
|---|---|---|---|---|
| pick-and-place, 50 trials (E510) | success | 50/50 | 50/50 | 50/50 |
| | cycle mean [s] | 12.61 | 12.60 | 12.62 |
| | A1 tracking RMS / max while moving [deg] | 0.059 / 0.173 | 0.119 / 0.320 | 0.059 / 0.175 |
| palletizing 2x2x2 (E520) | blocks / cycle mean [s] | 8/8 / 12.77 | 8/8 / 12.72 | 8/8 / 12.76 |
| | place error max xy / z [mm] | 0.00004 / 0.000002 | 0.00006 / 0.0009 | 0.0010 / 0.0006 |
| conveyor, 8 parts (E521) | parts / cycle mean [s] / rest timeouts | 8/8 / 12.51 / 0 | 8/8 / 12.45 / 0 | 8/8 / 12.51 / 0 |
| welding, 3 seams (E530) | path deviation RMS [mm] | 0.0004-0.0021 | 0.0010-0.0018 | 0.0006-0.0020 |
| dispensing, 1 bead (E531) | path deviation RMS [mm] | 0.0039 | 0.0040 | 0.0039 |
| disarm mid-motion (E540) | stop time mean / max [ms] | 10.2 / 12.4 | 6.0 / 8.0 | 11.5 / 12.5 |
| | stop distance mean / max [deg] | 0.18 / 0.24 | 0.06 / 0.12 | 0.21 / 0.24 |
| silent driver (E541) | detection mean / max [s] | 0.514 / 0.517 | 0.513 / 0.513 | 0.514 / 0.515 |
| | travel during detection mean / max [deg] | 14.9 / 15.0 | 14.9 / 14.9 | 14.9 / 14.9 |
| | drift after every stop | 0 | 0 | 0 |

**E213** (L1, the E212 command on the explicit servo model, ADR-0007): 50/50 picks, mean cycle
12.6 s. `tracking_from_bag`: tau 7.99 ms on every moving joint (r^2 0.999), against 39.8 ms in
E212 with Gazebo's default servo; A1 tracking RMS 0.949 -> 0.190 deg, max 1.592 -> 0.320 deg
(`docs/figures/C04_servo_lag.svg`).

**E550** (L2, 10 min, `KR3_RT=1`, stock PREEMPT_DYNAMIC kernel): joint_states header-stamp period
mean 4.000 ms, p99 4.258 ms (0.26 ms jitter), max 4.88 ms, no late period; arrival on the host
p99 4.295 ms, max 6.78 ms, one late period (> 6 ms) in 150 000.

## Findings

1. **L1 now tracks the other levels.** Conveyor cycle per part agrees within 0.03 s on L0, L1
   and L2 (`docs/figures/C04_conveyor_cycles.svg`); C02's L1 cycles grew from 10.7 to 16.1 s
   because the applications measured wall time while Gazebo's real-time factor fell with every
   part stacked on the pallet (#21, fixed in #24).
2. **The L1 servo model is what the data says.** Tracking error scales with the servo lag: L1 RMS
   is twice L0/L2's (8 ms lag against one 4 ms cycle), where C02 showed ten times (40 ms).
3. **Stops.** Disarm stops within 2-3 control cycles at L0/L2 and 1.5-2 at L1, where the joint
   velocity is set to zero within the URDF effort limits. The real KR C4 stops along its own ramp
   when corrections stop: the C03/C04 numbers are the simulated lower bound to compare with gate
   F3 of the L3 runbook. The watchdog detects a silent driver after its 0.5 s timeout plus one
   20 ms tick on every level; at the real-hardware setting (0.1 s) the travel would be about 3 deg.
4. **Measurement fixes confirmed in campaign data.** Speed at a disarm reads 0.500 rad/s on every
   L1 repeat (C03 logged 0.259 for the same motion, #23); timing metrics carry their unit (ms);
   free motions no longer report a distance-to-target as path error.
5. **Found by C04, fixed in PR #26.**
   - *Stale rest pose (#25).* E521 L1: the scene bridge blocked 3 s creating part_5's ghost
     model while the conveyor moved part_5 in MoveIt; afterwards it wrote part_5's spawn-spot
     rest pose over the conveyor's transport, and at the next belt start the conveyor dropped
     the part as "taken off". The cell still placed 8/8 (part_6..part_8 instead of part_5..7).
     Now a rest pose is written only after a scene snapshot newer than the rest. Verified: 3
     headless L1 conveyor runs + 1 recorded, 32 parts picked in belt order, two of the runs with
     the same ghost-creation timeout.
   - *Physical waits on the wall clock.* The 1.5 s part settle after a place, the conveyor settle
     and the torch dwells slept on the wall clock: at L1 the part got settle x RTF of simulated
     time (1.47 s at RTF 0.98 down to 1.13 s at 0.75 as the pallet filled). Now node clock.
6. **P3 pre-check.** The 4 ms loop holds p99 jitter < 1 ms on this PC without a real-time
   kernel. The gate itself is measured with `mode:=real` against the KR C4 (L3 runbook, gate E).

## Visual verification (2026-11-08)

Every application was also watched with the Gazebo GUI and RViz side by side
(`scripts/record_run.sh`, recordings in `/data/kr3/media/2026-11-08/`): conveyor L0/L1/L2,
palletizing L0/L1/L2, welding L0/L1/L2, dispensing L0/L1/L2, pick-and-place L1, disarm and
watchdog faults L1 with the supervisor mode label. Every one succeeded; excerpts in `docs/media/`.
