# C02 - repeatability: results (2026-11-08 04:20 - 07:08)

Every application three times on L0 (mock), L1 (Gazebo physics) and L2 (RSI protocol
simulator): pick-and-place over three new seeds (301-303, 50 randomized trials each), the
deterministic jobs (palletizing, conveyor, welding, dispensing) repeated with identical
parameters. 25 % speed, 6-CPU cap. Code: `3156176` on every run, i.e. **before** the L1 servo
model (PR #7) and the rest handshake: L1 runs here have Gazebo's default 40 ms servo lag.
Statistics: `kr3_lab stats` (`/data/kr3/reports/C02_stats.md`), lag fits: `tracking_from_bag`.

## Verdict

**45 of 45 runs valid, every application succeeded on every repeat and level**: 450 randomized
picks (150 per level), 72 pallet blocks, 72 conveyor parts, 27 weld seams, 9 glue beads.

## Results (mean +- sample standard deviation over 3 repeats)

| Application | Metric | L0 mock | L1 Gazebo | L2 RSI |
|---|---|---|---|---|
| pick, 3 x 50 trials | success | 150/150 | 150/150 | 150/150 |
| | cycle [s] | 12.76 +- 0.03 | 13.62 +- 0.60 | 12.73 +- 0.02 |
| | A1 tracking RMS [deg] | 0.061 | 0.606 +- 0.012 | 0.061 |
| palletizing 2x2x2 | success | 3/3 runs, 24/24 blocks | 24/24 | 24/24 |
| | cycle [s] | 12.78 +- 0.02 | 13.86 +- 0.35 | 12.80 +- 0.03 |
| | place xy error max [mm] | 0.00004 | 0.00008 | 0.001 |
| conveyor, 8 parts | success | 24/24 | 24/24 | 24/24 |
| | cycle [s] | 12.57 +- 0.02 | 14.22 +- 0.30 | 12.58 +- 0.02 |
| | place xy error max [mm] | 0.00004 | **0.67 +- 1.15 (one 2.0 mm)** | 0.0007 |
| welding, 3 seams | path deviation RMS [mm] | 0.0004-0.0021 | 0.011-0.031 | 0.0006-0.0020 |
| | path deviation max [mm] | 0.014 +- 0.008 | 0.48 +- 0.19 | 0.016 +- 0.009 |
| dispensing, 1 bead | path deviation RMS [mm] | 0.0039 | 0.038 (0.034-0.040) | 0.0039 |

## Findings

1. **Determinism.** L0 and L2 repeat to the micrometre. At L1 the joint tracking of repeated
   jobs is identical to 3-4 decimals (A1 RMS 0.6569-0.6571 deg in palletizing): the physics is
   deterministic. The L1 run-to-run spread of cycle times (sd 0.3-0.6 s) comes from ROS and
   simulation scheduling, not from the model.
2. **L1 servo lag in every run.** `tracking_from_bag` on all 15 L1 recordings: tau 39.5-39.85 ms,
   r^2 0.99-0.997, the identical 1.59 deg peak (ADR-0007). Fixed after this campaign by the
   explicit L1 servo model (PR #7, tau 8 ms prior).
3. **Conveyor L1, repeat 3, part 7: placed 2.0 mm off.** After the belt stopped the part slid
   2 mm; the app read the planning scene before the scene bridge had measured and written the
   rest pose, and the rigid virtual grasp kept the offset. Fixed by the rest handshake (the app
   waits for the bridge's measured "at rest", PR #10); a development run picked a part that had
   slid to y = -0.082 exactly there.
4. **Path deviation maxima are sampling-sensitive.** With identical joint tracking, the L1 weld
   maximum ranges 0.30-0.68 mm over repeats and the RMS 0.011-0.031 mm: the TCP is sampled by a
   timer, so the extreme depends on where the samples fall. Compare levels by RMS; maxima are
   reported as the sampled extreme.
5. **One recorder drop counted as a timing gap.** E310 L1 s301 shows a 72 ms gap in the
   joint_states header stamps together with a 94 ms arrival gap while the host was building;
   the recorder subscribed best-effort with a depth-5 queue, so it lost messages under load.
   Fixed (reliable, depth 200, PR #10) so the stamp metric reflects the driver, not the recorder.
6. **Driver timing otherwise exact:** joint_states stamp period 4.000 ms on every level; at L1
   the stamp period never exceeded 4 ms in 14 of 15 runs.

## What this means for the next levels

- The simulated cell is repeatable; differences between levels are model differences, not noise.
  That is the precondition for using L1 as the twin of the real arm (P4).
- L1 numbers in C01/C02 carry the 40 ms simulator lag; L1 results from PR #7 on use the explicit
  servo model and are the ones to compare with the arm.
