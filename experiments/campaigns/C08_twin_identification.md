# C08 - Twin identification from the real arm (P4): results (2026-11-09)

The L2 twin (RSI simulator) is set from the real KR C4's own recordings, and checked against
real sessions that were not used for the fit. Data: the four AUT sessions of 2026-11-09
(`experiments/sessions/2026-11-09_L3_first_session.md`), each a session bag with
`/joint_trajectory_controller/controller_state` at 100 Hz (commanded = reference, measured =
feedback). Tool: `ros2 run kr3_metrics sysid_from_bag <bag> [--eval D T]` (`kr3_metrics/sysid.hpp`,
unit-tested: recovers a known delay and lag from synthetic data).

## Verdict

**The real arm follows every command with a ~31 ms dead time and almost no smoothing.** A twin
with that dead time reproduces the measured motion within **0.0008-0.0071 deg RMS** on every axis
and every session, including two held-out sessions: **15-35 times closer** than the old twin, and
about 30 times inside the P4 gate (< 0.2 deg RMS on held-out runs). Setting:
`rsi_delay_cycles:=6 rsi_lag_ms:=3` (the simulator's own 4 ms cycle + 24 ms + 3 ms lag).

## 1. Identification: model y(t) = Lag_T[ r(t - D) ]

Grid D = 0-60 ms (1 ms) x T = 0-40 ms (2 ms), best pure delay, best pure lag, best combination,
RMSE over all samples of all armed blocks.

| Data | Axis | No model | Pure dead time | Pure lag | Best D + T |
|---|---|---|---|---|---|
| Session 1, H01 single axis +-4 deg (23 687 samples) | A1 | 0.0308 | **30 ms: 0.0013** | 31 ms: 0.0027 | 19 + 12 ms: 0.0013 |
| | A2 | 0.0316 | **31 ms: 0.0010** | 31 ms: 0.0028 | 31 + 0 |
| | A3 | 0.0317 | **31 ms: 0.0006** | 31 ms: 0.0027 | 31 + 0 |
| | A4 | 0.0322 | **31 ms: 0.0011** | 32 ms: 0.0032 | 30 + 2 |
| | A5 | 0.0323 | **31 ms: 0.0017** | 32 ms: 0.0038 | 30 + 2 |
| | A6 | 0.0324 | **32 ms: 0.0017** | 32 ms: 0.0039 | 30 + 2 |
| Session 4, H04 multi-axis +-18 deg (63 528 samples) | A1 | 0.1466 | **30 ms: 0.0043** | 31 ms: 0.0047 | 17 + 14 ms: 0.0039 |
| | A2 | 0.1634 | **31 ms: 0.0028** | 31 ms: 0.0048 | 31 + 0 |
| | A3 | 0.1620 | **31 ms: 0.0022** | 32 ms: 0.0042 | 31 + 0 |
| | A4 | 0.1633 | **31 ms: 0.0032** | 32 ms: 0.0048 | 24 + 8 |
| | A5 | 0.1573 | **31 ms: 0.0047** | 32 ms: 0.0060 | 26 + 6 |
| | A6 | 0.1554 | **31 ms: 0.0044** | 32 ms: 0.0060 | 28 + 4 |
| L2 twin before (calibration of the tool) | all | 0.0038-0.0039 | **4 ms: 0.0002-0.0004** | 4 ms | 2-4 + 0-2 |

(all RMSE in deg)

- A dead time explains the real motion 20-70 times better than no model and 1.1-3 times better
  than a lag of the same size, on every axis and both sessions. The tool finds the simulator's
  known 4 ms cycle exactly.
- A1 and A4-A6 also allow a small lag (2-14 ms) with a shorter delay at the same RMSE: **the
  split between dead time and lag is weakly identifiable from these smooth profiles** (on a slowly
  varying signal a lag T looks like a dead time T; the unit test needs velocity steps to separate
  them). The total, 30-32 ms, is firm. To pin the split: a run with sharp velocity steps (H05).
- Neither the axis (A1 carries the arm, A6 only the flange) nor the load (H04: large gravity
  changes on A2/A3) moves the total by more than ~1 ms: it is the controller's RSI pipeline, not
  the drives.

## 2. Twin vs real arm, same commands (`--eval`)

Worst axis per session, RMSE [deg] (`docs/figures/P4_twin_rmse_sessions.svg`):

| Real session | Old twin (4 ms) | 32 ms dead time | **28 ms + 3 ms lag** |
|---|---|---|---|
| 1 H01 single axis +-4 deg | 0.0283 | 0.0023 | **0.0020** |
| 2 H01 x2 + H02 0.3-0.4 rad/s (held out) | 0.0341 | 0.0023 | **0.0021** |
| 3 H03 multi-axis +-4 deg (held out) | 0.1085 | 0.0078 | **0.0071** |
| 4 H04 multi-axis +-18 deg | 0.1424 | 0.0087 | **0.0059** |

## 3. The corrected twin in simulation

H01 at L2 with `rsi_delay_cycles:=6 rsi_lag_ms:=3` (`/data/kr3/scratch/2026-11-09/2026-11-09-154457-*`),
same script as on the arm (`docs/figures/P4_tracking_twin_vs_real.svg`):

| | Real arm, session 1 | Corrected twin | Old twin |
|---|---|---|---|
| identified dead time | 30-32 ms | 31 ms (all axes) | 4 ms |
| velocity lag tau (`tracking_from_bag`) | 29.8-31.4 ms | 30.8 ms | 4.0 ms |
| tracking error RMS / max, 0.05-0.2 rad/s | 0.161-0.168 / 0.359-0.367 deg | 0.165 / 0.357 deg | 0.021 / 0.049 deg |
| end error | <= 0.0008 deg | 0.0000 deg | 0.0000 deg |

## Limits and next steps

- L2 twin only. L1 (Gazebo) uses its own 8 ms servo model (ADR-0007); the same dead time goes
  there next (P4 gate asks for the corrected L1 sim).
- The ~1 ms rise from A1 to A6 and the small end errors (<= 0.002 deg settling) are not modelled.
- The dead-time / lag split needs sharp excitation (H05: velocity steps, chirp) before it is
  treated as physics rather than as a fit.
- HPC: not needed for this identification (seconds on the cell PC). The prepared twin sweep
  (`hpc/make_twin_sweep.sh`) is now a confirmation, not a search; HPC is for the large randomized
  campaigns with the corrected twin and for L1 physics sweeps.
