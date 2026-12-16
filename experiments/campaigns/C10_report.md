# C10 report - envelope stage 3 dress rehearsal at L2 (S5-S8)

Date 2026-12-16, commit b923852 (sil-twin-l1). 13 runs, all valid. Run dirs /data/kr3/runs/sil/2026-12-16/E10*.

## Setup = the stage-3 cell (docs/envelope_stage3.md)
RSI starts at CELL_CENTER {-20,-52,95,-9,47,-15}; simulated controller AXISCORR +-60 deg, AXISCORRMON 61,
Timeout 10 cycles; driver clamp 60 deg; twin 6 cycles + 3 ms (C08, confirmed by C09); 25 % speed;
`KR3_RT=1`. Same seeds and parameters as C04.

## Applications (S5)

| Run | Result | Late RSI replies (max in a row) |
|---|---|---|
| E1001 pick-and-place, 50 trials seed 401 | 50/50 (100 %), mean cycle 12.6 s | 1 (1) |
| E1002 palletizing 2x2x2 | 100 % | 2 |
| E1003 conveyor, 8 parts | 100 % | 2 |
| E1004 welding, 3 seams | all OK, deviation max 0.005 mm | 0 |
| E1005 dispensing | OK | 0 |

No AXISCORRMON stop, no RSI timeout (stop_reason "signal" = normal end in every run). Every application
works from CELL_CENTER inside +-60 deg, as S1 predicted (all apps need <= 43 deg from CELL_CENTER).
Path deviation equals C04 L2 because it is measured against the path geometry; a pure 31 ms dead time
delays the path, it does not bend it.

## Faults at 0.5 rad/s with return to start (S6, F3 rehearsal)

| Run | Stops / faults | Time | Distance | Max excursion | Late |
|---|---|---|---|---|---|
| E1011 disarm A1 | 5/5 stopped | 0.050-0.052 s | 0.93-1.00 deg | 12.2 deg | 0 |
| E1012 watchdog A1 | 5/5 FAULT | 0.509-0.511 s detect | 15.4 deg (trajectory continues) | 26.7 deg | 0 |
| E1013 disarm A2 | 5/5 stopped | 0.050-0.052 s | 0.94-1.00 deg | 12.2 deg | 0 |
| E1014 watchdog A2 | 5/5 FAULT | 0.512-0.521 s detect | 15.4-15.6 deg | 26.8 deg | 0 |

Return to start holds the excursion at one move (12 deg disarm, 27 deg watchdog) instead of walking
off as on 2026-11-09. Watchdog travel is the rest of the commanded trajectory: silencing the broadcaster
does not stop the controller, the supervisor's FAULT is what is measured (as C04).

## Driver clamp
E1021: a 64 deg A5 command (47 -> 111) stops at 107.0 deg = start + 60 (end error 4.00 deg, rc 2 as
expected); RSI keeps running, 0 late. The controller never sees a correction beyond AXISCORR.

## Loop timing (S7, P3 / gate E pre-check)
E1050, 10 min: joint_states period mean 4.000 ms, p50 3.995, **p99 4.357 ms (0.36 ms jitter)**, max 4.942,
0 periods > 6 ms. Simulator: 150 461 cycles, 0 late or missing, reply latency p99 0.22 ms, max 2.21 ms.
Met (< 1 ms). C04 E550: p99 4.258 ms, so the twin settings cost ~0.1 ms at p99.

## Can sysid separate dead time and lag? (S8)
Plant with a known split: 12 ms dead time (2 cycles + 4 ms cycle) and 12 ms lag.

| Run | A1 D/T ms | A2 D/T | A3 D/T | best RMSE vs delay-only / lag-only |
|---|---|---|---|---|
| E1061 smooth H01 | 11 / 14 | 11 / 14 | 11 / 14 | 0.0008 vs 0.0011 / 0.0021 deg |
| E1062 H05 velocity steps | 11 / 14 | **12 / 12** | **12 / 12** | 0.0010 vs 0.0018 / 0.0029 deg |

The hypothesis for E1061 ("split ambiguous") is **refuted**: the smooth profile already resolves the split
within 2-3 ms; H05's sharper accelerations recover it exactly on A2/A3 and widen the gap to the
single-mechanism fits. So C08's result for the real arm (31 ms dead time, ~0 lag) is a real property of the
KR C4, not an artefact of the profile. H05 stays the preferred sysid profile on the arm.

## Verdict
Stage 3 (kr3_rsi60, +-60 from CELL_CENTER) is rehearsed at L2 on the identified twin: all applications,
all faults, the clamp and the loop timing pass. Ready for deployment on the KR C4 (lab day: T1 first,
gates B/E/F3, docs/envelope_stage3.md).
