# C11 report - the stage-3 lab day rehearsed block for block at L2

Date 2026-12-16, branch lab-prep (9134bd9 -> 32f2192 after the fixes below). Runs in
/data/kr3/runs/sil/2026-12-16/L3S3_<block>_C11_<tag>/ (session bag, reports, launch log).

## What was rehearsed
`experiments/hil/L3_stage3.sh <block>` with `KR3_L3_MODE=rsisim`: the exact commands of the lab day
(docs/runbooks/l3_stage3_session.md), on the identified twin (6 cycles + 3 ms), RSI start at
CELL_CENTER, simulated AXISCORR 60 / AXISCORRMON 61, driver clamp 60 deg, 25 % speed.

## Result: every block passes (after four fixes found by this rehearsal)

| Block | Result | Duration at L2 | Late RSI replies (max in a row) |
|---|---|---|---|
| context | A1 3.999 deg x2, A5 24.998 deg x2, end error 0.0000 deg | 37 s | - |
| h01 | 18/18 blocks, end error 0.0000 deg | 6.0 min | - |
| h05 | 12/12 velocity-step blocks | 3.5 min | - |
| h03 (15/30/30 deg) | 303/303 moves PASS | 17.5 min | 0 |
| h03s (2 x 15 deg) | 202/202 moves PASS | 7.8 min | - |
| f3 | disarm 10/10 (0.049-0.052 s), watchdog 10/10 FAULT (0.504-0.517 s), A1 + A2 | 3.3 min | - |
| jitter | 10 min in SHADOW | 10.2 min | - |
| pick (20) | 20/20 | 4.6 min | 1 (1) |
| pallet | 100 % | 2.1 min | 2 (2) |
| conveyor | 100 % | 2.5 min | 4 (4) |
| weld | 3 seams OK (max 0.098 mm, seam 3) | 1.0 min | 0 |
| dispense | OK | 0.8 min | 1 (1) |

## Found and fixed before the lab (each would have cost lab time or given a false pass)
1. **sim.sh stop returned before Docker had removed the container**: the next block's launch
   failed with "name already in use" (pick, pallet, conveyor, dispense in the first run). Stop now
   waits until the name is free.
2. **Applications died at start**: `ready_timeout_s:=360` reached the nodes as an integer; the
   parameter is a double. Passed as `360.0`.
3. **A dead application counted as a pass**: the check matched "process has finished cleanly" of the
   controller spawners. An app now passes only on its own node's clean exit and its own results
   (100 % / every seam OK, at least one).
4. **The pick check failed a 20/20 run**: `sim.sh run` hands its words to a shell in the container,
   the quoted pattern lost its quotes. Pattern without quotes or spaces.
Also: no launch log was written for sessions with `KR3_EXPERIMENT` set (now always, in the block's
folder); bags of the first run were filed into their block folders by start time;
`pose_sweep` refuses amplitudes above 30 deg, so H03's third block is 30 deg at 0.4 rad/s (was 40).

## Clearance (cell_clearance, HO1 tool 36.7/0.2/32.4 mm, r 40 mm, margin 50 mm)
Against a table top at the base level (z = 0, `data/2026-12-16/C11_clearance_table_at_base_corners.csv`,
the simulated cell's assumption), every block's closest approach:

| Block | Closest | Verdict |
|---|---|---|
| h03 (30 deg) | 34.7 mm (table, tool) | **FAIL**: run h03s instead if the real table is at base level |
| h03s | 112.6 mm | PASS |
| f3 | 65.3 mm | PASS |
| pick | 66.3 mm | PASS |
| pallet | 69.3 mm | PASS |
| conveyor | 76.3 mm | PASS |
| weld / dispense | 149.0 / 155.3 mm | PASS |
| h01 / h05 / context / jitter | 207.7 / 207.7 / 231.0 / 235.1 mm | PASS |

The real cell is measured in the lab (runbook step 2) and the same check decides.

## Watch items for the arm
- Late replies come only with MoveIt + app nodes running (0-4 in a row; the controller's Timeout is
  10). The simulator runs in the same loaded container, so part may be its own scheduling; on the arm
  the KR C4 sender is hard real time. Keep the PC idle during app runs, read `RSI stats` after each.
- move_group segfaults in its destructor at every stop (known MoveIt Humble shutdown crash, after the
  run; no effect on motion). Not a stop criterion.
- The KRL PTP HOME -> CELL_CENTER is in no bag: first Start in T1 at 10 %, watched (runbook step 3).

## Verdict
The lab day is rehearsed: every block runs with the exact commands, every pass criterion is checked
by the script, and a clearance check against the measured cell decides per block before it runs.
