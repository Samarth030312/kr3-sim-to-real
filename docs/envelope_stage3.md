# Envelope stage 3: every application within the RSI correction limits

Stages: 5 deg (`krc_files/kr3_rsi`, first motion) -> 20 deg (`kr3_rsi20`, H01-H04, C07) ->
**60 deg (`kr3_rsi60`, this page)**. Stage 3 is what lets the applications themselves run on the
real arm: RSI only corrects around the position where the KRL program switched it on, so that
position and the limits must cover every joint value an application reaches.

## Measured: how far each application moves (2026-12-16)

`ros2 run kr3_metrics envelope_from_bag <bag>` over the campaign C04 recordings (every application
at L0, L1 and L2, `/joint_states`). L0, L1 and L2 agree to 0.01 deg, so the range is a property
of the application, not of the level. Raw output: `data/2026-12-16/envelope_C04_bags.txt`.

| Application (C04 run) | largest move from HOME | needed around the best start pose |
|---|---|---|
| pick-and-place, 50 trials (E510) | 85.5 deg (A5) | 42.8 deg (A5) |
| palletizing 2x2x2 (E520) | 80.5 deg (A5) | 40.3 deg (A5) |
| conveyor, 8 parts (E521) | 80.5 deg (A5) | 40.3 deg (A5) |
| welding, 3 seams (E530) | 77.8 deg (A5) | 38.9 deg (A5) |
| dispensing, 1 bead (E531) | 59.6 deg (A5) | 29.8 deg (A5) |

Starting RSI at HOME would need +-86 deg. Starting it in the middle of the joint ranges halves that.

## Start position CELL_CENTER

The union of all five ranges (min/max per axis over E510-E531 at L0) has its middle at
A1 -20.7, A2 -52.3, A3 94.7, A4 -9.2, A5 47.2, A6 -15.3. Rounded:

**CELL_CENTER = {A1 -20, A2 -52, A3 95, A4 -9, A5 47, A6 -15}**

Needed envelope from CELL_CENTER per application and axis [deg]
(`data/2026-12-16/envelope_from_cell_center.csv`):

| Application | A1 | A2 | A3 | A4 | A5 | A6 | max |
|---|---|---|---|---|---|---|---|
| pick-and-place | 35.4 | 38.0 | 28.3 | 9.0 | 43.0 | 40.4 | **43.0** |
| palletizing | 34.0 | 38.0 | 23.3 | 9.0 | 43.0 | 35.8 | **43.0** |
| conveyor | 33.2 | 38.0 | 23.3 | 9.0 | 43.0 | 35.8 | **43.0** |
| welding | 30.2 | 38.0 | 20.1 | 9.5 | 43.0 | 39.7 | **43.0** |
| dispensing | 27.1 | 38.0 | 19.6 | 9.0 | 43.0 | 22.1 | **43.0** |

The 43 deg is HOME itself (A5 90 vs 47; A2 -90 vs -52): every application starts and ends at
HOME. With AXISCORR +-60 deg the margin is 17 deg on the worst axis, and AXISCORRMON 61 deg stops
the arm 1 deg outside the limit, as in stages 1 and 2. The driver enforces the same limit on the
PC side (`rsi_max_corr_deg:=60`), so a bad command is clamped before the controller sees it.

## What changes

| Where | Stage 3 setting |
|---|---|
| controller | `krc_files/kr3_rsi60/` (KRL program PTPs to CELL_CENTER at 10 % axis speed, then RSI_ON) |
| PC driver | `rsi_max_corr_deg:=60` on the launch (the default stays 5 at L3) |
| L2 rehearsal | `rsi_init:=-20,-52,95,-9,47,-15 rsi_corr_limit:=60 rsi_corr_mon:=61` + twin `rsi_delay_cycles:=6 rsi_lag_ms:=3` |
| applications | unchanged: they plan from the current position, go HOME, work, return HOME |

## Before deploying on the real arm

1. **Done 2026-12-16** (`experiments/campaigns/C10_report.md`): C10 dress rehearsal at L2 with the
   settings above. Every application valid (pick 50/50, pallet, conveyor, weld, dispense 100 %),
   0 AXISCORRMON stops, 0 RSI timeouts; isolated late replies 0-2 per run (never 2 in a row,
   the controller stops after 10). Faults at 0.5 rad/s 5/5 with return to start, driver clamp at
   60 deg, 10 min jitter p99 0.36 ms.
2. Real-cell clearance: the simulated cell (conveyor, pallet, weld and glue fixtures) does not
   exist around the real arm; the applications run as ghost runs in free air. Measure the real
   table, fence and anything within reach, add it to the collision scene, re-plan, and check that
   no application path comes within 50 mm of it. Tool: `cell_clearance` (kr3_tools) against the
   C11 bags, `krc_files/cell_real/check_clearance.sh`; procedure in `docs/runbooks/l3_stage3_session.md`.
3. First run of each application in T1 at reduced speed with the enabling switch, then AUT behind
   the safeguard (door test first, each day), as in stage 2.
