# Runbook: L3 bring-up, from a powered-off arm to the controller in the loop

Tracking issue: #22. Order is fixed: a gate starts only when the previous one has its evidence
committed (roadmap rule: "tick only with evidence committed"). Every session is recorded
(`kuka_cli record`), files land in `/data/kr3/runs/hil/<date>/`, values found on the controller go
into `/data/kr3/runs/real/inventory/kr3_cell_inventory.xlsx` (one row per item: value, where read,
date). No photos or videos are stored; values are typed into the inventory.

People: the cell owner operates the arm; two people for every first motion; T1 only until gate F.

| Gate | What | Tool / procedure | Pass criterion | Evidence |
|---|---|---|---|---|
| **A** | arm battery replaced, axes mastered | smartPAD: *Start-up > Master/Unmaster* with the EMD, every axis | all six axes mastered after a cold boot; no position-loss message | inventory rows: battery date, mastering date, EMD serial |
| **B** | KLI network | `docs/runbooks/network_setup.md` (enp7s0 172.31.1.101/16), `ros2 run kr3_tools kuka_net_check` | PASS 10 times over 2 cold boots of both PC and KR C4 | `kuka_net_check` output files |
| **C** | controller configuration read | archive from the smartPAD (*File > Archive > All*), copy into `krc_files/` with a `CHANGELOG.md` entry | RSI XML read: object timeout <= 10 cycles (40 ms, from C03/C04), port 59152, `$TOOL`/`$LOAD`, software limits, KSS version written down | `krc_files/<date>_archive/`, inventory rows |
| **D** | kinematics check | jog 15-20 poses spread over the workspace (A5 away from 0), type axis values + Cartesian pose, `ros2 run kr3_tools fk_validate poses.csv --out fk_validation.csv` | < 1 mm, < 0.1 deg on >= 15 poses (P1 gate) | `fk_validation.csv` + plot (P1 tick) |
| **E** | loop timing on the cell PC | `KR3_RT=1` L2 session of 10 min (C04 E550 is the pre-check on this PC), then the same with `mode:=real` in shadow | p99 period jitter < 1 ms over 10 min (P3) | `jitter_from_bag` report |
| **F1** | shadow mode | `cell.launch.xml mode:=real` (no auto-arm); supervisor reaches SHADOW, joint states flow, no command sent | 30 min without an RSI stop; joint states match the smartPAD within 0.01 deg | session bag, notes |
| **F2** | first motion, T1 | `kuka_cli arm` with the enabling switch held, launch `max_speed:=0.1`; `fault_inject fault:=none`: A1 4 deg out and back at 0.05 rad/s, twice, then disarm (C05 E611) | arm follows; disarm stops it; nothing unexpected on the smartPAD | session bag |
| **F3** | fault behaviour on steel | `fault_inject` disarm and watchdog at 0.05 rad/s (C05 E613/E614), then 0.2, then 0.5 rad/s as in C03/C04 | stops every time; stop distance compared with C04's simulated bound (the difference is the KR C4's stop ramp) | `fault_report.json`, C05 report |

## Status (2026-11-09, end of day)

| Gate | State | Evidence / what is missing |
|---|---|---|
| A | **passed** for mastering (2026-11-08). Battery still faulty (PMS 16): shut down via the HMI only, mains off after the screen is dark | `/data/kr3/runs/real/calibration/2026-11-08/mastering_check.csv` |
| B | **passed once**: 6/6 `kuka_net_check` (cable in **X66** = KLI; X65 is EtherCAT); 10 runs over 2 cold boots still to log | session report 2026-11-09 |
| C | **passed**: archives 2026-11-08, 2026-11-09 (pre-RSI, RSI network, end of day) | `krc_files/`, `/data/kr3/runs/real/calibration/2026-11-09/` |
| D | **passed**: 20 exact poses, 0.009 mm / 0.0084 deg | `krc_files/kr3_p1/fk_validation_2026-11-09.csv`, `docs/figures/P1_fk_errors.svg` |
| E | open: the C04 jitter pre-check predates the 1 kHz loop fix; on the real link 0 missed packets in ~830 000 | repeat `jitter_from_bag` on a real 10 min shadow session |
| F1 | **passed**: shadow, PC = smartPAD, link kept when Start is released | session report |
| F2 | **passed**: A1 4 deg, end error 0.0005 deg | `first_motion_2.json` |
| F3 | **passed at 0.05 and 0.2 rad/s**: disarm 34 / 56 ms, watchdog 0.10-0.12 s; 0.5 rad/s needs a test that returns to the start between repeats | `F3_*.json` |
| AUT | in use behind the cell's safeguard (door test first, each day); envelope stage 2 (+-20 deg, `krc_files/kr3_rsi20`) deployed | H01-H04, C07 |

## Before every session

1. Cell clear, e-stop tested, smartPAD in **T1**, speed override at the agreed ceiling.
2. Simulation twin of the session passed today (same command at L1/L2).
3. `kuka_net_check` PASS.
4. Recording started before arming.

## What stops a gate

- Any unexplained RSI stop, position-loss or mastering message: stop, write it down, do not retry
  the same step until it is explained.
- FK error above the gate: fix the model (`docs/frames.md`), never offset the data.
- Jitter gate missed: tune the PC (isolated cores, PREEMPT_RT kernel) before any motion at speed.
