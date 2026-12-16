# Runbook: envelope stage 3 on the KR C4 (kr3_rsi60, +-60 deg from CELL_CENTER), one lab day

Rehearsed at L2 block for block: campaign C11 (`experiments/campaigns/C11_labday_rehearsal.sh`,
report `experiments/campaigns/C11_report.md`), on the identified twin (C08/C09) with the stage-3
settings (C10). Every PC step is one command: `experiments/hil/L3_stage3.sh <block>`; it launches
the cell, waits for your Start, runs, disarms and stops the cell. Same commands as the rehearsal.
Data: `/data/kr3/runs/hil/<date>/` (session bag + experiment DB per block). No photos or videos:
write smartPAD messages (code + text) into `session_notes.md` there.

People: lab owner at the smartPAD; second person at the PC and the e-stop. Override 10 % for every
KRL approach. T1 until the block says AUT. AUT only behind the cell safeguard, **door test first**.

## Timetable (about 4.5 h: C11 block times at L2 + handling and Start per block)

C11 at L2: context 37 s, h01 6.0 min, h05 3.5 min, f3 3.3 min, jitter 10.2 min, h03 17.5 min,
h03s 7.8 min, pick (20) 4.6 min, pallet 2.1 min, conveyor 2.5 min, weld 1.0 min, dispense 0.8 min.

| # | Block | Mode | Time | Gate / data |
|---|---|---|---|---|
| 0 | PC, cable, gate B | - | 15 min | kuka_net_check 6/6 |
| 1 | archive, deploy kr3_rsi60 | - | 25 min | archive `..._pre60.zip` |
| 2 | measure the real cell, clearance check | T1 jog | 40 min | `cell_real.yaml`, every block >= 50 mm |
| 3 | `context` (first Start of kr3_rsi60) | **T1** | 15 min | A1 4 deg, A5 25 deg = 60 deg context |
| 4 | door test, then `jitter` | AUT | 15 min | gate E with the arm |
| 5 | `h01`, `h05` | AUT | 20 min | P4 data at CELL_CENTER, dead time vs lag |
| 6 | `f3` | AUT | 10 min | F3 at 0.5 rad/s, A1 + A2 |
| 7 | `h03` (15 / 30 / 30 deg) or `h03s` (2 x 15 deg), as step 2 decides | AUT | 25 min | large-range twin data |
| 8 | apps, first run each in T1 at 10 % | **T1** | 40 min | ghost runs: pick 3, pallet, conveyor, weld, dispense |
| 9 | apps in AUT at 25 % | AUT | 40 min | pick 20, pallet, conveyor, weld, dispense |
| 10 | end: archive, shutdown | - | 15 min | `..._final60.zip` |

Breaks between blocks are where the operator resets the program (one Start per block). Stop rules
at the end of this page hold for every block. If time runs out, drop in this order: 9 (keep one app),
7 (keep 15 deg), 5 (keep h05).

## 0. PC (15 min)
1. Before leaving: PC rebooted, `git -C ~/Projects/kr3-cell-platform log -1` = the merged main,
   `~/.cache/kr3_ws` built from it (`scripts/in_docker.sh "colcon build"`).
2. Cable: `enp7s0` -> KR C4 **X66 (KLI)** (X65 is EtherCAT: no IP traffic).
3. `nmcli con up kuka-kli`; take down any other profile that grabs `enp7s0`.
4. `scripts/lab_preflight.sh` must say GO (read-only: repo, image, workspace, disk, load, CPU
   temperature, cable, kuka-kli, client IP, controller ping; at home `KR3_PREFLIGHT_HOME=1`).
5. Gate B: `ros2 run kr3_tools kuka_net_check` (container, runbook l3_first_session.md A4): 6/6 PASS.
   `ping -c 3 10.10.1.147` answers (RSI address). Add the result as a row in `docs/inventory.md`
   (P0 needs 10 PASS over 2 cold boots; repeat before step 10 for a second row).

## 1. Archive and deploy (25 min, smartPAD, Expert)
1. *File > Archive > USB > All* -> rename on the PC to `<robot>_<date>_pre60.zip`, sha256 into
   the notes, copy to `/data/kr3/runs/real/calibration/<date>/`.
2. Copy `krc_files/kr3_rsi60/`: `kr3_rsi60.src` -> `KRC:\R1\Program`; `kr3_rsi60.rsi`,
   `.rsi.diagram`, `.rsi.xml` -> `C:\KRC\ROBOTER\Config\User\Common\SensorInterface`.
   (Stage 2 needed no cold start; if RSI_CREATE fails later: cold start with reload.)
3. Leave `kr3_rsi20` in place (fallback).

## 2. The real cell and its clearance (40 min) - before any stage-3 motion
The applications were planned in the simulated cell (conveyor, pallet, fixtures, table at z = 0).
Around the real arm they run as ghost runs in free air: what matters is everything real within
reach (A1 axis to 700 mm: the arm reaches 541 mm + tool).
1. smartPAD T1, **tool 0, base 0**, display *Actual position > Cartesian* (P1: these readings are
   the URDF to 0.01 mm). Jog the flange close to (never onto) two opposite corners of every
   obstacle in reach: table top (most important: its height against the base), fence/walls,
   cabinet, posts, cables, anything on the table. Write `id,x1,y1,z1,x2,y2,z2` [mm] per line into
   `krc_files/cell_real/corners.csv` (template there). Out-of-reach corners: tape measure from the
   base axis is fine (+-10 mm).
2. PC: `krc_files/cell_real/check_clearance.sh` - turns `corners.csv` into `cell_real.yaml` and
   runs `cell_clearance` on the session bag of every C11 block (PASS / FAIL and the closest
   obstacle per block). The tool is TOOL_DATA[1] "HO1" (36.7, 0.2, 32.4 mm) with a 40 mm radius; if
   a real gripper is mounted: `KR3_TOOL_OFFSET=x,y,z KR3_TOOL_RADIUS=r` (its TCP and size).
3. **Pass: every C11 block keeps >= 50 mm to every real obstacle.** A block that fails is not run
   on the arm. Expected decision (C11 against a table top at the base level, z = 0): `h03` FAILS
   (30 deg poses bring the tool to 35 mm) -> run `h03s` instead (113 mm); every other block
   passes (pick 66, pallet 69, f3 65, conveyor 76 mm, the rest > 100 mm).
4. The KRL PTP HOME -> CELL_CENTER is not in any bag: block 3 runs it in T1 at 10 %, watched.

## 3. `context` - first Start of kr3_rsi60 (T1, 15 min)
1. smartPAD: T1, override 10 %, Navigator `R1\Program\kr3_rsi60` > Select.
2. PC: `experiments/hil/L3_stage3.sh context` - it launches and prints *press Start now*.
3. Hold enabling + Start: the arm drives to CELL_CENTER {-20,-52,95,-9,47,-15} (watch the whole
   PTP), then "sensor correction goes active": confirm, keep holding. PC: `SHADOW`.
4. The script arms and moves A1 4 deg out and back twice, then A5 +25 deg and back twice
   (keep holding). Pass: end errors < 0.1 deg and A5 travelled 25.0 deg. If A5 stops at 20.0:
   the controller runs the 20 deg context: stop, check the files of step 1.2.

## 4. AUT: door test, then `jitter` (15 min)
1. Door/light-curtain test with drives on: drives must go off. Note it.
2. AUT, override 10 % (approach) - corrections run at the PC's 25 % speed limit.
3. `experiments/hil/L3_stage3.sh jitter`, Start once. 10 min in SHADOW, the arm does not move.
   Afterwards: `ros2 run kr3_metrics jitter_from_bag <bag>`: p99 period < 4 + 1 ms = **gate E**.

## 5-7. Identification and faults (AUT, 80 min)
`experiments/hil/L3_stage3.sh h01`, then `h05`, `f3`, `h03` (or `h03s`) - Start once per block, everything
else from the PC. Expected (C11 at L2, real arm adds ~31 ms dead time and its own stop ramp):
H01/H05 18/12 blocks end error < 0.1 deg; F3 every stop clean, A1/A2 excursion <= 27 deg;
H03 300 poses PASS. Analysis afterwards (`sysid_from_bag`, `tracking_from_bag`, `C09_analyze.sh` style).

## 8-9. Applications (80 min)
First run of each in T1 at 10 % with the enabling switch, watched (`KR3_L3_SPEED=0.1
KR3_L3_TRIALS=3 experiments/hil/L3_stage3.sh pick`, then `pallet conveyor weld dispense`), then
the same in AUT at 25 % (`experiments/hil/L3_stage3.sh pick` = 20 picks, ...). The gripper is
virtual (ghost run); the arm moves exactly as in C11. Each app is one RSI session (launch, Start).
PC load: nothing else running on the PC (no browser, no build). In C11 the app sessions (MoveIt
+ app nodes) gave 0-4 late RSI replies in a row (controller Timeout: 10); bare sessions gave 0.
Watch the driver's `RSI stats` line in the launch log after each app.

## 10. End (15 min)
`kuka_cli disarm`, reset the program, archive `..._final60.zip`, shut down via the HMI
(*Shutdown*, dark screen) before the main switch. Copy `session_notes.md`.

At the PC, same day: `experiments/hil/L3S3_analyze.sh <date>` (about 3 min for 14 bags): dead time,
lag and fit RMSE per block against the twin (31 ms), tracking, `/joint_states` jitter (P3: p99 - p50
< 1 ms, nothing over 6 ms) and excursion; `summary.md` goes into the notebook. Rehearsed on the C11
bags: every moving block `twin yes`.

## Stop at once if
- the arm moves in SHADOW, or anywhere you did not expect, or closer to anything than planned;
- any RSI message you cannot explain, AXISCORRMON, or RSI stops on its own;
- the script prints STOPPED (it has already disarmed and stopped the cell);
- anything on the smartPAD differs from this page.
Write it down; the launch log is in the block's run directory.
