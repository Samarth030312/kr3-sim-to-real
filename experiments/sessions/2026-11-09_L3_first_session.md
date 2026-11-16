# L3 session 1 - the KR C4 in the loop (2026-11-09, 10:30 - 13:20)

KR 3 R540 on KR C4 compact (KSS 8.3.31, RSI 3.3.3). T1, program override 10 %.
Operator: lab owner (smartPAD, alone for most of the session). PC: dev PC, `enp7s0`, main `a4e5d9d`
plus `kr3:dev` with `ping`/`ip` (this branch). Rehearsed the night before at L2: C05 (8/8), C06.
Raw data: `/data/kr3/runs/hil/2026-11-09/` (session bag, launch logs, `F3_*.json`, notes) and
`/data/kr3/runs/real/calibration/2026-11-09/` (archive, P1 readings). No photos stored.

## Result

| Gate | What | Result |
|---|---|---|
| B | KLI network | 6/6 `kuka_net_check` PASS, ping 0.09-0.92 ms (mean 0.15-0.30) |
| D | kinematics (P1) | **20 poses, max 0.009 mm, RMS 0.006 mm, max 0.0084 deg** (gate 1 mm / 0.1 deg) |
| F1 | shadow | RSI connected at HOME (0 -90 90 0 90 0 exactly), PC = smartPAD axis display, 294 279 packets, 0 missed, period 4.000 ms mean (1.22-5.16) |
| F2 | first motion | A1 +4 / -4 deg at 0.05 rad/s: 4.000 / 3.999 deg, end error 0.0005 / 0.0003 deg |
| F3 | faults, A1 4 deg moves | see below: every stop clean, 12 of 12 repeats stopped |

### F3 on steel (`fault_inject`, A1)

| Fault | Speed | Stop time | Stop distance | Drift | Simulation (C05) |
|---|---|---|---|---|---|
| operator disarm (3x) | 0.05 rad/s | 34 ms | 0.075-0.077 deg | 0.012-0.013 deg | 9-10 ms, 0.016 deg |
| watchdog (3x) | 0.05 rad/s | 120-122 ms (detected 0.115-0.120 s) | 0.448-0.452 deg | 0 | 0.52 s (sim watchdog 0.5 s) |
| operator disarm (3x) | 0.2 rad/s | 55-56 ms | 0.388-0.402 deg | 0.002-0.003 deg | - |
| watchdog (2 valid of 3) | 0.2 rad/s | 104 ms (detected 0.103 s) | 1.588-1.589 deg | 0 | - |

- Disarm on steel is 3.4x slower than at L2: the KR C4's position loop and stop ramp, which L2
  cannot know. 4x the speed gave 5.2x the distance (34 -> 56 ms): a ramp, distance ~ v^2.
- The "drift" after a disarm (0.0125 deg at 0.05 rad/s) is the arm completing the last commanded
  cycle: 0.05 rad/s x 4.4 ms = 0.0126 deg (one RSI cycle of lag), not a drift.
- Watchdog repeat 1 at 0.2 rad/s is invalid: the fault tests do not return to the start between
  repeats, the stops walked A1 to the 5 deg envelope and the move had nowhere to go (A1 ended at
  5.000 deg, clamped by the PC envelope; AXISCORRMON 6 deg never tripped).

## What happened, in order

1. **PC network.** another wired profile on the PC (NetworkManager *shared* mode with a
   DHCP server) grabbed `enp7s0` when the cable went in: taken down by hand.
   `scripts/host/kuka-network.sh` created `kuka-kli` (needs a real terminal for sudo).
2. **No answer from 172.31.1.147.** `tcpdump`: only our own ARP. The cable was in **X65 = EtherCAT
   extension bus** (no IP at all). Moved to **X66 = KLI**: answers at once.
   "172.17.0.1" that answered a ping was the PC itself (`docker0`), not the robot.
3. **Gate B checker gave false results** inside `kr3:dev`: `ip`, `ping`, `arp` missing, so FAIL for a
   working link and **PASS for "no default route" on empty output** (#31). Checked on the host, then
   fixed the image (this branch): 6/6 PASS.
4. **Archive** before any change: `the controller archive` (310 files, sha256
   b04c137b...), KLI only.
5. **RSI network.** *Start-up > Network configuration*, advanced: interface `virtual6 (RSI)`,
   **Mixed IP address**, 10.10.1.147 / 255.255.255.0, Windows interface off. The dialog created a
   *Real-time receiving Task* and a *Receiving task* itself. Three extra interfaces
   (`virtual7-9`, Dynamic IP) had been created by repeated *Add interface*; not in either archive,
   removed before *Save*. 10.10.1.147 answered right after Save, and after the cold start.
6. **NetworkManager drops `kuka-kli`** every time the controller restarts its network (link flap).
   A background watch re-activated it; a permanent fix is open (profile autoconnect + priority).
7. **Files.** `kr3_rsi.*` to `SensorInterface` (the two `.src` landed there too, moved to
   `R1\Program`). Cold start with reload.
8. **Shadow, attempt 1:** 90 s window ran out before RSI_ON (0 packets) - and the supervisor was in
   SIM_ONLY anyway: its link check runs `ping` inside the container (same missing tool). Image
   fixed, **attempt 2 with 180 s: connected**, LINK_OK -> SHADOW.
   The smartPAD message "sensor correction activate" appears at RSI start (confirm, keep holding).
9. **Releasing Start in T1** keeps the RSI link: "Active commands inhibited" and "RSI cannot set
   any output due to operator protection"; the PC stays in SHADOW with fresh states. A release does
   not cost a restart.
10. **First motion, try 1, nobody holding Start:** commands sent, arm still, JTC aborted (position
    error 0.0698 rad), disarmed - the controller refuses corrections without operator protection.
    **Try 2, operator holding:** 4.000 / 3.999 deg. Before try 2 the held correction was checked to
    be 0 (corrections are absolute and held: a non-zero one would have moved the arm on Start).
11. **F3** at 0.05 and 0.2 rad/s (table above).
12. **P1:** `kr3_p1_poses` (19 exact PTP poses + HOME). The active tool kept returning to tool 1
    "HO1" (TOOL_DATA[1] = 36.704, 0.237, 32.399 mm, -3.978, -4.586, 0 deg), so the readings are the
    HO1 TCP; `fk_validate --tool` converts them to the flange (this branch). A reading taken after
    an "Enabling switch error" (KSS15013) stopped the arm between poses 18 and 19: 175 mm off,
    discarded, pose re-read after the program continued.

## Findings worth keeping

- The URDF is this robot to the display resolution (0.01 mm / 0.01 deg) over A1 -150..150 deg.
- The smartPAD Cartesian display uses the *active* tool; the controller's tool for these programs
  is tool 1 even when tool 0 is picked in the jog options. Read it from the status bar (T1 B0).
- KR C4 RSI cycle 4.000 ms; no measurable clock offset against the PC over 20 min (mean period
  4.000 ms to the logged precision). The 1 kHz loop fix (C06) held: 0 missed in 294 279.
- `ros2 topic hz /joint_states` showed ~300 Hz: a measurement artefact of the CLI, the driver's own
  statistics give exactly 250 Hz.
- RSI corrections are absolute and held by the controller: never press Start while the PC holds a
  non-zero correction that the operator does not expect.

## Open (issues to file)

- `fault_inject`: return to the start between repeats (or alternate around it) so stops cannot walk
  into the envelope; v_at_fault from a 5-sample fit (#29).
- `kuka-kli`: survive controller link flaps without a manual re-activation.
- `kuka_net_check`: never PASS on empty tool output (#31, partly fixed by the image).
- Runbook: cable to **X66**; the 172.17.0.1 trap; 180 s first-packet window; T1 hold sequence
  (hold first, then arm); tool 1 for P1 readings.
- Next: AUT mode with the cell's safeguard (door/curtain test first), identification campaign
  over RSI, envelope 5 -> 20 -> 60 deg (rehearsed at L2/L1 first).

## Afternoon: automatic mode (AUT), the arm driven over RSI without an operator hold

Cell safeguard tested first (door open with drives on: drives off). One Start press per session,
then everything from the PC. Envelope +-5 deg (PC and AXISCORR), override 10 %, `max_speed:=0.25`.

| Run | What | Result |
|---|---|---|
| H01 L2 twin | same script at L2 (lag 0), just before | 18/18 blocks, end error 0.0000 deg, tau 4.0 ms |
| H01 L3aut | 6 axes x 0.05/0.1/0.2 rad/s x 4 moves of 4 deg | 18/18, end error <= 0.0008 deg, tau 29.8-31.4 ms (r2 0.988-0.993) |
| H01 rep2, rep3 | the same twice more (second session) | 36/36, end error <= 0.0004 deg |
| H02 | 0.3 and 0.4 rad/s | 12/12, end error <= 0.0005 deg |
| second session, all | tracking_from_bag | tau 30.0-31.2 ms all moves, 30.1-30.7 ms moves >= 0.25 rad/s; max error 0.72 deg at 0.4 rad/s = 0.4 x 30.5 ms |
| RSI link | both AUT sessions | 0 missed packets (228 040 in session 2) |

The real arm follows the command ~30 ms late on every axis, independent of speed (0.05-0.4 rad/s)
and session, and arrives exactly. A1 and A6 differ by ~1 ms only: the lag is the controller's RSI
pipeline, not axis dynamics. The P4 twin sweep (`hpc/make_twin_sweep.sh`, 162 tasks) separates
pure delay from lag; HPC kit tested end to end on the cell PC (`hpc/README.md`).
Data: `/data/kr3/runs/hil/2026-11-09/H01_*`, bags `2026-11-09-133415-*` (session 1) and
`2026-11-09-135142-*` (session 2); twin `/data/kr3/scratch/2026-11-09/H01_L2twin`.

## Late afternoon: H03 (multi-axis +-4 deg) and envelope stage 2 (+-20 deg)

| Run | What | Result |
|---|---|---|
| H03 | 2 x 150 random poses, all six axes at once, +-4 deg, 0.15 / 0.3 rad/s | 302/302, end error <= 0.0021 deg; tau 30.1-31.4 ms (r2 0.991-0.994), unchanged against single-axis moves |
| C07 (L2) | rehearsal of `krc_files/kr3_rsi20` | E700 18 deg every axis 0.0000 deg; E701 101 poses +-18 deg PASS, 0 clamped; E702 22 deg stops at 20.000 deg. First E701 run aborted on a parameter type and was counted valid: fixed (exit code kept) |
| deployment | archive `the controller archive` (317 files) first, then `kr3_rsi20.*` copied (program into R1\Program on the second try) | no cold start needed |
| H04 step 1 | A1 8 deg (context check: the 5 deg context would stop at 5.000) | 7.999 / 7.998 deg: the KR C4 runs the 20 deg context |
| H04 step 2 | every axis 18 deg out and back x2, 0.2 rad/s | 12/12, 18.002-18.003 deg, end error <= 0.0005 deg |
| H04 steps 3-4 | 2 x 100 random poses within +-18 deg, all axes, 0.2 / 0.3 rad/s | 202/202, end error <= 0.0021 deg, 0 clamped |
| H04 analysis | tracking_from_bag | tau 30.4-31.3 ms, r2 0.999 (33 000 samples per axis); >= 0.2 rad/s: 30.7-31.2 ms. Large gravity changes do not move the lag |
| RSI link | session 4 | 198 288 packets, 0 missed; one period 7.9 ms followed by 0.1 ms (the controller held one packet back) |

Collision check before stage 2: the URDF box +-20 deg (A1-A5) around HOME keeps the flange >= 370 mm
above the base, reach <= 395 mm; cell clearance confirmed by the lab owner.
Day total on the real arm: ~760 RSI moves, ~830 000 RSI packets, 0 missed.

## Evening: SIL/HIL correlation (no robot)

`sysid_from_bag` (new, unit-tested) fits y = Lag_T[r(t - D)] to every armed block of a session:
the real arm is a **~31 ms dead time** (pure delay explains the motion to 0.0006-0.0047 deg RMS,
20-70x better than no model, better than a pure lag on every axis); the split between dead time
and lag is weakly identified from smooth profiles (A1, A4-A6 allow 2-14 ms of lag). Twin setting
`rsi_delay_cycles:=6 rsi_lag_ms:=3`: twin vs real 0.0008-0.0071 deg RMS on all four sessions incl.
two held out (old twin 0.027-0.142 deg); the corrected twin at L2 shows tau 30.8 ms and 0.165 deg
RMS tracking, the real arm 29.8-31.4 ms and 0.161-0.168 deg. Report:
`experiments/campaigns/C08_twin_identification.md`; figures `docs/figures/P4_*.svg`, `P1_fk_errors.svg`.
Archives of the day: `the controller archive` (final: 321 files,
sha256 cdaf5288..., includes kr3_rsi20). Controller shut down via the HMI by the lab owner.
