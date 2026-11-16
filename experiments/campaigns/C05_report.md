# C05 - L3 rehearsal at L2: results (2026-11-09 03:41 - 04:25)

The first session on the KR C4 (`docs/runbooks/l3_first_session.md`), step by step against the RSI
simulator configured like `krc_files/kr3_rsi`: AXISCORR +-5 deg, AXISCORRMON 6 deg, ETHERNET
Timeout 10 cycles, 20 s operator delay before RSI_ON, driver envelope 5 deg, 90 s first-packet
wait, no auto-arm, `KR3_RT=1`. Code `ceffbf8` (E615: `6606d00`, only the campaign script changed),
after the 1 kHz loop fix (C06, `94872e8`) and the ROS-I wire format (`db1683a`).
Data: `/data/kr3/runs/sil/2026-11-09/E61*`.

## Verdict

**8 of 8 valid.** Every step of tomorrow's sequence behaves as the runbook says, and every link
failure ends with the arm still. No late reply on a clean link in 518 611 cycles (34.6 min),
including 22.7 min of motion with a 50 ppm fast controller clock and every late reply counted.

## Results

| Run | What | Result | RSI cycles / late (max in a row) | Reply latency p50 / p99 / max [ms] |
|---|---|---|---|---|
| E610 | shadow, 10 min, never armed | arm did not move (final = start pose, 0.0000 deg) | 150 372 / 0 | 0.20 / 0.38 / 2.65 |
| E611 | first motion: A1 4 deg at 0.05 rad/s, 6 repeats | 6/6, travel 3.9992 deg (= 0.0698 rad), end error 0.00005 deg | 6 976 / 0 | 0.19 / 0.31 / 2.22 |
| E612 | 7 deg command against the 5 deg envelope | stopped at 5.000 deg, end error 2.0015 deg, rc 2 as expected; AXISCORRMON not tripped, RSI kept running | 3 331 / 0 | 0.16 / 0.33 / 2.50 |
| E613 | operator disarm mid-move, 5 repeats | 5/5 stopped in 9-10 ms over 0.015-0.017 deg, drift 0 | 7 839 / 0 | 0.20 / 0.26 / 2.05 |
| E614 | silent driver mid-move, 5 repeats | 5/5 FAULT, stopped after 0.52 s over 1.51-1.53 deg (0.05 rad/s x 0.5 s sim watchdog), drift 0 | 8 837 / 0 | 0.11 / 0.24 / 2.27 |
| E615 | ros2_control_node killed (SIGKILL) with A1 off the start | simulator stopped RSI after exactly 10 missed cycles (40 ms); arm holds at 3.9992 deg | 2 444 / 11 (10) | 0.13 / 0.20 / 1.41 |
| E616 | soak: 450 moves, +50 ppm controller clock, all late replies counted | 450/450, max end error 0.0000 deg, RSI never stopped | 341 256 / 0 | 0.19 / 0.38 / 2.91 |
| E617 | 1 % of state packets lost, 20 moves | 20/20, end error 0.0000 deg; 162 lost = 162 late, at most 2 in a row (limit 10) | 17 177 / 162 (2) | 0.17 / 0.38 / 2.10 |

## Found and fixed by this campaign

- **The loop was not clocked by the controller** (first E610 at `31625c6`: p99 3.43 ms). See C06:
  fixed in `94872e8`, now p99 0.2-0.4 ms on every run.
- **Edits in the experiment worktree** while the campaign ran made E611-E617 of the first run refuse
  to start (dirty tree): the guard works; rule: no edits while a campaign runs.
- **E615 test defects** (twice): `pkill -f ros2_control_node` also matched the experiment shell
  (exit 137), and a fixed 1 s / 2.5 s sleep killed the driver before the goal reached it (the 2.5 s
  run is in the ledger as valid but tested nothing: goal rejected, arm at 0). Now
  `scripts/wait_joint.sh` waits for |A1| > 0.02 rad, and `pkill -x` matches the process name only.
- **v_at_fault noise** (E613: 0.047-0.057 rad/s for 0.05 commanded): one-sample finite difference
  on arrival-time stamps, not overspeed (mean 0.0506). Issue #29.

## What L2 cannot tell (measure on the arm)

- Whether the KR C4 keeps sending while a T1 program is stopped (runbook C7 records it).
- The real Timeout reading (consecutive or total) and the controller's clock offset (runbook C8).
- The stop ramp of the real drives: L2 stops are ideal (the simulator holds the last correction).
- E614's 0.5 s simulated watchdog is 0.1 s at L3 (expected ~0.3 deg at 0.05 rad/s).
