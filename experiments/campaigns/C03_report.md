# C03 - fault injection: results (2026-11-08 07:31 - 07:36)

How the cell stops when something goes wrong mid-motion, with the same command on L0, L1 and
L2 (`kr3_tools/fault_inject`): A1 moves at 0.5 rad/s (5.4 % of the datasheet 530 deg/s; 18 % of
the conservative planning limit 2.77 rad/s; inside the 25 % limit) and the fault is injected in
the constant-speed phase, 5 repeats per fault and level in alternating directions. Code:
`b6bb32b` (L1 with the explicit servo model, ADR-0007). Statistics:
`/data/kr3/reports/C03_stats.md` (`kr3_lab stats`).

## Verdict

**6 of 6 runs valid, 30 of 30 faults ended in a stop without drift.** The operator disarm, which
the supervisor refused during motion before PR #6, now stops the arm on every level.

## Results

| Fault | Metric | L0 mock | L1 Gazebo | L2 RSI |
|---|---|---|---|---|
| E410 operator disarm (request SHADOW) | stop time mean / max | 10.2 / 12.4 ms | 6.8 / 8.0 ms | 11.1 / 12.7 ms |
| | stop distance mean / max | 0.18 / 0.24 deg | 0.08 / 0.12 deg | 0.20 / 0.25 deg |
| | drift after the stop | 0 | 0 | 0 |
| E411 driver silent (broadcaster off) | detection (request -> FAULT) mean / max | 0.511 / 0.516 s | 0.516 / 0.522 s | 0.510 / 0.511 s |
| | travel during detection mean / max | 14.9 / 15.0 deg | 14.9 / 15.0 deg | 14.9 / 14.9 deg |
| | drift after recovery | 0 | 0 | 0 |

## Interpretation

- **Disarm.** The gate deactivates the trajectory controller within 2-3 control cycles on every
  level; the arm then holds. In simulation the stop is idealised: L0/L2 freeze at the last
  command, L1 sets the joint velocity to zero within the URDF effort limits (A1: 100 Nm). The
  real KR C4 decelerates along its own stop ramp when corrections stop; that distance is
  measured on the arm (P3/P6) with the same tool.
- **Watchdog.** Detection is the configured timeout plus at most one supervisor tick (20 ms) on
  every level: 0.5 s in simulation, chosen to tolerate host jitter (C02 saw arrival gaps up to
  0.1 s under load). While undetected, the arm follows its last trajectory: travel = speed x
  detection time, 15 deg at 0.5 rad/s. With the real-hardware default (0.1 s, already set in
  `supervisor_node`), the same fault would travel about 3 deg at 0.5 rad/s.

## Requirements for the controller in the loop (P6), from these numbers

1. The KR C4's own RSI communication timeout (RSI XML on the controller, not yet read from the
   archive) must stop the arm faster than our watchdog; target <= 10 RSI cycles (40 ms).
2. Keep the 0.1 s supervisor watchdog for `mode:=real`; tighten it only after the P3 jitter gate
   (p99 < 1 ms on the cell PC) shows it will not trip falsely.
3. Re-run C03 unchanged at L3 (shadow, then T1 at reduced speed) and compare stop distances with
   these simulated bounds; the difference is the real stop ramp.

## Correction (2026-11-08)

The `v_at_fault` values in the L1 disarm reports (0.259 rad/s on 3 of 5 repeats) were a
measurement error, not a slower arm: at L1 the arm stops within one 4 ms sample, and the speed
was taken from a central difference across that stop. Joint states show A1 at 0.500 rad/s before
every request. Stop time, distance and drift above are unaffected. Fixed in #24 (#23); C04 E540
reads 0.500 rad/s on every L1 repeat.
