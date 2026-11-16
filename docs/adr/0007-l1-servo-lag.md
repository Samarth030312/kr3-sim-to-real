# ADR-0007: L1 tracking error is a simulator servo lag (40 ms), not arm dynamics

Status: accepted, option 1 implemented (2026-11-08). Evidence: C01 (E210 L0/L1/L2), E212, the
L1 check below; tool `tracking_from_bag`.

## Finding

`kr3_metrics/tracking_from_bag` fits the joint tracking error against the reference velocity
(e = tau * v) over every moving sample of a session bag:

| Level | tau | r^2 | peak error |
|---|---|---|---|
| L0 mock | 4.00 ms | 0.9999 | 0.17 deg |
| L1 Gazebo | **39.8 ms** | 0.995 | **1.59 deg** (all axes) |
| L2 RSI simulator | 4.00 ms | 0.9999 | 0.24 deg |

- L0 and L2: the error is exactly one 250 Hz controller cycle of interpolation lag.
- L1: 99.5 % of the error is a first-order lag of 40 ms. gz_ros2_control realises a position
  command as a joint velocity `v = gain * update_rate * (command - position)`; with its default
  gain 0.1 at 250 Hz that is 25 1/s, tau = 40 ms. The identical 1.59 deg peak on A1, A2, A3 is
  this lag at the common velocity cap of the 25 % runs (0.69 rad/s x 40 ms).
- Dynamics (gravity, inertia, effort limits) explain less than 1 % of the L1 error at 25 % speed.

## The gain cannot be set in this version

gz_ros2_control 0.7.21 (Humble) creates its `/gz_ros2_control` node without the plugin's
parameters file. `position_proportional_gain` under a `gz_ros2_control` section and under
`controller_manager` were both probed; Gazebo logs `has been set to: 0.1` in both cases, and E212
(gain set to 0.5) measured the same 39.8 ms. The setting was reverted rather than left in the
config, where it would claim an 8 ms servo that does not exist.

## Consequences

- L1 tracking error and path deviation (welding 0.37 mm, dispensing 0.12 mm) measure this
  simulator servo, not the KR3. They are not compared with the real arm as if they were dynamics.
- Every L1 report states tau next to its tracking numbers (`tracking_from_bag`).
- P4 (digital-twin fidelity) identifies the real arm's tau with the same tool on the real bags;
  L1 is then corrected to that value.

## Options to make the L1 servo lag a calibrated parameter (to evaluate, each with an experiment)

1. Velocity command interface at L1 only: the trajectory controller closes the position loop
   with its own PID gains and velocity feed-forward (gains in our config, physics unchanged:
   Gazebo applies the velocity within the URDF effort limits). Changes the L1 controller config,
   not L0/L2.
2. Build gz_ros2_control from source with the parameters file passed to its node (upstream fix
   in later distributions), keeping the position interface identical to L0/L2.

## Decision (2026-11-08): option 1, an explicit L1 servo model

At L1 the trajectory controller commands the joint **velocity** with its own gains
(`kr3_bringup/config/ros2_controllers_gz.yaml`); Gazebo applies it within the URDF effort and
velocity limits. Command = ff * v_ref + p * e, so a constant-speed move lags by
tau = (1 - ff) / p. Prior: tau = 8 ms (2 RSI cycles) with ff 0.6 and p 50 1/s; the discrete loop
factor 1 - p * 4 ms = 0.8 is stable without overshoot. The other modes keep the position
interface (`ros2_controllers_<mode>.yaml` link to the base file);
`test_controller_config_sync` fails if the L1 file drifts outside the servo block or the model
becomes unphysical (tau <= 0 or >= 50 ms, unstable loop).

Measured on L1 (6 seed-210 picks, `tracking_from_bag`): **tau = 7.99 ms** on every axis
(r^2 0.999), peak error 0.32 deg (was 1.59 deg), all picks succeed; the L1 supervisor gate and
watchdog tests pass with the velocity servo. The prior is replaced by the real arm's measured
tau in P4 (set ff and p so that (1 - ff) / p equals it).

Confirmed by C04 E213 (2026-11-08, `e6e353f`, the full E212 command: 50 seed-210 picks): 50/50,
tau 7.99 ms on every moving joint (r^2 0.999) against 39.8 ms in E212; A1 tracking RMS while
moving 0.949 -> 0.190 deg, max 1.592 -> 0.320 deg (`docs/figures/C04_servo_lag.svg`). Across C04
the L1 tracking RMS is twice L0/L2's (8 ms lag against one 4 ms control cycle).
