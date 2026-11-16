# Data of 2026-11-09: the KR C4 in the loop

Measured values behind `experiments/sessions/2026-11-09_L3_first_session.md` and
`experiments/campaigns/C08_twin_identification.md`. Small files only; the recordings are in the
release asset `kr3_sample_2026-11-09.tar.zst` (see below).

| Path | What |
|---|---|
| `hil_reports/first_motion*.json` | gate F2: A1 +-4 deg at 0.05 rad/s in T1 (`first_motion.json`: nobody held Start, the controller refused, correctly) |
| `hil_reports/F3_*.json` | gate F3: operator disarm and silent-driver watchdog during a move, 0.05 and 0.2 rad/s |
| `hil_reports/H01_L3aut*/` | H01 in automatic mode: every axis 4 deg out and back, 0.05 / 0.1 / 0.2 rad/s; three repeats |
| `hil_reports/H01_H02_L3aut_fast/` | H02: the same at 0.3 / 0.4 rad/s |
| `hil_reports/H03_L3aut/` | H03: 2 x 150 random poses, all six axes at once, +-4 deg |
| `hil_reports/H04_env20/` | H04: envelope +-20 deg: A1 8 deg check, 18 deg per axis, 2 x 100 poses within +-18 deg |
| `sysid/*.csv` | `sysid_from_bag` per joint: dead time / lag fits (real session 1, real session 4, the L2 twin before correction) |
| `sysid/twin_eval_vs_real.txt` | `sysid_from_bag --eval`: twin settings (4 ms, 32 ms, 28 + 3 ms) against all four real sessions |

Units: degrees, seconds, rad/s unless the field name says otherwise. `end_error_deg` = distance
between the commanded target and where the arm came to rest; `stop_distance_deg` in fault runs =
travel after the fault.

## Recordings (release asset)

`kr3_sample_2026-11-09.tar.zst` (33 MB; `tar --zstd -xf kr3_sample_2026-11-09.tar.zst`) holds three
ROS 2 bags (MCAP), filtered to `/joint_states` (250 Hz), `/joint_trajectory_controller/controller_state`
(100 Hz, commanded + measured), `/cell/status`, `/robot_description`, `/tf_static`:

| Bag | What |
|---|---|
| `real_session1_H01` | the real KR C4, H01 (single axis, +-4 deg), 23 687 controller-state samples |
| `real_session4_H04_envelope20` | the real KR C4, H04 (every axis 18 deg, 200 multi-axis poses within +-18 deg) |
| `twin_L2_H01_delay6_lag3` | the corrected twin running the same H01 (`rsi_delay_cycles:=6 rsi_lag_ms:=3`) |

Reproduce C08 from them (Docker image of this repository, workspace built):

```bash
ros2 run kr3_metrics sysid_from_bag bags/real_session1_H01              # fit: ~31 ms dead time
ros2 run kr3_metrics sysid_from_bag bags/real_session1_H01 --eval 28 3  # twin vs real: <= 0.002 deg
ros2 run kr3_metrics tracking_from_bag bags/twin_L2_H01_delay6_lag3     # tau ~30.8 ms, like the arm
```

Open them in Foxglove with `docs/foxglove/kr3_cell_layout.json` (3D arm, joint traces, command vs
measured, cell mode).
