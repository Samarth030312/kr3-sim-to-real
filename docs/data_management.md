# Data management: every run recorded, traceable and backed up

Principle P6 (roadmap ch. 13): *an unlogged experiment didn't happen.* This page is the
contract for where data goes, how a result is traced back to the exact code, and how it reaches
the off-site copy.

## Flow

```mermaid
flowchart LR
  A["scripts/sim.sh launch ..."] --> B[cell_recorder<br/>session bag .mcap]
  A --> C["apps: pick_place, palletizing,<br/>conveyor_pick, welding, dispensing"]
  C --> D["report JSON / samples CSV / app bag"]
  B --> E[(experiments.db<br/>SQLite)]
  C --> E
  E --> F[/data/kr3/runs/&lt;class&gt;/&lt;date&gt;/]
  D --> F
  B --> F
  F -->|"systemd timer, every 10 min,<br/>rclone copy (never deletes)"| G[("Google Drive<br/>kr3-data/")]
  E --> H[daily report<br/>lab notebook]
```

## Layout

| Path (local `/data/kr3`, mirrored to Drive `kr3-data/`) | Content |
|---|---|
| `runs/sil/<YYYY-MM-DD>/` | L0 mock, L1 Gazebo, L2 RSI simulator |
| `runs/hil/<YYYY-MM-DD>/` | L3: real KR C4, virtual world (shadow, ghost picks) |
| `runs/real/<YYYY-MM-DD>/` | L4: real motion with the real gripper (`KR3_CLASS=real`) |
| `runs/<class>/<date>/experiments.db` | one SQLite DB per class and day |
| `runs/<class>/<date>/<run_id>/` | session bag (MCAP) of the cell recorder |
| `runs/<class>/<date>/<app>_<HHMMSS>/` | app samples CSV, summary JSON, app bag |
| `media/<YYYY-MM-DD>/` | screen recordings of simulation runs (`scripts/record_run.sh`): MP4, 8-frame contact sheet, launch log. Short GIF excerpts are copied into `docs/media/` for the README; recordings of the real cell are never stored (values go into the inventory) |
| `test-logs/` | full test-suite logs (`scripts/test_all.sh`) |
| `reports/` | generated daily reports |

The class is derived from the launch `mode` (`mock`/`gz`/`rsisim` -> `sil`, `real` -> `hil`);
`KR3_CLASS` overrides it. Raw data never goes into git: GitHub limits files to 100 MB and a
repository to a few GB, a session bag is 0.1-5 GB. Git holds code, configs and reports;
Drive holds bags.

## Traceability: the experiment DB

Schema (`kr3_metrics/experiment_db.hpp`): `experiment 1-n run`, `run 1-1 config_snapshot`,
`run 1-n bag_file`, `run 1-n metric`, tied by `run_id` (`YYYY-MM-DD-HHMMSS-<hex>`, local time).

| Written by | experiment_id | Metrics |
|---|---|---|
| `cell_recorder` (`record:=true`) | `E000_sessions` (or `$KR3_EXPERIMENT`) | message counts, `/joint_states` period from arrival and from header stamps (mean/p99/max, late periods), tracking error RMS/max per joint (overall and while moving) |
| `pick_place` | `pick_place` | trials, successes, success_rate, p5_gate, cycle min/mean/max |
| `palletizing`, `conveyor_pick` | app name | items, successes, success_rate, cycle mean/max, place xy/z error max |
| `welding`, `dispensing` | app name | paths, paths_ok, success, deviation max/rms and speed per path |

Every run stores the git commit (`KR3_GIT_SHA`, set by `scripts/sim.sh` and
`scripts/in_docker.sh`; suffix `-dirty` = uncommitted changes, such a run is not reproducible),
the URDF hash, the controller-config hash, the speed limit and the hardware mode. Apps write to
the DB given by their `db` parameter, else `$KR3_EXPERIMENT_DB`; without either they only write
their files. `experiment_id`, `level` and `hw_mode` are node parameters.

**One session, one run.** `cell_recorder` opens the run when the cell starts and announces its
`run_id` on the latched topic `/cell/session`. An application started in that session (same
experiment and DB) adds its metrics, notes and bag to that run instead of opening a second
one, so the session bag, tracking error and application result share one `run_id`. A second
application run in the same session (its metric names already present) gets its own run.

**What is not recorded** (`exclude` parameter): action internals (`.*/_action/.*`; rosbag2's
MCAP plugin cannot describe their types and Foxglove refuses such a bag) and the deprecated
`/joint_trajectory_controller/state` (a duplicate of `controller_state`). Recorded in
addition to the cell topics: `/robot_description` (latched) and `/cell/scene_markers` (the
planning scene: fixtures, parts, the held part; at L1 the rest poses measured in Gazebo).

**Two clocks for `/joint_states`.** `joint_states_period_*` is measured on arrival at the
recorder (includes host scheduling), `joint_states_stamp_period_*` from the header stamps (the
driver's own cycle). A gap on arrival with a clean stamp period is host or recorder load, not
the robot.

## Running

```bash
scripts/in_docker.sh "colcon build"                     # workspace in ~/.cache/kr3_ws (as your user)
docker build -f docker/Dockerfile --target dev -t kr3:dev .   # once: adds the MCAP plugin
scripts/sim.sh launch mode:=mock rviz:=true             # cell + RViz, session recording on
scripts/sim.sh run ros2 run kr3_pick_place pick_place --ros-args -p trials:=20 -p seed:=2
scripts/sim.sh stop                                     # Ctrl+C: bag and DB are closed cleanly
scripts/sim.sh launch kr3_apps palletizing.launch.xml rviz:=true
```

Always stop with `scripts/sim.sh stop` (not `docker stop`): the recorder writes its summary
metrics on shutdown.

## Off-site copy (Google Drive)

A user systemd timer (`~/.config/systemd/user/kr3-data-sync.{service,timer}`) runs
`rclone copy /data/kr3 gdrive:kr3-data` every 10 minutes:

- `copy`, not `sync`: nothing is ever deleted on Drive.
- `--min-age 2m`: files written in the last two minutes (a bag being recorded) wait for the
  next round.
- Log: `/data/kr3/logs/drive-sync.log`. Status: `systemctl --user list-timers kr3-data-sync.timer`.
- Runs while the user is logged in (`sudo loginctl enable-linger $USER` to run without login).
- Local data is deleted only after `rclone check /data/kr3/runs/<...> gdrive:kr3-data/runs/<...>`
  reports 0 differences.

The OAuth app behind the `gdrive` remote must be **published** (Google Cloud console ->
Google Auth Platform -> Audience -> Publish app); in "Testing" status Google revokes the token
after 7 days and uploads stop.

## Viewing

Foxglove (desktop) opens `.mcap` directly: joint states, `/cell/status` (supervisor mode),
gripper, TF, the robot model (`/robot_description`; set the package path for the meshes) and the
parts (`/cell/scene_markers`), plus the conveyor belt and weld beads as markers. Older `.db3` bags: `ros2 bag convert` or open them in Foxglove as ROS 2 db3.
