#!/usr/bin/env bash
# Run the cell (or an application launch) in Docker with recording, GUI and traceability.
#
#   scripts/sim.sh launch [<pkg> <file.launch.xml>] [args...]   start (default: kr3_bringup cell.launch.xml)
#   scripts/sim.sh run <command...>                             run a command inside the running cell
#   scripts/sim.sh teleop                                       keyboard jogging (cell with teleop:=true)
#   scripts/sim.sh stop                                         graceful stop (Ctrl+C: bags + DB are closed)
#   scripts/sim.sh logs [-f]                                    launch output
#
# Examples
#   scripts/sim.sh launch mode:=mock rviz:=true
#   scripts/sim.sh run ros2 run kr3_pick_place pick_place --ros-args -p trials:=20 -p seed:=2
#   scripts/sim.sh launch kr3_apps palletizing.launch.xml rviz:=true
#
# Data: every run lands in $KR3_DATA/runs/<class>/<YYYY-MM-DD>/ (default /data/kr3, class from
# mode: mock|gz|rsisim -> sil, real -> hil; override with KR3_CLASS=real for L4 sessions) and is
# registered in experiments.db there with the git commit (+ "-dirty"). A user systemd timer
# uploads $KR3_DATA to Google Drive (docs/data_management.md).
#
# Environment: KR3_IMAGE (default kr3:dev, kr3:dev-gz for mode:=gz; else moveit/moveit2:humble-release),
# KR3_WS (built workspace, default ~/.cache/kr3_ws: build it with scripts/in_docker.sh "colcon build"),
# KR3_DATA, KR3_CLASS, KR3_LEVEL, ROS_DOMAIN_ID (42).
# Resources (the PC stays usable and a runaway node cannot take the desktop down): KR3_CPUS
# (default: all cores but 2), KR3_MEM (default 12g, no swap on top), shared memory 1g for DDS,
# at most 4096 processes. KR3_RT=1 lets ros2_control use SCHED_FIFO (CAP_SYS_NICE, rtprio 90),
# for L2 timing studies and the real arm.
set -euo pipefail
NAME=kr3-sim
REPO="$(cd "$(dirname "$0")/.." && pwd)"
WS="${KR3_WS:-$HOME/.cache/kr3_ws}"
DATA="${KR3_DATA:-$([ -d /data/kr3 ] && echo /data/kr3 || echo "$HOME/kr3_data")}"
cmd="${1:-}"; shift || true

running() { docker ps -q --filter "name=^${NAME}$" | grep -q .; }
# the container still exists (stopping: docker removes --rm containers after they exit)
exists() { docker ps -aq --filter "name=^${NAME}$" | grep -q .; }

container_env() {
  local sha
  sha="$(git -C "$REPO" rev-parse HEAD 2>/dev/null || true)"
  [ -n "$sha" ] && [ -n "$(git -C "$REPO" status --porcelain --untracked-files=no)" ] && sha="$sha-dirty"
  # IGN/GZ_PARTITION: Gazebo transport derives its default partition from "host:username"; the
  # container user has no name (uid only), so server, GUI and ros_gz would not find each other.
  echo "-e KR3_GIT_SHA=$sha -e KR3_EXPERIMENT_DB=/runs/experiments.db -e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}" \
       "-e IGN_PARTITION=kr3_${ROS_DOMAIN_ID:-42} -e GZ_PARTITION=kr3_${ROS_DOMAIN_ID:-42} -e XDG_RUNTIME_DIR=/tmp/runtime-$(id -u)" \
       "-e KR3_RUN_DIR=/runs/${KR3_RUN_SUBDIR:-.} -e KR3_EXPERIMENT=${KR3_EXPERIMENT:-}" \
       "-e KR3_HYPOTHESIS -e KR3_LOG_DIR=/runs/${KR3_RUN_SUBDIR:-.}"
}

case "$cmd" in
  launch)
    running && { echo "$NAME is already running (scripts/sim.sh stop)"; exit 1; }
    pkg=kr3_bringup; file=cell.launch.xml
    if [ $# -ge 2 ] && [[ "$2" == *.launch.xml ]]; then pkg="$1"; file="$2"; shift 2; fi
    args=("$@")
    mode=mock
    for a in "${args[@]}"; do [[ "$a" == mode:=* ]] && mode="${a#mode:=}"; done
    case "$mode" in mock) lvl=L0 ;; gz) lvl=L1 ;; rsisim) lvl=L2 ;; real) lvl=L3 ;; *) lvl=L0 ;; esac
    level="${KR3_LEVEL:-$lvl}"
    class="${KR3_CLASS:-$([ "$mode" = real ] && echo hil || echo sil)}"
    # Only scripts/experiment.sh (KR3_EXPERIMENT set) writes to runs/; ad-hoc sessions go to scratch/
    # (not uploaded), so the experiment data stays free of debugging runs.
    if [ -n "${KR3_EXPERIMENT:-}" ]; then run_dir="$DATA/runs/$class/$(date +%F)"; else run_dir="$DATA/scratch/$(date +%F)"; fi
    # the real arm is never a debugging run: every mode:=real session is kept with the HIL data
    [ "$mode" = real ] && run_dir="$DATA/runs/$class/$(date +%F)"
    mkdir -p "$run_dir"
    # recording on by default
    if [ "$pkg" = kr3_bringup ] && [ "$file" = cell.launch.xml ]; then
      [[ " ${args[*]} " == *" record:="* ]] || args+=(record:=true "run_dir:=/runs/${KR3_RUN_SUBDIR:-.}" "level:=$level" "experiment_id:=${KR3_EXPERIMENT:-E000_sessions}")
    elif [ "$pkg" = kr3_apps ]; then
      app="${file%.launch.xml}"
      [[ " ${args[*]} " == *" record_bag:="* ]] || args+=(record_bag:=true "run_dir:=/runs/${KR3_RUN_SUBDIR:-${app}_$(date +%H%M%S)}")
      [[ " ${args[*]} " == *" record:="* ]] || args+=(record:=true "level:=$level" "experiment_id:=${KR3_EXPERIMENT:-E000_sessions}")
    fi
    [ -d "$WS/install" ] || { echo "no workspace at $WS: run scripts/in_docker.sh \"colcon build\" first"; exit 1; }
    want=kr3:dev; [ "$mode" = gz ] && want=kr3:dev-gz   # L1 needs Gazebo Fortress
    if [ -z "${KR3_IMAGE:-}" ] && ! docker image inspect "$want" >/dev/null 2>&1; then
      [ "$mode" = gz ] && { echo "mode:=gz needs $want: docker build -f docker/Dockerfile --target dev-gz -t kr3:dev-gz ."; exit 1; }
      want=moveit/moveit2:humble-release
    fi
    image="${KR3_IMAGE:-$want}"
    gpu=()
    if docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -q nvidia; then
      gpu=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all)   # hardware OpenGL for RViz/Gazebo
    fi
    x11=(-e "DISPLAY=${DISPLAY:-:0}" -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:rw)
    [ -n "${XAUTHORITY:-}" ] && [ -f "$XAUTHORITY" ] && x11+=(-e XAUTHORITY=/tmp/.Xauthority -v "$XAUTHORITY:/tmp/.Xauthority:ro")
    tz="$(cat /etc/timezone 2>/dev/null || echo UTC)"
    cores="$(nproc)"; cpus="${KR3_CPUS:-$(( cores > 4 ? cores - 2 : cores ))}"; mem="${KR3_MEM:-12g}"
    res=(--cpus "$cpus" --memory "$mem" --memory-swap "$mem" --shm-size 1g --pids-limit 4096)
    [ "${KR3_RT:-0}" = 1 ] && res+=(--cap-add SYS_NICE --ulimit rtprio=90 --ulimit memlock=-1)
    # shellcheck disable=SC2046
    docker run -d --rm --name "$NAME" --network host --user "$(id -u):$(id -g)" -e HOME=/tmp \
      -e "TZ=$tz" -v /etc/localtime:/etc/localtime:ro $(container_env) "${gpu[@]}" "${x11[@]}" "${res[@]}" \
      -v "$REPO":/ws/src/kr3_platform:ro -v "$WS/install":/ws/install:ro -v "$run_dir":/runs \
      -w /ws "$image" bash -c "source /opt/ros/humble/setup.bash && source install/setup.bash && \
        exec ros2 launch $pkg $file ${args[*]}" >/dev/null
    # keep the whole launch output with the data: the container is removed when it stops
    # (experiment.sh writes its own launch.log and sets KR3_LAUNCH_LOG_BY_CALLER)
    if [ -z "${KR3_LAUNCH_LOG_BY_CALLER:-}" ]; then
      mkdir -p "$run_dir/${KR3_RUN_SUBDIR:-.}"
      launch_log="$run_dir/${KR3_RUN_SUBDIR:-.}/launch_$(date +%H%M%S)_$mode.log"
      nohup docker logs -f "$NAME" >"$launch_log" 2>&1 &
      disown
    fi
    echo "$NAME: $pkg/$file ${args[*]}"
    echo "  image $image, level $level, class $class, gpu $([ ${#gpu[@]} -gt 0 ] && echo on || echo 'off (software OpenGL)')"
    echo "  limits $cpus CPUs, $mem RAM$([ "${KR3_RT:-0}" = 1 ] && echo ", real-time scheduling")"
    echo "  data  $run_dir"
    ;;
  run)
    running || { echo "$NAME is not running (scripts/sim.sh launch)"; exit 1; }
    [ $# -ge 1 ] || { echo "usage: scripts/sim.sh run <command...>"; exit 1; }
    # shellcheck disable=SC2046
    docker exec $(container_env) -w /runs "$NAME" bash -c \
      "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && $*"
    ;;
  teleop)
    # Interactive keyboard jogging (cell must run with teleop:=true). Sim time in mode:=gz.
    running || { echo "$NAME is not running (scripts/sim.sh launch mode:=gz teleop:=true rviz:=true)"; exit 1; }
    st=false
    docker inspect -f '{{join .Config.Cmd " "}}' "$NAME" | grep -q "mode:=gz" && st=true
    # shellcheck disable=SC2046
    docker exec -it $(container_env) "$NAME" bash -c \
      "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && \
       ros2 run kr3_tools teleop_keyboard --ros-args -p use_sim_time:=$st $*"
    ;;
  stop)
    running || { echo "$NAME is not running"; exit 0; }
    docker exec "$NAME" pkill -INT -f "ros2 launch" || true
    for _ in $(seq 1 40); do running || break; sleep 1; done
    running && { echo "no clean shutdown after 40 s, stopping"; docker stop "$NAME" >/dev/null; }
    # wait until the name is free: a launch right after stop failed with "name already in use" (C11)
    for _ in $(seq 1 20); do exists || break; sleep 0.5; done
    echo "$NAME stopped"
    ;;
  logs)
    docker logs "$@" "$NAME"
    ;;
  *)
    sed -n '2,8p' "$0"; exit 1
    ;;
esac
