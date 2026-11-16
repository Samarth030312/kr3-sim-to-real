#!/usr/bin/env bash
# Campaign C03 - fault injection: how the cell stops when something goes wrong mid-motion, on
# L0, L1 and L2 with the same command (kr3_tools/fault_inject). Safety evidence before the
# controller goes in the loop: stop time, stop distance and drift per level.
#
#   experiments/campaigns/C03_faults.sh [filter-regex]
#
# E410 disarm:   the operator requests SHADOW while A1 moves at 0.5 rad/s (5.4 % of the
#                datasheet 530 deg/s, 18 % of the 2.77 rad/s planning limit, inside the 25 % limit);
#                the supervisor deactivates the trajectory controller.
# E411 watchdog: the driver goes silent (joint_state_broadcaster off) at the same speed; the
#                supervisor must raise FAULT within its watchdog timeout (0.5 s).
# 5 repeats each, alternating direction. L1 includes the 40 ms Gazebo servo lag (ADR-0007).
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RUN="$HERE/../../scripts/experiment.sh"
FILTER="${1:-.}"
SPEED=0.25
declare -a RESULTS=()

run() {  # run <id> <args...>
  local id="$1"; shift
  [[ "$id" =~ $FILTER ]] || return 0
  if "$RUN" "$id" "$@"; then RESULTS+=("$id valid"); else RESULTS+=("$id INVALID"); fi
}

time_args() {  # L1 runs on simulation time
  [ "$1" = gz ] && echo "-p use_sim_time:=true"
}

for mode in mock gz rsisim; do
  case $mode in mock) L=L0 ;; gz) L=L1 ;; rsisim) L=L2 ;; esac
  for fault in disarm watchdog; do
    case $fault in disarm) id=E410 ;; watchdog) id=E411 ;; esac
    run "${id}_${fault}_${L}" --mode $mode --timeout 1200 \
      --launch "max_speed:=$SPEED moveit:=false gripper:=none scene:=false" \
      --hypothesis "after a $fault fault mid-motion (A1 at 0.5 rad/s) the cell stops every time, within bounded time and distance, without drift" \
      -- "ros2 run kr3_tools fault_inject --ros-args -p fault:=$fault -p repeats:=5 -p speed:=0.5 $(time_args $mode) -p report_file:=\$KR3_RUN_DIR/fault_report.json"
  done
done

echo "=== C03 summary"
printf '%s\n' "${RESULTS[@]}"
