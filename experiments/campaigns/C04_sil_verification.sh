#!/usr/bin/env bash
# Campaign C04 - SIL verification after the 2026-11-08 review (PR #24): every application and
# both injected faults at L0, L1 and L2 on one commit, plus the L1 servo-model evidence run.
#
#   experiments/campaigns/C04_sil_verification.sh [filter-regex]       e.g. 'L1' or 'E41'
#
# What changed since C01-C03 and is verified here:
#   - L1 world kr3_cell.sdf (explicit physics, local g = 9.788 m/s^2) instead of empty.sdf
#   - applications, conveyor belt and cycle times on simulated time at L1 (#21)
#   - scene bridge announces a rest pose only once MoveIt holds it (#17)
#   - path deviation only against a reference path; speed at a disarm from samples before it (#23)
#   - trajectories must end at rest (#13)
# E213: E212's command (50 trials, seed 210) on the explicit L1 servo model (ADR-0007): the
# before/after evidence for the 40 ms -> 8 ms servo lag.
# Same parameters on every level; 25 % speed; A1 at 0.5 rad/s for the faults.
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

level_args() {  # mode -> pick_place parameters for that level
  case "$1" in
    mock) echo "-p hw_mode:=mock -p level:=L0" ;;
    gz) echo "-p hw_mode:=gz -p level:=L1 -p use_sim_time:=true" ;;
    rsisim) echo "-p hw_mode:=rsisim -p level:=L2" ;;
  esac
}

time_args() {  # L1 runs on simulation time
  [ "$1" = gz ] && echo "-p use_sim_time:=true"
}

run "E213_pick50_L1_servo" --mode gz --launch "max_speed:=$SPEED" --timeout 3600 \
  --hypothesis "with the explicit L1 servo model the fitted lag is ~8 ms (was 40 ms in E212) and all 50 seed-210 picks succeed" \
  -- "ros2 run kr3_pick_place pick_place --ros-args -p trials:=50 -p seed:=210 $(level_args gz) -p report_file:=\$KR3_RUN_DIR/pick_report.json"

for mode in mock gz rsisim; do
  case $mode in mock) L=L0 ;; gz) L=L1 ;; rsisim) L=L2 ;; esac
  run "E510_pick50_${L}" --mode $mode --launch "max_speed:=$SPEED" --timeout 3600 \
    --hypothesis "50 randomized pick-and-place trials (seed 401) succeed >= 95 %" \
    -- "ros2 run kr3_pick_place pick_place --ros-args -p trials:=50 -p seed:=401 $(level_args $mode) -p report_file:=\$KR3_RUN_DIR/pick_report.json"
  run "E520_pallet_${L}" --mode $mode --launch "max_speed:=$SPEED" --timeout 1800 \
    --hypothesis "8 blocks land in their 2x2x2 pallet slots" \
    --app kr3_apps palletizing.launch.xml
  run "E521_conveyor_${L}" --mode $mode --launch "max_speed:=$SPEED parts:=8 rows:=2 cols:=2 layers:=2" --timeout 2400 \
    --hypothesis "8 parts from the belt are stacked on the pallet; cycle times flat (simulated time at L1), no rest timeouts" \
    --app kr3_apps conveyor.launch.xml
  run "E530_weld_${L}" --mode $mode --launch "max_speed:=$SPEED" --timeout 1800 \
    --hypothesis "the torch follows every seam within tolerance" \
    --app kr3_apps welding.launch.xml
  run "E531_dispense_${L}" --mode $mode --launch "max_speed:=$SPEED" --timeout 1800 \
    --hypothesis "the nozzle follows the bead path within tolerance" \
    --app kr3_apps dispensing.launch.xml
  for fault in disarm watchdog; do
    case $fault in disarm) id=E540 ;; watchdog) id=E541 ;; esac
    run "${id}_${fault}_${L}" --mode $mode --timeout 1200 \
      --launch "max_speed:=$SPEED moveit:=false gripper:=none scene:=false" \
      --hypothesis "after a $fault fault mid-motion (A1 at 0.5 rad/s) the cell stops every time, within bounded time and distance, without drift" \
      -- "ros2 run kr3_tools fault_inject --ros-args -p fault:=$fault -p repeats:=5 -p speed:=0.5 $(time_args $mode) -p report_file:=\$KR3_RUN_DIR/fault_report.json"
  done
done

# E550: P3 / L3 gate E pre-check on this PC. The L2 driver runs the same 4 ms RSI loop the KR C4
# will drive; 10 min with real-time capabilities (KR3_RT=1) on the stock PREEMPT_DYNAMIC kernel.
# The recorder's joint_states statistics (arrival and header stamps) are the result.
KR3_RT=1 run "E550_jitter10min_L2" --mode rsisim --timeout 1500 \
  --launch "max_speed:=$SPEED moveit:=false gripper:=none scene:=false" \
  --hypothesis "the 4 ms loop holds p99 period jitter < 1 ms over 10 min on the cell PC (P3 gate)" \
  -- "sleep 600"

echo "=== C04 summary"
printf '%s\n' "${RESULTS[@]}"
