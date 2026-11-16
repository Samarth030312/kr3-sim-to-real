#!/usr/bin/env bash
# Campaign C01 - SIL baseline: every application at L0 (mock), L1 (Gazebo physics) and L2 (RSI
# protocol simulator), same seeds and parameters on every level, so results pair up run by run.
#
#   experiments/campaigns/C01_sil_baseline.sh [filter-regex]     e.g. 'pick' or 'L1'
#
# Gates addressed: P2 (same launch at L0/L1/L2, only `mode` changes), P5-sim (>= 95 % of 200
# randomized picks at L1). Speed 25 % of the supervisor limit for all motion experiments.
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

for mode in mock gz rsisim; do
  case $mode in mock) L=L0 ;; gz) L=L1 ;; rsisim) L=L2 ;; esac

  # E210: randomized single-object pick-and-place, 200 trials (P5 gate counts at L1)
  run "E210_pick200_$L" --mode $mode --launch "max_speed:=$SPEED" --timeout 10800 \
    --hypothesis "200 randomized pick-and-place trials (seed 210) succeed >= 95 % at 25 % speed" \
    -- "ros2 run kr3_pick_place pick_place --ros-args -p trials:=200 -p seed:=210 $(level_args $mode) -p report_file:=\$KR3_RUN_DIR/pick_report.json"

  # E220: palletizing 2x2x2 (stacking: physical at L1)
  run "E220_pallet_$L" --mode $mode --launch "max_speed:=$SPEED" --timeout 1800 \
    --hypothesis "8 blocks land in their 2x2x2 pallet slots (xy and layer height)" \
    --app kr3_apps palletizing.launch.xml

  # E221: conveyor picking, 8 parts onto the 2x2x2 output pallet (parts <= rows*cols*layers)
  run "E221_conveyor_$L" --mode $mode --launch "max_speed:=$SPEED parts:=8 rows:=2 cols:=2 layers:=2" --timeout 2400 \
    --hypothesis "8 parts arriving on the belt are picked and stacked on the 2x2x2 pallet" \
    --app kr3_apps conveyor.launch.xml

  # E230 / E231: process paths (torch / nozzle path deviation)
  run "E230_weld_$L" --mode $mode --launch "max_speed:=$SPEED" --timeout 1800 \
    --hypothesis "the torch follows every seam (lines, arcs, weave) within tolerance" \
    --app kr3_apps welding.launch.xml
  run "E231_dispense_$L" --mode $mode --launch "max_speed:=$SPEED" --timeout 1800 \
    --hypothesis "the nozzle follows every bead path within tolerance" \
    --app kr3_apps dispensing.launch.xml
done

echo "=== C01 summary"
printf '%s\n' "${RESULTS[@]}"
