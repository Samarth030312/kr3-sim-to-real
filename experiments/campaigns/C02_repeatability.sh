#!/usr/bin/env bash
# Campaign C02 - repeatability: every application at L0, L1 and L2, three times each, so every
# result comes with a spread instead of a single sample (C01 ran each once).
#
#   experiments/campaigns/C02_repeatability.sh [filter-regex]       e.g. 'pick' or 'L1'
#
# pick-and-place: 3 seeds x 50 randomized trials (seeds 301-303, new poses, not C01's 210).
# palletizing, conveyor, welding, dispensing are deterministic jobs: 3 identical repeats, which
# measures run-to-run spread from physics (L1), timing and scheduling (all levels).
# Same parameters on every level; 25 % speed. Experiment ids end in _r1.._r3 (pick: the seed).
# Analysis: per app and level, mean and spread of success, cycle time, place/path error and
# tracking lag (kr3_metrics/tracking_from_bag); L1 tracking is a 40 ms servo lag (ADR-0007).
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
  for k in 1 2 3; do
    seed=$((300 + k))
    run "E310_pick50_${L}_s${seed}" --mode $mode --launch "max_speed:=$SPEED" --timeout 3600 \
      --hypothesis "50 randomized pick-and-place trials succeed >= 95 % at 25 % speed, any seed" \
      -- "ros2 run kr3_pick_place pick_place --ros-args -p trials:=50 -p seed:=$seed $(level_args $mode) -p report_file:=\$KR3_RUN_DIR/pick_report.json"
    run "E320_pallet_${L}_r$k" --mode $mode --launch "max_speed:=$SPEED" --timeout 1800 \
      --hypothesis "8 blocks land in their 2x2x2 pallet slots on every repeat" \
      --app kr3_apps palletizing.launch.xml
    run "E321_conveyor_${L}_r$k" --mode $mode --launch "max_speed:=$SPEED parts:=8 rows:=2 cols:=2 layers:=2" --timeout 2400 \
      --hypothesis "8 parts from the belt are picked and stacked on the 2x2x2 pallet on every repeat" \
      --app kr3_apps conveyor.launch.xml
    run "E330_weld_${L}_r$k" --mode $mode --launch "max_speed:=$SPEED" --timeout 1800 \
      --hypothesis "the torch follows every seam within tolerance on every repeat" \
      --app kr3_apps welding.launch.xml
    run "E331_dispense_${L}_r$k" --mode $mode --launch "max_speed:=$SPEED" --timeout 1800 \
      --hypothesis "the nozzle follows the bead path within tolerance on every repeat" \
      --app kr3_apps dispensing.launch.xml
  done
done

echo "=== C02 summary"
printf '%s\n' "${RESULTS[@]}"
