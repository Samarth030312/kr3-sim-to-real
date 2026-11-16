#!/usr/bin/env bash
# C04 figures: tables (CSV) and SVG figures from the campaign's own reports, so every figure
# names its data. Run after C04_sil_verification.sh (and tracking_from_bag on E212/E213).
#
#   experiments/campaigns/C04_figures.sh [day=2026-11-08]
#
# Writes docs/figures/C04_*.csv and docs/figures/C04_*.svg. Needs jq and the built workspace
# (kr3_plot runs in the image, like every other tool).
set -euo pipefail
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
DAY="${1:-2026-11-08}"
D="${KR3_DATA:-$([ -d /data/kr3 ] && echo /data/kr3 || echo "$HOME/kr3_data")}/runs/sil/$DAY"
OUT="$REPO/docs/figures"; mkdir -p "$OUT"
WS="${KR3_WS:-$HOME/.cache/kr3_ws}"

run_dir() { ls -d "$D"/"$1"_[0-9]* 2>/dev/null | tail -1; }   # newest run of an experiment id
plot() {  # plot <kind> <name> <title> <x label> <y label> <caption>
  docker run --rm --user "$(id -u):$(id -g)" -v "$OUT:$OUT" -v "$WS/install:/ws/install:ro" "${KR3_IMAGE:-kr3:dev}" \
    bash -c 'source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && /ws/install/kr3_metrics/lib/kr3_metrics/kr3_plot "$@"' \
    _ "$1" "$OUT/$2.svg" "$3" "$4" "$5" "$OUT/$2.csv" "$6"
}
cycles() {  # per-part cycle times [s] as the application measured them (pick to place, node clock)
  jq -r '.report.cycles[].cycle_time_s' "$1"/*_summary.json
}

# 1. conveyor cycle per part: C02 L1 (wall clock) against C04 L0/L1/L2 (L1 on simulated time, #21)
c02=$(run_dir E321_conveyor_L1_r1)
{
  echo "part,L0,L1 before #24 (C02; wall clock),L1,L2"
  paste -d, <(seq 1 8) <(cycles "$(run_dir E521_conveyor_L0)") <(cycles "$c02") \
    <(cycles "$(run_dir E521_conveyor_L1)") <(cycles "$(run_dir E521_conveyor_L2)")
} > "$OUT/C04_conveyor_cycles.csv"
plot line C04_conveyor_cycles "Conveyor: cycle time per part" "part" "cycle time [s]" \
  "C02 E321 r1 vs C04 E521; report.cycles[].cycle_time_s in conveyor_pick_summary.json"

# 2. operator disarm mid-motion: stop distance and stop time per level (5 repeats, A1 at 0.5 rad/s)
for what in time distance; do
  {
    if [ $what = time ]; then echo "level,stop time mean [ms],stop time max [ms]"; else echo "level,stop distance mean [deg],stop distance max [deg]"; fi
    for L in L0 L1 L2; do
      jq -r --arg L "$L" --arg w $what '[.repeats[]] | (if $w == "time" then map(.stop_time_s * 1000) else map(.stop_distance_deg) end) as $x | "\($L),\($x | add / length),\($x | max)"' \
        "$(run_dir E540_disarm_$L)/fault_report.json"
    done
  } > "$OUT/C04_disarm_$what.csv"
done
plot bar C04_disarm_time "Operator disarm while A1 moves at 0.5 rad/s: stop time" "level" "stop time [ms]" \
  "C04 E540, 5 repeats per level; fault_report.json"
plot bar C04_disarm_distance "Operator disarm while A1 moves at 0.5 rad/s: stop distance" "level" "stop distance [deg]" \
  "C04 E540, 5 repeats per level; fault_report.json"

# 3. silent driver: detection time and travel per level
{
  echo "level,detection mean [s],detection max [s],travel mean [deg],travel max [deg]"
  for L in L0 L1 L2; do
    jq -r --arg L "$L" '[.repeats[]] | "\($L),\(map(.stop_time_s) | add / length),\(map(.stop_time_s) | max),\(map(.stop_distance_deg) | add / length),\(map(.stop_distance_deg) | max)"' \
      "$(run_dir E541_watchdog_$L)/fault_report.json"
  done
} > "$OUT/C04_watchdog.csv"

# 4. process paths: deviation RMS per path and level
{
  echo "path,L0,L1,L2"
  for p in seam_1_line_x seam_2_line_y seam_3_arc; do
    printf '%s' "$p"
    for L in L0 L1 L2; do
      printf ',%s' "$(jq -r --arg p "$p" '.paths[] | select(.id == $p) | .deviation.rms_mm' "$(run_dir E530_weld_$L)/welding_summary.json")"
    done
    echo
  done
  printf 'glue_rectangle'
  for L in L0 L1 L2; do
    printf ',%s' "$(jq -r '.paths[0].deviation.rms_mm' "$(run_dir E531_dispense_$L)/dispensing_summary.json")"
  done
  echo
} > "$OUT/C04_path_deviation.csv"
plot bar C04_path_deviation "Welding and dispensing: path deviation RMS" "path" "deviation RMS [mm]" \
  "C04 E530/E531; welding_summary.json, dispensing_summary.json"

# 5. L1 servo model (ADR-0007): tracking RMS per joint, E212 (Gazebo default, 40 ms) vs E213 (8 ms)
R="${KR3_DATA:-$([ -d /data/kr3 ] && echo /data/kr3 || echo "$HOME/kr3_data")}/reports"
{
  echo "joint,E212 Gazebo default (tau 39.8 ms),E213 servo model (tau 7.99 ms)"
  join -t, <(grep "^joint_" "$R/E212_pick50_L1_gain05_lag.csv" | grep -v ",0,0.000," | cut -d, -f1,5 | sort) \
           <(grep "^joint_" "$R/E213_pick50_L1_servo_lag.csv" | grep -v ",0,0.000," | cut -d, -f1,5 | sort) | sed 's/joint_//'
} > "$OUT/C04_servo_lag.csv"
plot bar C04_servo_lag "L1 tracking error RMS while moving, 50 picks (seed 210)" "joint" "tracking RMS [deg]" \
  "E212 vs E213; tracking_from_bag on the session bags (A4 does not move in these picks)"

echo "figures in $OUT:"; ls "$OUT"/C04_*
