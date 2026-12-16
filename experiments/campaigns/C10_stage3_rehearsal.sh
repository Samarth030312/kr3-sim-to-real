#!/usr/bin/env bash
# Campaign C10 - dress rehearsal of envelope stage 3 at L2 (docs/envelope_stage3.md) before
# krc_files/kr3_rsi60 goes on the KR C4: every application and every fault exactly as the real
# arm will run them, on the identified twin.
#
#   experiments/campaigns/C10_stage3_rehearsal.sh [filter-regex]
#
# L2 settings = the stage-3 cell: RSI starts at CELL_CENTER {-20,-52,95,-9,47,-15}, controller
# AXISCORR +-60 / AXISCORRMON 61 (simulator), driver clamp 60, controller Timeout 10 cycles, twin
# 6 cycles + 3 ms (C08), 25 % speed. Every run prints the simulator's stop reason and late count;
# A lost link or an AXISCORRMON stop shows in the simulator stats (checked in the analysis).
#   E1001-E1005  the five applications (same seeds / parameters as C04 E510-E531)
#   E1011-E1012  operator disarm and silent driver, A1 0.5 rad/s, 5 repeats, return to start
#                (F3 at 0.5 rad/s for the real arm), plus the same on A2 (gravity axis)
#   E1021        an A5 command beyond the 60 deg limit stops at the driver clamp, RSI keeps running
#   E1050        10 min loop jitter on the corrected 1 kHz loop with the twin (P3, gate E)
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RUN="$HERE/../../scripts/experiment.sh"
FILTER="${1:-.}"
declare -a RESULTS=()
run() { local id="$1"; shift; [[ "$id" =~ $FILTER ]] || return 0
  if "$RUN" "$id" "$@"; then RESULTS+=("$id valid"); else RESULTS+=("$id INVALID"); fi; }

STAGE3="max_speed:=0.25 rsi_init:=-20,-52,95,-9,47,-15 rsi_corr_limit:=60 rsi_corr_mon:=61 \
rsi_max_corr_deg:=60 rsi_max_late:=10 rsi_delay_cycles:=6 rsi_lag_ms:=3"
BARE="$STAGE3 auto_arm:=false moveit:=false gripper:=none scene:=false"
READY_BARE="LINK_OK -> SHADOW"
ARM="ros2 run kr3_tools kuka_cli arm --reason 'C10' && sleep 3"
# keep the tool's exit code. The simulator writes kr3_rsi_sim_stats.txt only when it exits (after the
# command), so its stop reason (must be "signal" = normal end) and late count (must be 0) are
# checked per run in the analysis (C10_report.md), not here.
STATS="; exit \$?"
export KR3_RT=1

run "E1001_pick50" --mode rsisim --launch "$STAGE3" --timeout 3600 \
  --hypothesis "stage 3: 50 randomized picks (seed 401) from CELL_CENTER succeed >= 95 %, no AXISCORRMON stop" \
  -- "ros2 run kr3_pick_place pick_place --ros-args -p trials:=50 -p seed:=401 -p hw_mode:=rsisim -p level:=L2 -p report_file:=\$KR3_RUN_DIR/pick_report.json $STATS"
run "E1002_pallet" --mode rsisim --launch "$STAGE3" --timeout 1800 \
  --hypothesis "stage 3: 8 blocks land in their 2x2x2 pallet slots, no AXISCORRMON stop" \
  --app kr3_apps palletizing.launch.xml
run "E1003_conveyor" --mode rsisim --launch "$STAGE3 parts:=8 rows:=2 cols:=2 layers:=2" --timeout 2400 \
  --hypothesis "stage 3: 8 parts from the belt stacked on the pallet, no AXISCORRMON stop" \
  --app kr3_apps conveyor.launch.xml
run "E1004_weld" --mode rsisim --launch "$STAGE3" --timeout 1800 \
  --hypothesis "stage 3: the torch follows every seam within tolerance on the 31 ms twin" \
  --app kr3_apps welding.launch.xml
run "E1005_dispense" --mode rsisim --launch "$STAGE3" --timeout 1800 \
  --hypothesis "stage 3: the nozzle follows the bead path within tolerance on the 31 ms twin" \
  --app kr3_apps dispensing.launch.xml
for joint in a1 a2; do
  n=1; [ $joint = a2 ] && n=3
  run "E101${n}_disarm_${joint}" --mode rsisim --launch "$BARE" --ready "$READY_BARE" --timeout 1200 \
    --hypothesis "operator disarm at 0.5 rad/s ($joint) stops every time, repeats return to the start, excursion < 60 deg" \
    -- "$ARM && ros2 run kr3_tools fault_inject --ros-args -p fault:=disarm -p joint:=joint_$joint -p repeats:=5 -p speed:=0.5 -p travel:=0.5 -p report_file:=\$KR3_RUN_DIR/fault_report.json $STATS"
  run "E101$((n + 1))_watchdog_${joint}" --mode rsisim --launch "$BARE" --ready "$READY_BARE" --timeout 1200 \
    --hypothesis "silent driver at 0.5 rad/s ($joint) is detected every time, repeats return to the start, excursion < 60 deg" \
    -- "$ARM && ros2 run kr3_tools fault_inject --ros-args -p fault:=watchdog -p joint:=joint_$joint -p repeats:=5 -p speed:=0.5 -p travel:=0.5 -p report_file:=\$KR3_RUN_DIR/fault_report.json $STATS"
done
# 64 deg on A5 (47 -> 111 deg, inside the joint limit): the driver must clamp at 60 deg, so the
# controller never sees a correction beyond AXISCORR (expected rc 2 = end error 4 deg, RSI keeps running)
run "E1021_clamp64" --mode rsisim --launch "$BARE" --ready "$READY_BARE" --timeout 900 \
  --hypothesis "a 64 deg A5 command stops at the 60 deg driver clamp (rc 2, end error 4 deg) and RSI keeps running" \
  -- "$ARM && ros2 run kr3_tools fault_inject --ros-args -p fault:=none -p joint:=joint_a5 -p travel:=1.117 -p repeats:=1 -p speed:=0.2 -p accel:=1.0 -p report_file:=\$KR3_RUN_DIR/clamp.json; [ \$? = 2 ]"
run "E1050_jitter10min" --mode rsisim --launch "$BARE" --ready "$READY_BARE" --timeout 1500 \
  --hypothesis "the corrected 1 kHz loop holds p99 period jitter < 1 ms over 10 min on the twin (P3, gate E)" \
  -- "sleep 600 $STATS"
# S8: can a velocity-step profile (H05) separate dead time and lag where the smooth H01 profile
# cannot (C08)? Plant with a known, different split: 2 extra cycles (+4 ms cycle = 12 ms dead time)
# and a 12 ms lag. sysid_from_bag on E1062 must recover ~12 + 12 ms; on E1061 the split is expected
# to be ambiguous (same total). H05 = H01 with sharp accelerations (KR3_H01_SPEEDS v:a), A1-A3.
KNOWN="max_speed:=0.25 auto_arm:=false rsi_delay_cycles:=2 rsi_lag_ms:=12 moveit:=false gripper:=none scene:=false"
H="KR3_DIRECT=1 KR3_H01_AXES='joint_a1 joint_a2 joint_a3' bash /ws/src/kr3_platform/experiments/hil/H01_sysid_axes.sh C10"
run "E1061_H01_known_split" --mode rsisim --launch "$KNOWN" --ready "$READY_BARE" --timeout 2400 \
  --hypothesis "smooth H01 profile on a plant with 12 ms dead time + 12 ms lag: the total is found, the split is ambiguous" \
  -- "KR3_H_OUT=\$KR3_RUN_DIR/h01 $H"
run "E1062_H05_known_split" --mode rsisim --launch "$KNOWN" --ready "$READY_BARE" --timeout 2400 \
  --hypothesis "velocity-step H05 profile on the same plant: sysid recovers 12 ms dead time and 12 ms lag within 3 ms" \
  -- "KR3_H_OUT=\$KR3_RUN_DIR/h05 KR3_H01_SPEEDS='0.1:5.0 0.1:10.0 0.2:10.0' $H"
echo "=== C10 summary"; printf '%s\n' "${RESULTS[@]}"
