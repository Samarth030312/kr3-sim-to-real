#!/usr/bin/env bash
# Campaign C07 - rehearsal of envelope stage 2 (krc_files/kr3_rsi20: AXISCORR +-20 deg, AXISCORRMON
# 21 deg) at L2 before it is deployed on the KR C4. Driver envelope 20 deg, twin lag set near the
# real arm's (H01/H03 2026-11-09: tau ~30 ms -> lag 16 ms + 4 cycles here).
#   E700 every axis 18 deg out and back at 0.2 rad/s: end error < 0.1 deg, no clamp, RSI keeps running
#   E701 100 random multi-axis poses within +-18 deg at 0.2 rad/s: PASS, no clamp
#   E702 a 22 deg A1 command stops at the 20 deg envelope (expected rc 2, end error 2 deg), RSI keeps running
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RUN="$HERE/../../scripts/experiment.sh"
FILTER="${1:-.}"
declare -a RESULTS=()
run() { local id="$1"; shift; [[ "$id" =~ $FILTER ]] || return 0
  if "$RUN" "$id" "$@"; then RESULTS+=("$id valid"); else RESULTS+=("$id INVALID"); fi; }
L3="auto_arm:=false max_speed:=0.25 rsi_corr_limit:=20 rsi_corr_mon:=21 rsi_max_late:=10 rsi_max_corr_deg:=20 \
rsi_lag_ms:=16 rsi_delay_cycles:=4"
READY="LINK_OK -> SHADOW"
ARM="ros2 run kr3_tools kuka_cli arm --reason 'C07' && sleep 3"
FI="ros2 run kr3_tools fault_inject --ros-args -p fault:=none -p speed:=0.2 -p accel:=1.0"
# STATS keeps the tool's exit code (an aborted tool must make the run INVALID, C07 first run: E701
# aborted on a parameter type and still counted as valid); STATS_EXPECTED_FAIL only for E702.
STATS="; rc=\$?; cat \$KR3_RUN_DIR/kr3_rsi_sim_stats.txt 2>/dev/null | grep -E 'stop_reason|late_or'; exit \$rc"
STATS_EXPECTED_FAIL="; cat \$KR3_RUN_DIR/kr3_rsi_sim_stats.txt 2>/dev/null | grep -E 'stop_reason|late_or'; true"
AXES=""; for j in 1 2 3 4 5 6; do AXES="$AXES && $FI -p joint:=joint_a$j -p travel:=0.3142 -p repeats:=2 -p report_file:=\$KR3_RUN_DIR/a$j.json"; done
export KR3_RT=1
run "E700_axes18" --mode rsisim --launch "$L3" --ready "$READY" --timeout 900 \
  --hypothesis "every axis 18 deg out and back ends within 0.1 deg, nothing clamped, RSI keeps running" \
  -- "$ARM $AXES $STATS"
run "E701_poses18" --mode rsisim --launch "$L3" --ready "$READY" --timeout 900 \
  --hypothesis "100 random multi-axis poses within 18 deg pass, nothing clamped" \
  -- "$ARM && ros2 run kr3_tools pose_sweep --ros-args -p poses:=100 -p amp_deg:=18.0 -p speed:=0.2 -p seed:=7 -p report_file:=\$KR3_RUN_DIR/poses.json $STATS"
run "E702_envelope22" --mode rsisim --launch "$L3" --ready "$READY" --timeout 900 \
  --hypothesis "a 22 deg command stops at the 20 deg envelope (rc 2, end error 2 deg) and RSI keeps running" \
  -- "$ARM && $FI -p joint:=joint_a1 -p travel:=0.3840 -p repeats:=1 -p report_file:=\$KR3_RUN_DIR/env.json $STATS_EXPECTED_FAIL"
echo "=== C07 summary"; printf '%s\n' "${RESULTS[@]}"
