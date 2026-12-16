#!/usr/bin/env bash
# Campaign C09 - the corrected twin at L1 and L2 on the real arm's own commands (P4 gate).
# The real sessions of 2026-11-09 are replayed command for command: same scripts, same seeds, same
# start position (HOME). L1 = Gazebo with the identified servo (31 ms, ros2_controllers_gz.yaml),
# L2 = RSI simulator with the identified twin (rsi_delay_cycles:=6 rsi_lag_ms:=3).
#   E90x  H01: every axis 4 deg out and back, 0.05 / 0.1 / 0.2 rad/s, 4 repeats  (real session 1)
#   E91x  H03: 2 x 150 random poses +-4 deg, 0.15 / 0.3 rad/s, seeds 1, 2         (real session 3)
#   E92x  H04 steps 3-4: 2 x 100 random poses +-18 deg, 0.2 / 0.3 rad/s, seeds 11, 12 (real session 4)
# x = 1: L1, x = 2: L2. Analysis (sysid_from_bag fit on the sim bag, --eval of that fit on the
# real bag, tracking_from_bag) in experiments/campaigns/C09_report.md.
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RUN="$HERE/../../scripts/experiment.sh"
FILTER="${1:-.}"
declare -a RESULTS=()
run() { local id="$1"; shift; [[ "$id" =~ $FILTER ]] || return 0
  if "$RUN" "$id" "$@"; then RESULTS+=("$id valid"); else RESULTS+=("$id INVALID"); fi; }

COMMON="auto_arm:=false max_speed:=0.25"
L2="$COMMON rsi_delay_cycles:=6 rsi_lag_ms:=3 rsi_max_late:=10 rsi_corr_limit:=60 rsi_corr_mon:=61 rsi_max_corr_deg:=60"
READY_L1="LINK_OK -> SHADOW"
READY_L2="LINK_OK -> SHADOW"
# The H scripts run inside the cell container (KR3_DIRECT=1) and write to $KR3_RUN_DIR via OUT.
H01="KR3_DIRECT=1 KR3_H_OUT=\$KR3_RUN_DIR/h01 bash /ws/src/kr3_platform/experiments/hil/H01_sysid_axes.sh C09"
H03="KR3_DIRECT=1 KR3_H_OUT=\$KR3_RUN_DIR/h03 bash /ws/src/kr3_platform/experiments/hil/H03_pose_sweep.sh C09"
H04="KR3_DIRECT=1 KR3_H_OUT=\$KR3_RUN_DIR/h04 KR3_H03_BLOCKS='100:18.0:0.2:11 100:18.0:0.3:12' bash /ws/src/kr3_platform/experiments/hil/H03_pose_sweep.sh C09"
export KR3_RT=1

run "E901_H01_L1" --mode gz --launch "$COMMON" --ready "$READY_L1" --timeout 2400 \
  --hypothesis "L1 with the identified 31 ms servo replays real session 1 (H01) with lag 30-32 ms" -- "$H01"
run "E902_H01_L2" --mode rsisim --launch "$L2" --ready "$READY_L2" --timeout 2400 \
  --hypothesis "the L2 twin (6 cycles + 3 ms) replays real session 1 (H01) with dead time 30-32 ms" -- "$H01"
run "E911_H03_L1" --mode gz --launch "$COMMON" --ready "$READY_L1" --timeout 2400 \
  --hypothesis "L1 replays real session 3 (H03, seeds 1/2); its fitted model predicts the real arm within 0.01 deg RMS" -- "$H03"
run "E912_H03_L2" --mode rsisim --launch "$L2" --ready "$READY_L2" --timeout 2400 \
  --hypothesis "L2 twin replays real session 3 (H03, seeds 1/2); its fitted model predicts the real arm within 0.01 deg RMS" -- "$H03"
run "E921_H04_L1" --mode gz --launch "$COMMON" --ready "$READY_L1" --timeout 3000 \
  --hypothesis "L1 replays real session 4 (H04 poses +-18 deg, seeds 11/12) within 0.01 deg RMS" -- "$H04"
run "E922_H04_L2" --mode rsisim --launch "$L2" --ready "$READY_L2" --timeout 3000 \
  --hypothesis "L2 twin replays real session 4 (H04 poses +-18 deg, seeds 11/12) within 0.01 deg RMS" -- "$H04"
echo "=== C09 summary"; printf '%s\n' "${RESULTS[@]}"
