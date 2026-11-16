#!/usr/bin/env bash
# Campaign C05 - L3 rehearsal at L2: tomorrow's first session on the KR C4, step by step, against
# the RSI simulator configured like krc_files/kr3_rsi, plus the link failures the real cell can
# produce. Same commands as on the arm (docs/runbooks/l3_first_session.md).
#
#   experiments/campaigns/C05_l3_rehearsal.sh [filter-regex]
#
# Controller side (kr3_rsi_sim): AXISCORR +-5 deg, AXISCORRMON 6 deg, ETHERNET Timeout 10 cycles,
# 20 s between launch and RSI_ON (the operator confirms the warning). Driver side: envelope
# 5 deg (rsi_max_corr_deg), 90 s first-packet wait, no auto-arm (like mode:=real).
#   E610 shadow 10 min      connected, never armed: the arm must not move; link timing
#   E611 first motion       arm, A1 +-4 deg at 0.05 rad/s, 6 repeats: end error < 0.1 deg
#   E612 envelope           a 7 deg command must stop at the 5 deg envelope (expected FAIL, rc 2)
#   E613 disarm             operator disarm mid-move, 5 repeats
#   E614 watchdog           silent driver mid-move, 5 repeats (0.5 s in simulation, 0.1 s real)
#   E615 driver killed      ros2_control_node killed mid-move (once |A1| > 0.02 rad, scripts/wait_joint.sh;
#                           exact process name, -f would match this shell): stop RSI
#                           after 10 missed cycles (simulator exit 3) and the arm hold
#   E616 soak, total count  30 min back-and-forth, controller clock +50 ppm (C06), stricter Timeout reading (all late
#                           replies of the session count): does a clean link ever trip it?
#   E617 lossy link         1 % of state packets lost (consecutive counting), 20 moves
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RUN="$HERE/../../scripts/experiment.sh"
FILTER="${1:-.}"
declare -a RESULTS=()

run() {  # run <id> <args...>
  local id="$1"; shift
  [[ "$id" =~ $FILTER ]] || return 0
  if "$RUN" "$id" "$@"; then RESULTS+=("$id valid"); else RESULTS+=("$id INVALID"); fi
}

L3="auto_arm:=false max_speed:=0.25 rsi_corr_limit:=5 rsi_corr_mon:=6 rsi_max_late:=10 \
rsi_start_delay_s:=20 rsi_max_corr_deg:=5 rsi_activate_timeout_s:=90"
READY="LINK_OK -> SHADOW"
ARM="ros2 run kr3_tools kuka_cli arm --reason 'C05: T1, zone clear' && sleep 3"
MOVE="ros2 run kr3_tools fault_inject --ros-args -p speed:=0.05 -p accel:=0.5 -p report_file:=\$KR3_RUN_DIR/fault_report.json"
export KR3_RT=1

run "E610_shadow_10min" --mode rsisim --launch "$L3" --ready "$READY" --timeout 900 \
  --hypothesis "connected and never armed for 10 min: the arm does not move and every RSI cycle is answered" \
  -- "sleep 600"
run "E611_first_motion" --mode rsisim --launch "$L3" --ready "$READY" --timeout 900 \
  --hypothesis "A1 moves +-4 deg at 0.05 rad/s and ends within 0.1 deg of every target" \
  -- "$ARM && $MOVE -p fault:=none -p travel:=0.0698 -p repeats:=6"
run "E612_envelope" --mode rsisim --launch "$L3" --ready "$READY" --timeout 900 \
  --hypothesis "a 7 deg command stops at the 5 deg envelope (expected end error 2 deg, rc 2) and RSI keeps running" \
  -- "$ARM && $MOVE -p fault:=none -p travel:=0.1222 -p repeats:=1"
run "E613_disarm" --mode rsisim --launch "$L3" --ready "$READY" --timeout 900 \
  --hypothesis "an operator disarm during a 4 deg move stops the arm every time without drift" \
  -- "$ARM && $MOVE -p fault:=disarm -p travel:=0.0698 -p fault_after:=0.4 -p repeats:=5"
run "E614_watchdog" --mode rsisim --launch "$L3" --ready "$READY" --timeout 900 \
  --hypothesis "a silent driver during a 4 deg move is detected and the arm stops without drift" \
  -- "$ARM && $MOVE -p fault:=watchdog -p travel:=0.0698 -p fault_after:=0.4 -p repeats:=5"
run "E615_driver_killed" --mode rsisim --launch "$L3" --ready "$READY" --timeout 900 \
  --hypothesis "with our driver killed mid-move the controller stops RSI after 10 missed cycles and the arm holds" \
  -- "$ARM && ( $MOVE -p fault:=none -p travel:=0.0698 -p repeats:=1 & ) ; /ws/src/kr3_platform/scripts/wait_joint.sh joint_a1 0.02 30 ; pkill -9 -x ros2_control_no ; sleep 5 ; cat \$KR3_RUN_DIR/kr3_rsi_sim_stats.txt ; true"
run "E616_soak_total_30min" --mode rsisim --launch "$L3 rsi_late_mode:=total rsi_clock_ppm:=50" --ready "$READY" --timeout 2700 \
  --hypothesis "30 min of back-and-forth moves, controller clock 50 ppm fast (C06), never reach 10 late replies in total" \
  -- "$ARM && $MOVE -p fault:=none -p travel:=0.0698 -p repeats:=450"
run "E617_lossy_link" --mode rsisim --launch "$L3 rsi_drop_rate:=0.01" --ready "$READY" --timeout 1500 \
  --hypothesis "with 1 % of state packets lost the moves still end within 0.1 deg and RSI keeps running" \
  -- "$ARM && $MOVE -p fault:=none -p travel:=0.0698 -p repeats:=20"

echo "=== C05 summary"
printf '%s\n' "${RESULTS[@]}"
