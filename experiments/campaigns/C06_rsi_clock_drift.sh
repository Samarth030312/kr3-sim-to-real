#!/usr/bin/env bash
# Campaign C06 - RSI loop vs controller clock drift (found while analysing C05 E610).
#
#   KR3_WS_A=~/.cache/kr3_ws_ab experiments/campaigns/C06_rsi_clock_drift.sh [filter-regex]
#
# The KR C4 sends every 4 ms by its own crystal, the PC's controller_manager sleeps on its own
# clock. If the manager sleeps on a fixed 4 ms grid (update_rate 250), a packet that arrives
# while it sleeps waits for the next tick: on one PC the phase is fixed, with a real controller
# it drifts. A controller that runs fast (ppm > 0) makes the phase sweep through the whole cycle
# every 4 ms / (4 ms * ppm) cycles (20 s at 200 ppm, 80 s at 50 ppm) and produces late replies.
#   A = before commit 94872e8: <param name="update_rate" value="1000"/> in hw_rsisim.launch.xml,
#       which loses against the node-specific 250 Hz of ros2_controllers_rsisim.yaml.
#       Needs a workspace with that launch file: KR3_WS_A (runs are skipped without it).
#   B = config/rsi_loop.yaml (node-specific 1000 Hz): read() always waits for the packet.
#   E620 A  +200 ppm  3 min  shadow       expected: late replies every sweep, p99 near 4 ms
#   E621 B  +200 ppm  3 min  shadow       expected: no late reply, p99 well below 1 ms
#   E622 B  -200 ppm  3 min  shadow       controller slow: expected as E621
#   E623 B   +50 ppm 10 min  total count  realistic crystal, strict Timeout reading: RSI keeps running
#   E624 A   +50 ppm 10 min  total count  expected: RSI stopped (simulator exit 3) within ~13 min
#                                         or close to 10 late replies
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
RUN="$HERE/../../scripts/experiment.sh"
FILTER="${1:-.}"
declare -a RESULTS=()

run() {  # run <A|B> <id> <args...>
  local variant="$1" id="$2"; shift 2
  [[ "$id" =~ $FILTER ]] || return 0
  if [ "$variant" = A ]; then
    [ -n "${KR3_WS_A:-}" ] || { RESULTS+=("$id skipped (no KR3_WS_A)"); return 0; }
    if KR3_WS="$KR3_WS_A" "$RUN" "$id" "$@"; then RESULTS+=("$id valid"); else RESULTS+=("$id INVALID"); fi
  else
    if "$RUN" "$id" "$@"; then RESULTS+=("$id valid"); else RESULTS+=("$id INVALID"); fi
  fi
}

L3="auto_arm:=false rsi_corr_limit:=5 rsi_corr_mon:=6 rsi_max_late:=10 rsi_max_corr_deg:=5"
READY="LINK_OK -> SHADOW"
STATS="cat \$KR3_RUN_DIR/kr3_rsi_sim_stats.txt 2>/dev/null; true"
export KR3_RT=1

run A "E620_drift_A_fast200" --mode rsisim --launch "$L3 rsi_clock_ppm:=200" --ready "$READY" --timeout 600 \
  --hypothesis "A (250 Hz grid), controller 200 ppm fast: late replies once per 20 s phase sweep" -- "sleep 180"
run B "E621_drift_B_fast200" --mode rsisim --launch "$L3 rsi_clock_ppm:=200" --ready "$READY" --timeout 600 \
  --hypothesis "B (1 kHz, read waits for the packet), controller 200 ppm fast: no late reply" -- "sleep 180"
run B "E622_drift_B_slow200" --mode rsisim --launch "$L3 rsi_clock_ppm:=-200" --ready "$READY" --timeout 600 \
  --hypothesis "B, controller 200 ppm slow: no late reply" -- "sleep 180"
run B "E623_drift_B_fast50_total" --mode rsisim --launch "$L3 rsi_clock_ppm:=50 rsi_late_mode:=total" --ready "$READY" --timeout 1200 \
  --hypothesis "B, realistic 50 ppm, all late replies counted: fewer than 10 in 10 min, RSI keeps running" -- "sleep 600"
run A "E624_drift_A_fast50_total" --mode rsisim --launch "$L3 rsi_clock_ppm:=50 rsi_late_mode:=total" --ready "$READY" --timeout 1200 \
  --hypothesis "A, realistic 50 ppm, all late replies counted: late replies accumulate towards the 10 that stop RSI" -- "sleep 600"

echo "=== C06 summary"
printf '%s\n' "${RESULTS[@]}"
