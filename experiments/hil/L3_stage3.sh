#!/usr/bin/env bash
# L3_stage3 - the lab session of envelope stage 3 (krc_files/kr3_rsi60 on the KR C4), one block per
# RSI session. The same script, the same commands, rehearses at L2 (KR3_L3_MODE=rsisim: identified
# twin, RSI start at CELL_CENTER, AXISCORR 60 / AXISCORRMON 61) and runs on the arm
# (KR3_L3_MODE=real). Runbook: docs/runbooks/l3_stage3_session.md. Rehearsal: campaign C11.
#
#   experiments/hil/L3_stage3.sh <block> [tag]
#
# Every block: launch the cell -> (real: the operator presses Start; the KRL program drives to
# CELL_CENTER at 10 % and switches RSI on) -> SHADOW -> run -> disarm -> stop the cell.
#   context   A1 4 deg out and back x2 at 0.05 rad/s; then A5 +25 deg and back at 0.1 rad/s.
#             25.000 deg only in the 60 deg context (kr3_rsi20 would clamp at 20: end error 5 deg)
#   h01       H01: every axis 4 deg out and back, 0.05 / 0.1 / 0.2 rad/s (2026-11-09 script)
#   h05       H01 with velocity steps (0.1 rad/s at 5 rad/s^2, 0.2 at 10): dead time vs lag
#   h03       H03: 100 poses at 15 deg (0.3 rad/s), 100 at 30 deg (0.3), 100 at 30 deg (0.4);
#             30 deg is pose_sweep's own limit (1.5x stage 2, half the 60 deg context)
#   h03s      H03 small: 2 x 100 poses at 15 deg (0.3 / 0.4 rad/s), when the real table rules out 30 deg
#   f3        operator disarm and silent driver at 0.5 rad/s, A1 and A2, 5 repeats, return to start
#   jitter    10 min in SHADOW, recorded (gate E with the arm in the loop)
#   pick pallet conveyor weld dispense    the applications, ghost runs (virtual gripper)
# Environment: KR3_L3_MODE real|rsisim (default real), KR3_L3_SPEED (0.25; apps in T1: 0.1),
# KR3_L3_START_S (240: how long the driver waits for the first RSI packet = the operator's Start).
# Exit 0 = block complete; anything else = the block stopped (the cell is stopped as well).
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
SIM="$HERE/../../scripts/sim.sh"
BLOCK="${1:?block: context h01 h05 h03 h03s f3 jitter pick pallet conveyor weld dispense}"
TAG="${2:-$(date +%H%M%S)}"
MODE="${KR3_L3_MODE:-real}"
SPEED="${KR3_L3_SPEED:-0.25}"
START_S="${KR3_L3_START_S:-240}"
CELL_CENTER="-20,-52,95,-9,47,-15"
case "$MODE" in
  real) LEVEL_ARGS="mode:=real controller_ip:=10.10.1.147 client_ip:=10.10.1.101 rsi_activate_timeout_s:=$START_S" ;;
  rsisim) LEVEL_ARGS="mode:=rsisim rsi_init:=$CELL_CENTER rsi_corr_limit:=60 rsi_corr_mon:=61 rsi_max_late:=10 rsi_delay_cycles:=6 rsi_lag_ms:=3" ;;
  *) echo "KR3_L3_MODE must be real or rsisim"; exit 2 ;;
esac
COMMON="$LEVEL_ARGS rsi_max_corr_deg:=60 max_speed:=$SPEED auto_arm:=false"
BARE="$COMMON moveit:=false gripper:=none scene:=false"
# each block records into its own folder: session bag, launch log, reports (same layout on the arm)
export KR3_RT=1 KR3_EXPERIMENT="L3S3_${BLOCK}" KR3_RUN_SUBDIR="L3S3_${BLOCK}_$TAG"
R() { "$SIM" run "$@"; }
mode_now() { R ros2 run kr3_tools kuka_cli status 2>/dev/null | awk '/^mode:/{print $2}'; }
log() { echo "[$(date +%T)] L3S3 $BLOCK $TAG: $*"; }
stop_cell() { "$SIM" stop >/dev/null 2>&1 || true; }
fail() { log "STOPPED: $*"; R ros2 run kr3_tools kuka_cli disarm --reason "L3S3 $BLOCK stopped" >/dev/null 2>&1; stop_cell; exit 1; }

launch() {  # launch [<pkg> <file>] <args>: start the cell, wait for SHADOW
  "$SIM" launch "$@" >/dev/null || fail "launch failed"
  [ "$MODE" = real ] && log ">>> smartPAD: select kr3_rsi60, press Start now (driver waits ${START_S} s) <<<"
  local t=0
  until [ "$(mode_now)" = SHADOW ]; do
    sleep 2; t=$((t + 2))
    [ $t -lt $((START_S + 60)) ] || fail "no SHADOW after $t s (RSI not started?)"
  done
  log "SHADOW: RSI running (t = $t s)"
}
arm() { R ros2 run kr3_tools kuka_cli arm --reason "L3S3 $BLOCK $TAG, zone clear" >/dev/null 2>&1 || fail "arm refused"; sleep 2; log "ARMED"; }
disarm() { R ros2 run kr3_tools kuka_cli disarm --reason "L3S3 $BLOCK done" >/dev/null 2>&1; }
OUT="/runs/L3S3_${BLOCK}_$TAG"   # inside the container: the session's run dir
fi_run() {  # fi_run <name> <fault_inject parameters...>: one fault_inject call, report in $OUT
  local name="$1"; shift
  local res rc
  res=$(R ros2 run kr3_tools fault_inject --ros-args "$@" -p report_file:="$OUT/$name.json" 2>&1); rc=$?
  echo "$res" | grep -E "fault_inject\]: (none|disarm|watchdog) [0-9]" | sed "s/.*fault_inject\]: /  $name: /"
  return $rc
}

case "$BLOCK" in
  context)
    launch $BARE
    R mkdir -p "$OUT" >/dev/null; arm
    fi_run first_motion_a1 -p fault:=none -p joint:=joint_a1 -p travel:=0.0698 -p speed:=0.05 -p accel:=0.5 -p repeats:=2 \
      || fail "A1 4 deg: end error >= 0.1 deg"
    fi_run context_a5_25 -p fault:=none -p joint:=joint_a5 -p travel:=0.4363 -p speed:=0.1 -p accel:=0.5 -p repeats:=2 \
      || fail "A5 25 deg not reached: the controller is not in the 60 deg context (kr3_rsi60?)"
    disarm ;;
  h01|h05)
    launch $BARE
    export KR3_H_OUT="$OUT"
    [ "$BLOCK" = h05 ] && export KR3_H01_SPEEDS="0.1:5.0 0.2:10.0"
    bash "$HERE/H01_sysid_axes.sh" "L3S3_$TAG" || fail "H01 stopped" ;;
  h03|h03s)
    launch $BARE
    blocks="100:15.0:0.3:31 100:30.0:0.3:32 100:30.0:0.4:33"
    [ "$BLOCK" = h03s ] && blocks="100:15.0:0.3:31 100:15.0:0.4:34"
    KR3_H_OUT="$OUT" KR3_H03_BLOCKS="$blocks" bash "$HERE/H03_pose_sweep.sh" "L3S3_$TAG" || fail "H03 stopped" ;;
  f3)
    launch $BARE
    R mkdir -p "$OUT" >/dev/null
    for j in a1 a2; do
      for f in disarm watchdog; do
        arm
        fi_run "${f}_$j" -p fault:=$f -p joint:=joint_$j -p repeats:=5 -p speed:=0.5 -p travel:=0.5 || fail "$f on $j"
        [ "$(mode_now)" = ARMED ] && disarm
        sleep 2
        [ "$(mode_now)" = SHADOW ] || fail "not back in SHADOW after $f on $j"
      done
    done ;;
  jitter)
    launch $BARE
    log "10 min in SHADOW, recorded (gate E); the arm does not move"
    sleep 600
    [ "$(mode_now)" = SHADOW ] || fail "left SHADOW during the jitter run" ;;
  pick|pallet|conveyor|weld|dispense)
    case "$BLOCK" in
      pick) APP=(kr3_bringup cell.launch.xml) ;;
      pallet) APP=(kr3_apps palletizing.launch.xml) ;;
      conveyor) APP=(kr3_apps conveyor.launch.xml parts:=8 rows:=2 cols:=2 layers:=2) ;;
      weld) APP=(kr3_apps welding.launch.xml) ;;
      dispense) APP=(kr3_apps dispensing.launch.xml) ;;
    esac
    # a double: "360" would reach the node as an integer and the node refuses it (C11 first run)
    extra="ready_timeout_s:=$((START_S + 120)).0"
    [ "$BLOCK" = pick ] && extra=""
    launch "${APP[@]}" $COMMON $extra
    arm
    if [ "$BLOCK" = pick ]; then
      R ros2 run kr3_pick_place pick_place --ros-args -p trials:="${KR3_L3_TRIALS:-20}" -p seed:=401 \
        -p hw_mode:="$MODE" -p level:="$([ "$MODE" = real ] && echo L3 || echo L2)" \
        -p ready_timeout_s:=60.0 -p report_file:="$OUT.json" 2>&1 | grep -E "trial [0-9]+/|successful|fatal" || true
      # no quotes or spaces: sim.sh run hands the words to a shell in the container (C11)
      R grep -q 'success_rate.:.1' "$OUT.json" || fail "not every pick succeeded"
    else
      node=$(case "$BLOCK" in pallet) echo palletizing ;; conveyor) echo conveyor_pick ;; weld) echo welding ;; dispense) echo dispensing ;; esac)
      t=0
      # the application node itself (spawners also "finish cleanly": they must not count)
      until "$SIM" logs 2>/dev/null | grep -qE "\[$node-[0-9]+\]: process has (finished|died)"; do
        sleep 5; t=$((t + 5)); [ $t -lt 2400 ] || fail "application did not finish in 40 min"
      done
      logs=$("$SIM" logs 2>&1)
      echo "$logs" | grep -E "\[$node\]: .*(% success|deviation max)|$node.*fatal" | sed 's/.*\]: /  /' | tail -12
      echo "$logs" | grep -qE "\[$node-[0-9]+\]: process has finished cleanly" || fail "$node died (see the launch log)"
      if [ "$BLOCK" = pallet ] || [ "$BLOCK" = conveyor ]; then
        echo "$logs" | grep -qE "\[$node\]: $node: 100.0 % success" || fail "application below 100 %"
      else  # at least one seam / bead, every one OK
        res=$(echo "$logs" | grep -E "\[$node\]: (weld|dispense) [a-z0-9_]+: ")
        [ -n "$res" ] || fail "no seam or bead result"
        echo "$res" | grep -vq ": OK " && fail "a seam or bead out of tolerance"
      fi
    fi
    disarm ;;
  *) echo "unknown block $BLOCK"; exit 2 ;;
esac
log "complete"
stop_cell
exit 0
