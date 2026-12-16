#!/usr/bin/env bash
# One recorded, validated experiment run (principle P6) - the only way data gets into runs/.
#
#   scripts/experiment.sh <EXP_ID> [options] -- <command run inside the cell>
#   scripts/experiment.sh <EXP_ID> [options] --app <pkg> <file.launch.xml> [launch args]
#
# Options
#   --mode mock|gz|rsisim        hardware layer (default mock); level/class follow from it
#   --launch "<args>"            extra cell.launch.xml arguments (e.g. "gripper:=parallel max_speed:=0.25")
#   --ready "<regex>"            log line that means "cell ready" (default: supervisor ARMED)
#   --timeout <s>                whole-run timeout (default 3600)
#   --note "<text>"              free text stored in the ledger
#   --hypothesis "<text>"        what the experiment tests (stored once in experiments.db)
#
# Validity: a run is INVALID when the setup failed (cell never ready, app crashed with an
# exception, timeout) - not when the robot task failed (e.g. a missed grasp is a valid result).
# Invalid runs are flagged in experiments.db with the reason and their files move to
# scratch/invalid/ (not uploaded). Every run gets a line in runs/<class>/<date>/ledger.csv.
#
# Inside the command, $KR3_RUN_DIR is this run's directory (/runs/<EXP_ID>_<HHMMSS>).
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
DATA="${KR3_DATA:-$([ -d /data/kr3 ] && echo /data/kr3 || echo "$HOME/kr3_data")}"
WS="${KR3_WS:-$HOME/.cache/kr3_ws}"

[ $# -ge 2 ] || { sed -n '2,20p' "$0"; exit 1; }
EXP="$1"; shift
[[ "$EXP" =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad experiment id"; exit 1; }
MODE=mock; EXTRA=""; READY='SHADOW -> ARMED|LINK_OK -> ARMED'; TIMEOUT=3600; NOTE=""; APP=()
CMD=""
while [ $# -gt 0 ]; do
  case "$1" in
    --mode) MODE="$2"; shift 2 ;;
    --launch) EXTRA="$2"; shift 2 ;;
    --ready) READY="$2"; shift 2 ;;
    --timeout) TIMEOUT="$2"; shift 2 ;;
    --note) NOTE="$2"; shift 2 ;;
    --hypothesis) export KR3_HYPOTHESIS="$2"; shift 2 ;;
    --app) shift; APP=("$@"); break ;;
    --) shift; CMD="$*"; break ;;
    *) echo "unknown option $1"; exit 1 ;;
  esac
done
[ -n "$CMD" ] || [ ${#APP[@]} -ge 2 ] || { echo "need -- <command> or --app <pkg> <file>"; exit 1; }

case "$MODE" in mock) LEVEL=L0 ;; gz) LEVEL=L1 ;; rsisim) LEVEL=L2 ;; *) echo "mode $MODE not allowed here"; exit 1 ;; esac
# Experiments at L1 run headless: with the Gazebo GUI the real-time factor drops to ~0.17 (ADR-0006).
[ "$MODE" = gz ] && [[ " $EXTRA " != *" gz_gui:="* ]] && EXTRA="$EXTRA gz_gui:=false"
CLASS=sil
DAY="$(date +%F)"; T0="$(date +%H%M%S)"; START_ISO="$(date +%FT%T)"
SUB="${EXP}_${T0}"
DAYDIR="$DATA/runs/$CLASS/$DAY"; RUNDIR="$DAYDIR/$SUB"
mkdir -p "$RUNDIR"
LOG="$RUNDIR/launch.log"
LEDGER="$DAYDIR/ledger.csv"
[ -f "$LEDGER" ] || echo "time,experiment,run_dir,mode,level,git_sha,status,reason,command,note" > "$LEDGER"
export KR3_EXPERIMENT="$EXP" KR3_RUN_SUBDIR="$SUB" KR3_LAUNCH_LOG_BY_CALLER=1

sha="$(git -C "$REPO" rev-parse HEAD)"
if [ -n "$(git -C "$REPO" status --porcelain --untracked-files=no)" ]; then
  [ "${KR3_ALLOW_DIRTY:-0}" = 1 ] || { rmdir "$RUNDIR" 2>/dev/null; echo "uncommitted changes: commit first (results must be reproducible) or KR3_ALLOW_DIRTY=1"; exit 1; }
  sha="$sha-dirty"
fi

lab() {  # kr3_lab inside the image (same paths as on the host)
  docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$DATA:$DATA" -v "$WS/install:/ws/install:ro" \
    "${KR3_IMAGE:-kr3:dev}" bash -c 'source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && /ws/install/kr3_metrics/lib/kr3_metrics/kr3_lab "$@"' _ "$@"
}
csv() { local s="$1"; s="${s//\"/\"\"}"; printf '"%s"' "$s"; }

STATUS=valid; REASON=""; RC=0
echo "=== $EXP ($LEVEL, $MODE) -> $RUNDIR"
if [ ${#APP[@]} -ge 2 ]; then
  "$HERE/sim.sh" launch "${APP[@]}" "mode:=$MODE" $EXTRA >/dev/null || { STATUS=invalid; REASON="launch failed"; }
  WHAT="app ${APP[*]}"
else
  "$HERE/sim.sh" launch "mode:=$MODE" $EXTRA >/dev/null || { STATUS=invalid; REASON="launch failed"; }
  WHAT="$CMD"
fi

if [ "$STATUS" = valid ]; then
  ready=0
  for _ in $(seq 1 120); do
    docker logs kr3-sim >"$LOG" 2>&1 || true
    grep -qE "$READY" "$LOG" && { ready=1; break; }
    grep -qE "process has died" "$LOG" && break
    sleep 2
  done
  [ $ready -eq 1 ] || { STATUS=invalid; REASON="cell not ready within 240 s ($(grep -m1 -oE '\[[a-z_]+-[0-9]+\]: process has died' "$LOG" || echo no ready line))"; }
fi

if [ "$STATUS" = valid ]; then
  if [ -n "$CMD" ]; then
    timeout "$TIMEOUT" "$HERE/sim.sh" run "$CMD" > "$RUNDIR/command.log" 2>&1; RC=$?
    case $RC in
      0|2) ;;                                    # 0 = met its criterion, 2 = valid result below it
      124) STATUS=invalid; REASON="timeout after ${TIMEOUT}s" ;;
      *) STATUS=invalid; REASON="command exit $RC: $( (grep -E '\[ERROR\]' "$RUNDIR/command.log" || grep -v '^\s*$' "$RUNDIR/command.log") | tail -1 | sed -E 's/.*\]: //' | tr -d '\r' | cut -c1-120)" ;;
    esac
  else
    # app launch: wait for the app node to finish (its result line) or die
    end=$((SECONDS + TIMEOUT)); RC=124
    while [ $SECONDS -lt $end ]; do
      docker logs kr3-sim >"$LOG" 2>&1 || true
      if grep -qE '% success, data:|data: /runs' "$LOG"; then RC=0; break; fi
      if grep -qE '\[(palletizing|conveyor_pick|welding|dispensing)-[0-9]+\]: process has died' "$LOG"; then RC=1; break; fi
      sleep 5
    done
    case $RC in
      0) ;;
      124) STATUS=invalid; REASON="timeout after ${TIMEOUT}s" ;;
      *) STATUS=invalid; REASON="app died: $(grep -m1 -E '\[ERROR\] \[(palletizing|conveyor_pick|welding|dispensing)' "$LOG" | sed -E 's/.*\]: //' | cut -c1-120)" ;;
    esac
  fi
fi

"$HERE/sim.sh" stop >/dev/null 2>&1
docker logs kr3-sim >/dev/null 2>&1 || true

# flag every run this experiment created (session + app runs)
DB="$DAYDIR/experiments.db"
if [ -f "$DB" ]; then
  while IFS=$'\t' read -r run_id exp_id _rest; do
    [ "$exp_id" = "$EXP" ] || continue
    lab flag "$DB" "$run_id" "$STATUS" "${REASON:-ok}" >/dev/null
  done < <(lab runs "$DB" "$START_ISO")
fi

if [ "$STATUS" = invalid ]; then
  mkdir -p "$DATA/scratch/invalid/$DAY"
  mv "$RUNDIR" "$DATA/scratch/invalid/$DAY/$SUB"
  RUNDIR="$DATA/scratch/invalid/$DAY/$SUB"
fi
echo "$(date +%T),$EXP,$(csv "$SUB"),$MODE,$LEVEL,$sha,$STATUS,$(csv "$REASON"),$(csv "$WHAT"),$(csv "$NOTE")" >> "$LEDGER"
echo "=== $EXP: $STATUS ${REASON:+($REASON)} -> $RUNDIR"
[ "$STATUS" = valid ]
