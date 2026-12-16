#!/usr/bin/env bash
# H03 - random multi-axis poses inside the RSI envelope, all six axes moving together (P4 data:
# coupled motion, changing gravity load on A2/A3). One RSI session, same script at L2 and L3.
#
#   experiments/hil/H03_pose_sweep.sh [tag]        (the cell must be up and in SHADOW)
#
# Blocks: KR3_H03_BLOCKS="poses:amp_deg:speed:seed ..." (default 150 poses at 4 deg, 0.15 rad/s,
# then 150 at 0.3 rad/s). amp_deg must stay below the driver envelope (5 deg at L3 today).
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
SIM="$HERE/../../scripts/sim.sh"
TAG="${1:-$(date +%H%M%S)}"
OUT="${KR3_H_OUT:-/runs/H03_$TAG}"  # KR3_H_OUT: campaigns write into their run dir
BLOCKS="${KR3_H03_BLOCKS:-150:4.0:0.15:1 150:4.0:0.3:2}"
R() { if [ -n "${KR3_DIRECT:-}" ]; then "$@"; else "$SIM" run "$@"; fi; }
status() { R ros2 run kr3_tools kuka_cli status 2>/dev/null | awk '/^mode:/{print $2}'; }
[ "$(status)" = SHADOW ] || { echo "H03: cell not in SHADOW (is the session up?)"; exit 2; }
R mkdir -p "$OUT" >/dev/null
echo "H03 $TAG: blocks [$BLOCKS] -> $OUT"
fail=0
for b in $BLOCKS; do
  IFS=: read -r n amp v seed <<< "$b"; block="n${n}_a${amp}_v${v}_s${seed}"
  R ros2 run kr3_tools kuka_cli arm --reason "H03 $TAG $block" >/dev/null 2>&1 || { echo "$block: arm refused"; fail=1; break; }
  sleep 1
  res=$(R ros2 run kr3_tools pose_sweep --ros-args -p poses:="$n" -p amp_deg:="$amp" -p speed:="$v" \
        -p seed:="$seed" -p report_file:="$OUT/$block.json" 2>&1)
  rc=$?
  R ros2 run kr3_tools kuka_cli disarm --reason "H03 $block done" >/dev/null 2>&1
  echo "$block: rc $rc, $(echo "$res" | grep -E '^pose_sweep:' | cut -d: -f2-)"
  [ "$rc" = 0 ] || { echo "$res" | grep -E "FAILED|rror" | head -3; fail=1; break; }
  [ "$(status)" = SHADOW ] || { echo "H03: left SHADOW after $block - stop"; fail=1; break; }
done
echo "H03 $TAG: $([ $fail = 0 ] && echo complete || echo STOPPED)"
exit $fail
