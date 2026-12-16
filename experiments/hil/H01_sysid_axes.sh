#!/usr/bin/env bash
# H01 - axis identification inside the +-5 deg RSI envelope (P4 data), one RSI session.
#
#   experiments/hil/H01_sysid_axes.sh [tag]        (the cell must be up and in SHADOW)
#
# Same script at L2 (scripts/sim.sh launch mode:=rsisim ...) and at L3 (mode:=real): the L2 run is
# the twin of the L3 run, block for block. Every block: one axis, trapezoid moves of 4 deg out and
# back (`fault_inject fault:=none`, the direction alternates, so an even repeat count ends at the
# start), recorded by the session bag at 250 Hz plus one JSON report per block.
# Speeds stay far below the supervisor limit (max_speed:=0.25 -> A1 ~0.69 rad/s).
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
SIM="$HERE/../../scripts/sim.sh"
TAG="${1:-$(date +%H%M%S)}"
OUT="${KR3_H_OUT:-/runs/H01_$TAG}"   # inside the container; KR3_H_OUT: campaigns write into their run dir
TRAVEL=0.0698                             # 4 deg: inside the 5 deg driver and AXISCORR envelope
REPEATS=4
SPEEDS="${KR3_H01_SPEEDS:-0.05:0.5 0.1:1.0 0.2:2.0}"   # speed [rad/s] : accel [rad/s^2]; 4 deg needs a > 2 v^2 / 0.0698
AXES="${KR3_H01_AXES:-joint_a1 joint_a2 joint_a3 joint_a4 joint_a5 joint_a6}"

R() { if [ -n "${KR3_DIRECT:-}" ]; then "$@"; else "$SIM" run "$@"; fi; }   # KR3_DIRECT=1: already inside the cell container (HPC)
status() { R ros2 run kr3_tools kuka_cli status 2>/dev/null | awk '/^mode:/{print $2}'; }
[ "$(status)" = SHADOW ] || { echo "H01: cell not in SHADOW (is the session up?)"; exit 2; }
R mkdir -p "$OUT" >/dev/null
echo "H01 $TAG: axes [$AXES], speeds [$SPEEDS], $REPEATS x 4 deg -> $OUT"

fail=0
for joint in $AXES; do
  for sa in $SPEEDS; do
    v="${sa%%:*}"; a="${sa##*:}"; block="${joint}_v${v}"
    R ros2 run kr3_tools kuka_cli arm --reason "H01 $TAG $block" >/dev/null 2>&1 \
      || { echo "$block: arm refused"; fail=1; break 2; }
    sleep 1
    res=$(R ros2 run kr3_tools fault_inject --ros-args -p fault:=none -p joint:="$joint" \
          -p travel:=$TRAVEL -p speed:="$v" -p accel:="$a" -p repeats:=$REPEATS \
          -p report_file:="$OUT/$block.json" 2>&1)
    rc=$?
    R ros2 run kr3_tools kuka_cli disarm --reason "H01 $block done" >/dev/null 2>&1
    errs=$(echo "$res" | grep -oE "end error [0-9.]+" | awk 'BEGIN{m=0}{v=$3+0; if(v>m)m=v}END{printf "%.4f", m}')
    echo "$block: rc $rc, max end error $errs deg"
    [ "$rc" = 0 ] || { echo "$res" | grep -E "ERROR|refused|rejected" | head -3; fail=1; break 2; }
    [ "$(status)" = SHADOW ] || { echo "H01: left SHADOW after $block - stop"; fail=1; break 2; }
  done
done
echo "H01 $TAG: $([ $fail = 0 ] && echo complete || echo STOPPED)"
exit $fail
