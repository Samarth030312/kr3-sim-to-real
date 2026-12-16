#!/usr/bin/env bash
# Campaign C11 - the lab day of envelope stage 3, block for block at L2 before it runs on the arm:
# experiments/hil/L3_stage3.sh with KR3_L3_MODE=rsisim (identified twin, RSI start at CELL_CENTER,
# AXISCORR 60 / AXISCORRMON 61), the same commands, seeds and order as on the arm
# (docs/runbooks/l3_stage3_session.md).
#
#   experiments/campaigns/C11_labday_rehearsal.sh [blocks...]     default: every block in lab order
#
# Gives: each block passes; its duration (the lab timetable); the session bags, which go through
# cell_clearance against the measured cell before the same block runs on the arm.
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
L3="$HERE/../hil/L3_stage3.sh"
BLOCKS=("$@")
[ ${#BLOCKS[@]} -gt 0 ] || BLOCKS=(context h01 h05 h03 f3 jitter pick pallet conveyor weld dispense)
TAG="C11_$(date +%H%M%S)"
SUMMARY="${KR3_DATA:-/data/kr3}/runs/sil/$(date +%F)/${TAG}_summary.txt"
mkdir -p "$(dirname "$SUMMARY")"
echo "C11 $(git -C "$HERE" rev-parse --short HEAD) $(date -Is)" > "$SUMMARY"
fail=0
for b in "${BLOCKS[@]}"; do
  t0=$(date +%s)
  KR3_L3_MODE=rsisim "$L3" "$b" "$TAG"
  rc=$?
  line="$b rc $rc $(( $(date +%s) - t0 )) s"
  echo "=== C11 $line"
  echo "$line" >> "$SUMMARY"
  [ $rc = 0 ] || fail=1
done
echo "=== C11 summary ($SUMMARY)"; cat "$SUMMARY"
exit $fail
