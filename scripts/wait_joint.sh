#!/usr/bin/env bash
# wait_joint.sh - wait until |position| of one joint exceeds a threshold (inside the cell container).
#
#   wait_joint.sh <joint> <threshold_rad> [timeout_s]     exit 0 when exceeded, 1 on timeout
#
# For experiments that must act during a move (C05 E615: kill the driver mid-move), where a fixed
# sleep is wrong because `ros2 run` start-up time varies (> 2.5 s measured).
set -uo pipefail
joint="$1"; thr="$2"; timeout="${3:-30}"
end=$((SECONDS + timeout))
while [ $SECONDS -lt $end ]; do
  if timeout 3 ros2 topic echo --once /joint_states 2>/dev/null | awk -v j="$joint" -v t="$thr" '
      /^name:/     { s = "n"; next }
      /^position:/ { s = "p"; next }
      /^[a-z_]+:/  { s = "" }
      s == "n" && /^- / { n++; if ($2 == j) k = n }
      s == "p" && /^- / { p++; if (k && p == k) { v = $2 + 0; if (v < 0) v = -v; hit = (v > t) } }
      END { exit hit ? 0 : 1 }'; then
    echo "wait_joint: |$joint| > $thr rad"
    exit 0
  fi
done
echo "wait_joint: timeout after ${timeout} s ($joint never above $thr rad)" >&2
exit 1
