#!/usr/bin/env bash
# C09 analysis: how well does each simulated level reproduce the real arm on the same commands?
#
#   experiments/campaigns/C09_analyze.sh [runs-date=2026-12-16] > C09_tables.txt
#
# Per replay run (sim bag) and its real session (same script, seeds, start position):
#   1. sysid_from_bag on the sim bag: the dead time D and lag T the simulated level shows
#   2. sysid_from_bag --eval D T on the real bag: RMSE between the real arm's measured motion and
#      what a plant with the sim's D/T predicts from the real commands (the P4 number: does the
#      simulation behave like the arm?), next to the real arm's own best fit (the floor)
#   3. tracking_from_bag on both: velocity-lag tau and tracking RMS while moving
# D/T for --eval: the median over the six joints of the sim's best fit.
set -euo pipefail
DATE="${1:-2026-12-16}"
DATA="${KR3_DATA:-/data/kr3}"
WS="${KR3_WS:-$HOME/.cache/kr3_ws}"
REAL=/runs/hil/2026-11-09
declare -A PAIRS=(
  [E901_H01_L1]=2026-11-09-133415-470416 [E902_H01_L2]=2026-11-09-133415-470416
  [E911_H03_L1]=2026-11-09-142157-f6ab71 [E912_H03_L2]=2026-11-09-142157-f6ab71
  [E921_H04_L1]=2026-11-09-150114-0de303 [E922_H04_L2]=2026-11-09-150114-0de303)
tool() { docker run --rm --cpus 2 --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$WS/install":/ws/install:ro \
  -v "$DATA/runs":/runs:ro kr3:dev bash -c "source /opt/ros/humble/setup.bash; source /ws/install/setup.bash; $*" \
  2>/dev/null | grep -vE '^\[|^$'; }
echo "run,joint,sim_D_ms,sim_T_ms,sim_best_rmse_deg,real_eval_rmse_deg,real_own_best_rmse_deg,real_raw_rmse_deg"
for id in $(printf '%s\n' "${!PAIRS[@]}" | sort); do
  sim=$(ls -d "$DATA"/runs/sil/"$DATE"/"$id"_*/2026-* 2>/dev/null | head -1) || true
  [ -n "$sim" ] || { echo "$id,missing"; continue; }
  sim="/runs/${sim#"$DATA"/runs/}"
  fit=$(tool ros2 run kr3_metrics sysid_from_bag "$sim" | grep '^joint_a')
  D=$(echo "$fit" | cut -d, -f8 | sort -n | awk '{a[NR]=$1} END{print a[int((NR+1)/2)]}')
  T=$(echo "$fit" | cut -d, -f9 | sort -n | awk '{a[NR]=$1} END{print a[int((NR+1)/2)]}')
  ev=$(tool ros2 run kr3_metrics sysid_from_bag "$REAL/${PAIRS[$id]}" --eval "$D" "$T" | grep '^joint_a')
  own=$(tool ros2 run kr3_metrics sysid_from_bag "$REAL/${PAIRS[$id]}" | grep '^joint_a')
  join -t, <(echo "$fit" | cut -d, -f1,8,9,10 | sort) \
       <(join -t, <(echo "$ev" | awk -F, '{print $1","$NF}' | sort) <(echo "$own" | cut -d, -f1,10,3 | sort)) \
    | awk -F, -v id="$id" '{printf "%s,%s,%s,%s,%s,%s,%s,%s\n", id, $1, $2, $3, $4, $5, $7, $6}'
done
