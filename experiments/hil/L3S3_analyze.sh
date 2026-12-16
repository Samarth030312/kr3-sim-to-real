#!/usr/bin/env bash
# After the stage-3 lab session: turn every L3S3_<block>_<tag> bag of one day into tables.
#
#   experiments/hil/L3S3_analyze.sh [date=today] [class=hil] [tag-filter=.]
#   e.g. experiments/hil/L3S3_analyze.sh 2026-12-17            (the real session)
#        experiments/hil/L3S3_analyze.sh 2026-12-16 sil C11     (rehearsal check)
#
# Per bag, in one container: sysid_from_bag (dead time D, lag T, model RMSE), tracking_from_bag
# (velocity lag tau, tracking RMS), jitter_from_bag (/joint_states period), envelope_from_bag
# (largest excursion from the start). Raw CSVs go to $DATA/analysis/<date>/L3S3/<run>/, one summary
# row per bag to summary.csv there, and a markdown table to summary.md for the notebook.
#
# Flags against the identified twin (C08/C09: D 31 ms, T 0 ms, fit RMSE <= 0.007 deg):
#   twin_ok  every moving joint D within 31 +- 6 ms and best RMSE <= 0.02 deg  (needs commanded motion)
#   jit_ok   p99 - p50 of the 4 ms period < 1 ms and no period > 6 ms   (P3 criterion)
# Bags without commanded motion (context) report "-" for the motion columns.
set -euo pipefail
DATE="${1:-$(date +%F)}"
CLASS="${2:-hil}"
FILTER="${3:-.}"
DATA="${KR3_DATA:-/data/kr3}"
WS="${KR3_WS:-$HOME/.cache/kr3_ws}"
SRC="$DATA/runs/$CLASS/$DATE"
OUT="$DATA/analysis/$DATE/L3S3"
[ -d "$SRC" ] || { echo "no runs in $SRC" >&2; exit 1; }
mkdir -p "$OUT"

med() { sort -n | awk '{a[NR]=$1} END{if (NR) print a[int((NR+1)/2)]; else print "-"}'; }
max() { sort -g | tail -1; }

echo "run,bag,D_med_ms,D_min_ms,D_max_ms,T_med_ms,fit_rmse_max_deg,tau_med_ms,track_rms_max_deg,track_max_deg,jit_p50_ms,jit_p99_ms,jit_max_ms,jit_over6,exc_max_deg,twin_ok,jit_ok" \
  > "$OUT/summary.csv"

n=0
for run in $(ls -d "$SRC"/L3S3_*/ 2>/dev/null | xargs -rn1 basename | grep -E -- "$FILTER" | sort); do
  for bag in $(ls -d "$SRC/$run"/20*/ 2>/dev/null | xargs -rn1 basename); do
    [ -f "$SRC/$run/$bag/metadata.yaml" ] || continue
    dst="$OUT/$run/$bag"; mkdir -p "$dst"
    docker run --rm --cpus 2 --user "$(id -u):$(id -g)" -e HOME=/tmp \
      -v "$WS/install":/ws/install:ro -v "$SRC/$run/$bag":/bag:ro -v "$dst":/out kr3:dev bash -c '
        source /opt/ros/humble/setup.bash; source /ws/install/setup.bash
        ros2 run kr3_metrics sysid_from_bag /bag    2>/dev/null | grep -E "^joint" > /out/sysid.csv    || true
        ros2 run kr3_metrics tracking_from_bag /bag 2>/dev/null | grep -E "^joint" > /out/tracking.csv || true
        ros2 run kr3_metrics jitter_from_bag /bag   2>/dev/null | grep -E "^n="    > /out/jitter.txt   || true
        ros2 run kr3_metrics envelope_from_bag /bag 2>/dev/null | grep -E "^joint" > /out/envelope.csv || true' \
      >/dev/null 2>&1 || true

    s="$dst/sysid.csv"; t="$dst/tracking.csv"; j="$dst/jitter.txt"; e="$dst/envelope.csv"
    if [ "$(grep -c '^joint_a' "$s" 2>/dev/null || true)" -ge 6 ]; then
      Dm=$(cut -d, -f8 "$s" | tail -n +2 | med); Dn=$(cut -d, -f8 "$s" | tail -n +2 | sort -n | head -1)
      Dx=$(cut -d, -f8 "$s" | tail -n +2 | max);  Tm=$(cut -d, -f9 "$s" | tail -n +2 | med)
      Rx=$(cut -d, -f10 "$s" | tail -n +2 | max)
      # only joints that moved (raw RMSE >= 0.005 deg) say anything about the plant
      twin=$(awk -F, '$1 ~ /^joint_a/ && $3 >= 0.005 {m++; if ($8 < 25 || $8 > 37 || $10 > 0.02) bad=1}
                      END{print !m ? "-" : bad ? "NO" : "yes"}' "$s")
    else Dm=-; Dn=-; Dx=-; Tm=-; Rx=-; twin=-; fi
    if [ "$(grep -c '^joint_a' "$t" 2>/dev/null || true)" -ge 6 ]; then
      tau=$(cut -d, -f3 "$t" | tail -n +2 | med); trms=$(cut -d, -f5 "$t" | tail -n +2 | max)
      tmax=$(cut -d, -f6 "$t" | tail -n +2 | max)
    else tau=-; trms=-; tmax=-; fi
    if [ -s "$j" ]; then
      read -r jmean jp50 jp99 jmax jover < <(sed -E 's/.*mean=([0-9.]+) ms p50=([0-9.]+) p99=([0-9.]+) max=([0-9.]+) >6ms=([0-9]+).*/\1 \2 \3 \4 \5/' "$j")
      # p50 is the reference: app sessions add a second /joint_states sender, which pulls the mean
      # down (3.33 ms) without changing the 4 ms driver period. Fault blocks stop the driver on purpose.
      jit=$(awk -v m="$jp50" -v p="$jp99" -v o="$jover" 'BEGIN{print (p - m < 1 && o == 0) ? "yes" : "NO"}')
      case "$run" in L3S3_f3_*) jit=fault ;; esac
    else jp50=-; jp99=-; jmax=-; jover=-; jit=-; fi
    exc=$( [ -s "$e" ] && cut -d, -f5 "$e" | tail -n +2 | max || echo -)
    echo "$run,$bag,$Dm,$Dn,$Dx,$Tm,$Rx,$tau,$trms,$tmax,$jp50,$jp99,$jmax,$jover,$exc,$twin,$jit" >> "$OUT/summary.csv"
    n=$((n + 1))
  done
done

{
  echo "# L3S3 analysis, $CLASS $DATE ($n bags)"
  echo
  echo "| run | D med (min-max) ms | T ms | fit RMSE max deg | tau ms | track RMS max deg | jitter p99 / max ms | >6 ms | excursion deg | twin | jitter |"
  echo "|---|---|---|---|---|---|---|---|---|---|---|"
  tail -n +2 "$OUT/summary.csv" | awk -F, '{printf "| %s | %s (%s-%s) | %s | %s | %s | %s | %s / %s | %s | %s | %s | %s |\n",
    $1, $3, $4, $5, $6, $7, $8, $9, $12, $13, $14, $15, $16, $17}'
} > "$OUT/summary.md"
cat "$OUT/summary.md"
echo
echo "raw CSVs and summary: $OUT"
