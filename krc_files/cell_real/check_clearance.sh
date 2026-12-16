#!/usr/bin/env bash
# check_clearance - the real cell against every rehearsed block, before the block runs on the arm
# (docs/runbooks/l3_stage3_session.md step 2).
#
#   krc_files/cell_real/check_clearance.sh [corners.csv] [rehearsal date dir]
#
# 1. corners.csv (smartPAD readings) -> cell_real.yaml next to it
# 2. cell_clearance of the session bag of every rehearsed block (folders L3S3_<block>_C11_<tag> in
#    the rehearsal date directory; default: the latest one under $KR3_DATA/runs/sil) with the HO1
#    tool (TOOL_DATA[1]: 36.7, 0.2, 32.4 mm, radius 40 mm). Pass: >= 50 mm to every obstacle.
# Environment: KR3_TOOL_OFFSET (36.7,0.2,32.4), KR3_TOOL_RADIUS (0.04), KR3_MARGIN (0.05), KR3_WS.
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
DATA="${KR3_DATA:-/data/kr3}"
CORNERS="$(realpath "${1:-$HERE/corners.csv}")"
last="$(ls -d "$DATA"/runs/sil/*/L3S3_*_C11_* 2>/dev/null | tail -1)"
REH="${2:-$(dirname "${last:-/nonexistent/x}")}"
[ -d "$REH" ] || { echo "no rehearsal (L3S3_*_C11_* folders) found: give the date directory"; exit 2; }
CELL_DIR="$(dirname "$CORNERS")"
YAML="$CELL_DIR/cell_real.yaml"
C() {
  docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -v "${KR3_WS:-$HOME/.cache/kr3_ws}/install":/ws/install:ro -v "$CELL_DIR":/cell -v "$REH":/reh:ro \
    kr3:dev bash -c "source /opt/ros/humble/setup.bash; source /ws/install/setup.bash; $*"
}
C ros2 run kr3_tools cell_clearance --from-corners "/cell/$(basename "$CORNERS")" > "$YAML" \
  || { echo "corners.csv invalid (see the error above)"; exit 2; }
echo "== $YAML: $(grep -c 'type: box' "$YAML") obstacles; rehearsal $REH"
fail=0
for blk in "$REH"/L3S3_*_C11_*/; do
  meta="$(ls "$blk"*/metadata.yaml 2>/dev/null | head -1)"
  [ -n "$meta" ] || continue
  name="$(basename "$blk")"
  bag="$(basename "$(dirname "$meta")")"
  out=$(C ros2 run kr3_tools cell_clearance "/reh/$name/$bag" /cell/cell_real.yaml \
        --tool-offset "${KR3_TOOL_OFFSET:-36.7,0.2,32.4}" --tool-radius "${KR3_TOOL_RADIUS:-0.04}" \
        --margin "${KR3_MARGIN:-0.05}" 2>&1)
  rc=$?
  worst=$(echo "$out" | awk -F, '/,(PASS|FAIL)$/ {print $2" mm to "$1" ("$3")"}' | sort -n | head -1)
  printf '%-30s %s  closest: %s\n' "$name" "$([ $rc = 0 ] && echo PASS || echo FAIL)" "${worst:-?}"
  if [ $rc != 0 ]; then
    fail=1
    echo "$out" | grep -E "FAIL$|cell_clearance:" | sed 's/^/    /'
  fi
done
echo "== $([ $fail = 0 ] && echo 'every rehearsed block clears the real cell' || echo 'FAIL: do not run the failing blocks on the arm')"
exit $fail
