#!/usr/bin/env bash
# pack_for_hpc.sh - everything the HPC needs in one file, built on the cell PC (the HPC has no
# Docker and maybe no internet). On the HPC: tar xf, then `apptainer build` (see hpc/README.md).
#
#   hpc/pack_for_hpc.sh [image] [workspace]     default kr3:dev and ~/.cache/kr3_ws (must match main)
#
# Bundle: kr3_dev.tar (docker save of the image), install/ (the built workspace, same image),
# hpc/ (these scripts), GIT_SHA. Written to $KR3_DATA/hpc/kr3_hpc_<sha>.tar (~2-3 GB).
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
IMAGE="${1:-kr3:dev}"
WS="${2:-$HOME/.cache/kr3_ws}"
SHA="$(git -C "$REPO" rev-parse --short HEAD)"
[ -z "$(git -C "$REPO" status --porcelain)" ] || { echo "uncommitted changes: commit first"; exit 1; }
[ -d "$WS/install" ] || { echo "no built workspace in $WS (scripts/in_docker.sh \"colcon build\")"; exit 1; }
OUT="${KR3_DATA:-$([ -d /data/kr3 ] && echo /data/kr3 || echo "$HOME/kr3_data")}/hpc"; STAGE="$OUT/stage_$SHA"
mkdir -p "$STAGE"
echo "image $IMAGE -> docker archive"; docker save "$IMAGE" -o "$STAGE/kr3_dev.tar"
echo "workspace $WS/install";        cp -a "$WS/install" "$STAGE/install"
cp -a "$REPO/hpc" "$STAGE/hpc";      echo "$SHA" > "$STAGE/GIT_SHA"
cp -a "$REPO"/experiments/hil/*.sh "$STAGE/hpc/"   # the HIL scripts double as L2 tasks (KR3_DIRECT=1)
tar -C "$STAGE" -cf "$OUT/kr3_hpc_$SHA.tar" . && rm -rf "$STAGE"
ls -lh "$OUT/kr3_hpc_$SHA.tar"
echo "copy:  rsync -avP $OUT/kr3_hpc_$SHA.tar <user>@<stepwell-login>:~/kr3/"
