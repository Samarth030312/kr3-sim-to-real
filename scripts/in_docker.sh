#!/usr/bin/env bash
# Run a command inside the ROS 2 Humble + MoveIt 2 image with this repo mounted at /ws/src/kr3_platform.
# Usage: scripts/in_docker.sh "colcon build && colcon test"
set -euo pipefail
IMAGE="${KR3_IMAGE:-moveit/moveit2:humble-release}"
REPO="$(cd "$(dirname "$0")/.." && pwd)"
WS="${KR3_WS:-$HOME/.cache/kr3_ws}"
mkdir -p "$WS"/{build,install,log}
# Commit (+ "-dirty" for uncommitted changes) recorded with every experiment run.
GIT_SHA="$(git -C "$REPO" rev-parse HEAD 2>/dev/null || true)"
[ -n "$GIT_SHA" ] && [ -n "$(git -C "$REPO" status --porcelain --untracked-files=no 2>/dev/null)" ] && GIT_SHA="$GIT_SHA-dirty"
# Resources: compiling MoveIt-based packages takes ~1.5 GB per job; KR3_CPUS (default all cores
# but 2) and KR3_MEM (default 14g, no swap on top) keep the desktop responsive and stop a build
# from pushing the PC into swap; make jobs per package follow the CPU limit.
cores="$(nproc)"; CPUS="${KR3_CPUS:-$(( cores > 4 ? cores - 2 : cores ))}"; MEM="${KR3_MEM:-14g}"
# Run as the calling user: build/install/log stay owned by you (no root-owned files in $HOME).
docker run --rm --network host --user "$(id -u):$(id -g)" -e HOME=/tmp \
  --cpus "$CPUS" --memory "$MEM" --memory-swap "$MEM" --shm-size 1g \
  -e MAKEFLAGS="-j${CPUS%.*}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" -e KR3_PICK_TRIALS="${KR3_PICK_TRIALS:-5}" -e KR3_GIT_SHA="${KR3_GIT_SHA:-$GIT_SHA}" \
  -v "$REPO":/ws/src/kr3_platform -v "$WS/build":/ws/build -v "$WS/install":/ws/install -v "$WS/log":/ws/log \
  -w /ws "$IMAGE" bash -c "source /opt/ros/humble/setup.bash && $*"
