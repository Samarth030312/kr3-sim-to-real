#!/usr/bin/env bash
# run_task.sh - one SIL run inside the Apptainer image (no Docker, no sudo, no GUI, no robot).
#
#   apptainer exec --bind <out>:/runs --bind <ws_install>:/ws/install:ro --bind <hpc>:/hpc \
#     kr3_dev.sif /hpc/run_task.sh "<name>" "<launch args>" "<command>"
#
# Starts cell.launch.xml headless with the given args, waits for the cell to be ready, runs the
# command (from /runs, KR3_RUN_DIR=/runs), stops the cell. Exit code = the command's exit code
# (124 if the cell never became ready). Everything lands in /runs: launch.log, command.log, the
# session bag, simulator statistics, the command's own reports.
#
# Isolation for many jobs on one node (shared network namespace):
#   ROS_DOMAIN_ID   per array index (10..209), ROS_LOCALHOST_ONLY=1
#   GZ/IGN_PARTITION per job and index
#   client_port      40000 + index (L2 RSI simulator <-> driver UDP port)
set -uo pipefail
NAME="$1"; LAUNCH_ARGS="$2"; CMD="$3"
READY="${KR3_READY:-LINK_OK -> SHADOW}"
TIMEOUT="${KR3_READY_TIMEOUT:-240}"
ID="${SLURM_ARRAY_TASK_ID:-0}"
export ROS_DOMAIN_ID=$(( 10 + ID % 200 )) ROS_LOCALHOST_ONLY=1
export GZ_PARTITION="kr3_${SLURM_JOB_ID:-local}_${ID}" IGN_PARTITION="kr3_${SLURM_JOB_ID:-local}_${ID}"
export HOME="${TMPDIR:-/tmp}/kr3_home_${ID}" ROS_LOG_DIR="/runs/ros_log" KR3_LOG_DIR=/runs KR3_RUN_DIR=/runs
export KR3_GIT_SHA="${KR3_GIT_SHA:-unknown}" KR3_EXPERIMENT_DB=/runs/experiments.db
mkdir -p "$HOME" /runs
set +u   # the ROS setup scripts read unset variables
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
set -u
PORT=$(( 40000 + ID ))

echo "$(date -Is) task $ID $NAME: launch [$LAUNCH_ARGS client_port:=$PORT]" | tee /runs/task.txt
set -m   # job control: else the background launch ignores SIGINT, its only clean stop signal
# shellcheck disable=SC2086
ros2 launch kr3_bringup cell.launch.xml headless:=true rviz:=false record:=true run_dir:=/runs \
  experiment_id:="$NAME" client_port:=$PORT $LAUNCH_ARGS > /runs/launch.log 2>&1 &
LPID=$!
end=$(( SECONDS + TIMEOUT ))
until grep -q "$READY" /runs/launch.log; do
  if [ $SECONDS -ge $end ] || ! kill -0 $LPID 2>/dev/null; then
    echo "task $ID $NAME: cell not ready ('$READY') within ${TIMEOUT}s" | tee -a /runs/task.txt
    kill -INT $LPID 2>/dev/null; wait $LPID 2>/dev/null; exit 124
  fi
  sleep 1
done
cd /runs && bash -c "$CMD" > /runs/command.log 2>&1
RC=$?
echo "$(date -Is) task $ID $NAME: command rc $RC" | tee -a /runs/task.txt
kill -INT $LPID 2>/dev/null   # ros2 launch (Humble) shuts down cleanly only on SIGINT; TERM kills it at once
for _ in $(seq 60); do kill -0 $LPID 2>/dev/null || break; sleep 1; done   # the recorder closes the bag
kill -KILL $LPID 2>/dev/null; wait $LPID 2>/dev/null
exit $RC
