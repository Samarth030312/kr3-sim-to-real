#!/usr/bin/env bash
# Clean build + every test (unit, model, L0 launch tests) inside the Humble/MoveIt image.
# Same commands CI runs. Usage: scripts/test_all.sh   (KR3_PICK_TRIALS=200 for the long run)
# KR3_IMAGE=kr3:dev-gz scripts/test_all.sh also builds and runs the L1 (Gazebo) tests.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
export KR3_WS="${KR3_WS:-$HOME/.cache/kr3_ws_clean}"
rm -rf "$KR3_WS"
"$HERE/in_docker.sh" "export KR3_PICK_TRIALS=${KR3_PICK_TRIALS:-5} && \
  colcon build --event-handlers console_direct- && \
  colcon test --event-handlers console_direct- --return-code-on-test-failure ; rc=\$? ; \
  colcon test-result --verbose ; exit \$rc"
