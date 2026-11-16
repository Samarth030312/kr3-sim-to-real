#!/usr/bin/env bash
# The CI jobs of .github/workflows/ci.yml, run locally in throwaway containers, for when GitHub
# Actions is unavailable (or before pushing). Same commands as the workflow; a fresh build per job.
#
#   scripts/ci_local.sh [sanitizers|static|all]      (build-test = scripts/test_all.sh)
#
# Each job's output goes to $KR3_DATA/logs/ci_local_<job>_<time>_<sha>.log; exit code non-zero
# if any job fails. The checkout is mounted read-only.
set -uo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
DATA="${KR3_DATA:-$([ -d /data/kr3 ] && echo /data/kr3 || echo "$HOME/kr3_data")}"
IMAGE="${KR3_IMAGE:-kr3:dev}"
what="${1:-all}"
sha="$(git -C "$REPO" rev-parse --short HEAD)$([ -n "$(git -C "$REPO" status --porcelain --untracked-files=no)" ] && echo -dirty)"
rc=0

job() {  # job <name> <script>
  local log="$DATA/logs/ci_local_$1_$(date +%Y%m%d-%H%M)_$sha.log"
  docker run --rm -v "$REPO":/ws/src/kr3_platform:ro -w /ws "$IMAGE" bash -c "$2" > "$log" 2>&1
  local r=$?
  echo "$1: $([ $r = 0 ] && echo PASS || echo "FAIL ($r)")  $log"
  [ $r = 0 ] || rc=1
}

if [ "$what" = sanitizers ] || [ "$what" = all ]; then
  job sanitizers '
    source /opt/ros/humble/setup.bash
    pk="kr3_common kr3_supervisor kr3_metrics kr3_cell kr3_gripper_sim kr3_pick_place"
    colcon build --packages-up-to $pk --cmake-args -DCMAKE_BUILD_TYPE=Debug \
      "-DCMAKE_CXX_FLAGS=-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=undefined" \
      "-DCMAKE_EXE_LINKER_FLAGS=-fsanitize=address,undefined" \
      "-DCMAKE_SHARED_LINKER_FLAGS=-fsanitize=address,undefined" || exit 2
    ASAN_OPTIONS=detect_leaks=0 colcon test --packages-select $pk --return-code-on-test-failure \
      --event-handlers console_direct- || exit 3
    colcon test-result --verbose'
fi
if [ "$what" = static ] || [ "$what" = all ]; then
  job static-analysis '
    apt-get update -qq >/dev/null && apt-get install -y -qq --no-install-recommends clang-tidy cppcheck >/dev/null || exit 4
    source /opt/ros/humble/setup.bash
    colcon build --event-handlers console_direct- --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
      -DBUILD_TESTING=OFF || exit 2
    src/kr3_platform/scripts/static_analysis.sh tidy build; t=$?
    src/kr3_platform/scripts/static_analysis.sh cppcheck build; c=$?
    echo "tidy=$t cppcheck=$c"; [ $t = 0 ] && [ $c = 0 ]'
fi
exit $rc
