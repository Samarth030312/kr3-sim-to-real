#!/usr/bin/env bash
# Automated code review: clang-tidy and cppcheck over our C/C++ packages (CI job static-analysis).
#
#   scripts/static_analysis.sh tidy|cppcheck|all <colcon build dir>
#
# Needs a build with -DCMAKE_EXPORT_COMPILE_COMMANDS=ON and both tools installed (CI installs them
# in the job). Exit code 1 on any finding.
set -uo pipefail
what="${1:-all}"; BUILD="${2:-build}"
REPO="$(cd "$(dirname "$0")/.." && pwd)"
rc=0

dbs=()
for d in "$BUILD"/kr3_*; do [ -f "$d/compile_commands.json" ] && dbs+=("$d/compile_commands.json"); done
[ ${#dbs[@]} -gt 0 ] || { echo "no compile_commands.json under $BUILD/kr3_* (build with -DCMAKE_EXPORT_COMPILE_COMMANDS=ON)"; exit 2; }

if [ "$what" = tidy ] || [ "$what" = all ]; then
  for db in "${dbs[@]}"; do
    pkg="$(basename "$(dirname "$db")")"
    # our translation units only (no generated interface code)
    mapfile -t files < <(grep -o '"file": *"[^"]*"' "$db" | sed 's/.*"\([^"]*\)"$/\1/' \
                          | grep -E "/kr3_[a-z_]+/(src|test)/.*\.(cpp|c)$" | sort -u)
    [ ${#files[@]} -gt 0 ] || continue
    echo "== clang-tidy $pkg (${#files[@]} files)"
    # C++ units are compiled as C++17 by every package; say so explicitly (clang-tidy 14 would
    # otherwise parse a unit whose command lacks -std with its own C++14 default)
    cpp=(); c=()
    for f in "${files[@]}"; do case "$f" in *.c) c+=("$f") ;; *) cpp+=("$f") ;; esac; done
    [ ${#cpp[@]} -gt 0 ] && { clang-tidy -p "$(dirname "$db")" --config-file="$REPO/.clang-tidy" --quiet --extra-arg=-std=c++17 "${cpp[@]}" 2>/dev/null || rc=1; }
    [ ${#c[@]} -gt 0 ] && { clang-tidy -p "$(dirname "$db")" --config-file="$REPO/.clang-tidy" --quiet "${c[@]}" 2>/dev/null || rc=1; }
  done
fi

if [ "$what" = cppcheck ] || [ "$what" = all ]; then
  echo "== cppcheck"
  # useInitializationList suppressed: ROS nodes declare their parameters in the constructor body
  # (declaration order = launch documentation order); the one-off string assignment is free.
  cppcheck --enable=warning,performance,portability --inline-suppr --error-exitcode=1 --quiet \
    --suppress=missingIncludeSystem --suppress=unmatchedSuppression \
    --suppress=useInitializationList \
    -I "$REPO" $(for p in "$REPO"/kr3_*/include; do echo "-I $p"; done) \
    --std=c++17 "$REPO"/kr3_*/src || rc=1
fi
exit $rc
