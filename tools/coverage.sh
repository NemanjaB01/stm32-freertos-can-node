#!/usr/bin/env bash
# Structural coverage of the logic modules by the host unit tests (gcov).
# Fails unless every module has 100 % line and 100 % branch coverage
# (branch = "taken at least once").
#
# Usage: tools/coverage.sh [build-dir]
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BUILD="${1:-$ROOT/build/coverage}"

cmake -S "$ROOT/tests" -B "$BUILD" -DNODE_SANITIZE=OFF -DNODE_COVERAGE=ON >/dev/null
cmake --build "$BUILD" -j >/dev/null
find "$BUILD" -name '*.gcda' -delete
ctest --test-dir "$BUILD" --output-on-failure >/dev/null

OBJDIR="$BUILD/CMakeFiles/node_logic.dir"
cd "$OBJDIR"
status=0
printf '%-20s %10s %10s\n' module lines branches
while IFS= read -r gcda; do
  out="$(gcov -b -n "$gcda" 2>/dev/null | grep -A4 "^File '.*Core/Src/")"
  name="$(basename "$(echo "$out" | sed -n "s/^File '\(.*\)'/\1/p")")"
  lines="$(echo "$out" | sed -n 's/^Lines executed:\([0-9.]*\)%.*/\1/p')"
  taken="$(echo "$out" | sed -n 's/^Taken at least once:\([0-9.]*\)%.*/\1/p')"
  taken="${taken:-100.00}"   # no branches at all
  printf '%-20s %9s%% %9s%%\n' "$name" "$lines" "$taken"
  if [[ "$lines" != "100.00" || "$taken" != "100.00" ]]; then
    status=1
  fi
done < <(find . -name '*.gcda' | sort)

if [[ $status -ne 0 ]]; then
  echo "Coverage below 100 % (run gcov -b on $OBJDIR for details)"
fi
exit $status
