#!/usr/bin/env bash
# Line-coverage floor for include/ and lib/; run after `pio test -e native_cov`.
# Also fails on a header with logic that no test compiles (check-untested-headers.py).
# The mission orchestration is outside the floor: it is checked on the robot (ADR 0043).
#
# Usage: scripts/check-coverage.sh      (COVERAGE_FLOOR overrides the floor)
set -euo pipefail

FLOOR="${COVERAGE_FLOOR:-90}"
BUILD_DIR=".pio/build/native_cov"

if [ ! -d "$BUILD_DIR" ]; then
    echo "no $BUILD_DIR - run 'pio test -e native_cov' first" >&2
    exit 2
fi

REPORT="$BUILD_DIR/coverage-summary.json"
status=0

# Both checks always run, so one failure does not hide the other.
ON_ROBOT='include/mission/(CellExplorer|MissionManager|MarkerExit|BridgeEntry)\.h'

gcovr --root . --object-directory "$BUILD_DIR" \
    --filter 'include/' --filter 'lib/' \
    --json-summary "$REPORT" || status=$?

gcovr --root . --object-directory "$BUILD_DIR" \
    --filter 'include/' --filter 'lib/' --exclude "$ON_ROBOT" \
    --txt --fail-under-line "$FLOOR" || status=$?

python3 "$(dirname "$0")/check-untested-headers.py" --root . --report "$REPORT" || status=$?

exit "$status"
