#!/bin/bash
# Print, and with --run execute, the CTest targets a source change affects.
#
# The direct set is the inner loop. The transitive set is what to run
# before pushing. --run configures nothing: it builds the direct
# executables in the tree bin/_env.sh selects (RIGEXEC_BUILD_DIR, default
# ./build) and runs the selector's ctest line there.
#
# --quick leaves out the reruns of a suite under another schedule or
# driver (the `variant` label, Cones_* and ExampleParity*): two to four
# times less test time, for the edit-build-test loop. Run the direct set
# without it before pushing.
#
# Tests run CTEST_PARALLEL_LEVEL at a time (default: the core count, at
# most 8), as bin/build_rigexec.sh does.
#
# Usage:
#   bin/test_changed.sh libs/rigExecMath/solvers.cpp
#   bin/test_changed.sh --run --quick libs/rigExecGraph/opGraph.cpp
#   bin/test_changed.sh --diff origin/rigexec-format-v4
#   bin/test_changed.sh --run libs/rigExecBinary/format.cpp
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUN=0
QUICK=0
ARGS=()
for arg in "$@"; do
    case "$arg" in
        --run) RUN=1 ;;
        --quick) QUICK=1 ;;
        *) ARGS+=("$arg") ;;
    esac
done

if [ "${#ARGS[@]}" -eq 0 ]; then
    echo "usage: bin/test_changed.sh [--run] [--quick] [--diff REV] [paths...]" >&2
    exit 2
fi

python3 "$ROOT/tools/select_affected_tests.py" "${ARGS[@]}"

if [ "$RUN" -eq 0 ]; then
    exit 0
fi

mapfile -t lines < <(python3 "$ROOT/tools/select_affected_tests.py" "${ARGS[@]}")
build_line=""
ctest_line=""
for line in "${lines[@]}"; do
    case "$line" in
        "  cmake --build "*) build_line="${line#  }" ;;
        "  ctest "*) ctest_line="${line#  }" ;;
    esac
done

if [ -z "$build_line" ] || [ -z "$ctest_line" ]; then
    echo "test_changed: selector produced no build/ctest command" >&2
    exit 1
fi

# The tree and environment bin/_env.sh selects (RIGEXEC_BUILD_DIR, else build/).
. "$ROOT/bin/_env.sh"
if [ -z "${CTEST_PARALLEL_LEVEL:-}" ]; then
    cores="$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)"
    export CTEST_PARALLEL_LEVEL="$(( cores > 8 ? 8 : cores ))"
fi
cd "$ROOT"
targets="${build_line#cmake --build build --target }"
ctest_args="${ctest_line#ctest --test-dir build }"
if [ "$QUICK" -eq 1 ]; then
    ctest_args="$ctest_args -LE variant -E 'Cones_|ExampleParity'"
fi
# shellcheck disable=SC2086
eval "cmake --build \"\$_RIGEXEC_BUILD\" --target $targets"
# shellcheck disable=SC2086
eval "ctest --test-dir \"\$_RIGEXEC_BUILD\" $ctest_args"
