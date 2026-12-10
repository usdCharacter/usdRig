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
# --cov=MAP picks tests from a coverage map (tools/coverage_tests.py record):
# only the tests that ran the changed code, usually a small fraction of the
# library set. Paths it cannot judge (CMake, data, new files) fall back to
# the library set. RIGEXEC_COVERAGE_MAP sets a default map.
#
# Usage:
#   bin/test_changed.sh libs/rigExecMath/solvers.cpp
#   bin/test_changed.sh --run --quick libs/rigExecGraph/opGraph.cpp
#   bin/test_changed.sh --diff origin/rigexec-format-v4
#   bin/test_changed.sh --run libs/rigExecBinary/format.cpp
#   bin/test_changed.sh --run --cov=coverage-map.json libs/rigExecMath/dualQuat.cpp
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUN=0
QUICK=0
COV="${RIGEXEC_COVERAGE_MAP:-}"
ARGS=()
for arg in "$@"; do
    case "$arg" in
        --run) RUN=1 ;;
        --quick) QUICK=1 ;;
        --cov=*) COV="${arg#--cov=}" ;;
        *) ARGS+=("$arg") ;;
    esac
done

if [ "${#ARGS[@]}" -eq 0 ]; then
    echo "usage: bin/test_changed.sh [--run] [--quick] [--cov=MAP] [--diff REV] [paths...]" >&2
    exit 2
fi

selector=(python3 "$ROOT/tools/select_affected_tests.py" "${ARGS[@]}")
if [ -n "$COV" ]; then
    . "$ROOT/bin/_env.sh"
    cov_status=0
    cov_out="$(python3 "$ROOT/tools/coverage_tests.py" select "$COV" \
        --build "$_RIGEXEC_BUILD" "${ARGS[@]}")" || cov_status=$?
    if [ "$cov_status" -eq 0 ]; then
        selector=(printf '%s\n' "$cov_out")
    elif [ "$cov_status" -eq 3 ]; then
        echo "test_changed: coverage map: ${cov_out#fallback: }; using the library set" >&2
    else
        exit "$cov_status"
    fi
fi
"${selector[@]}"

if [ "$RUN" -eq 0 ]; then
    exit 0
fi

mapfile -t lines < <("${selector[@]}")
build_line=""
ctest_line=""
for line in "${lines[@]}"; do
    case "$line" in
        "  cmake --build "*) build_line="${line#  }" ;;
        "  ctest "*) ctest_line="${line#  }" ;;
    esac
done

if [ -n "$COV" ] && [ "${cov_status:-1}" -eq 0 ] && [ -z "$ctest_line" ]; then
    echo "test_changed: no test runs the changed code"
    exit 0
fi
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
targets="${build_line#cmake --build build}"
targets="${targets# --target }"
ctest_args="${ctest_line#ctest --test-dir build }"
if [ "$QUICK" -eq 1 ]; then
    ctest_args="$ctest_args -LE variant -E 'Cones_|ExampleParity'"
fi
# shellcheck disable=SC2086
if [ -n "$targets" ]; then
    eval "cmake --build \"\$_RIGEXEC_BUILD\" --target $targets"
else
    cmake --build "$_RIGEXEC_BUILD"
fi
# shellcheck disable=SC2086
eval "ctest --test-dir \"\$_RIGEXEC_BUILD\" $ctest_args"
