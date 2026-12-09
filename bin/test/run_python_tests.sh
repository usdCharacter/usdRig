#!/bin/bash
# bin/test/run_python_tests.sh -- run headless tests/python scripts outside
# ctest: by default the stage-edit evaluator test and the helper-environment
# test, or any tests/python/<name>.py named on the command line.
#
# Usage: bin/test/run_python_tests.sh [test_name ...]   (default: all)
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]:-$0}")/../_env.sh"
rigexec_require_python

# The native evaluator binding may live in build-python rather than build.
# Prefer the selected tree's binding: _env.sh pairs its Python modules
# with its native libraries. Keep the legacy build-python fallback only
# for the default tree, never for an explicitly selected build.
if [ -z "${RIGEXEC_BUILD_DIR:-}" ] &&
   ! ls "$_RIGEXEC_BUILD"/python/_rigexec*.so >/dev/null 2>&1; then
    export PYTHONPATH="$RIG/build-python/python:$PYTHONPATH"
fi
SCHEMA="$_RIGEXEC_BUILD/usd/rigExecSchema/resources"

TESTS=("$@")
if [ ${#TESTS[@]} -eq 0 ]; then
    TESTS=(test_rigexec_stage_edits test_env_build_dir)
fi

# Only the tests listed here read argv[1], to Plug-register the generated
# schema. The rest never touch sys.argv -- they need neither a schema nor
# a build -- so handing them $SCHEMA would tell a reader otherwise.
SCHEMA_TESTS=" test_rigexec_stage_edits "
for t in "${TESTS[@]}"; do
    echo "== $t"
    case "$SCHEMA_TESTS" in
        *" $t "*) "$PY" "$RIG/tests/python/$t.py" "$SCHEMA" ;;
        *)        "$PY" "$RIG/tests/python/$t.py" ;;
    esac
done
