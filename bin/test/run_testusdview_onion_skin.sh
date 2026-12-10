#!/bin/bash
# bin/test/run_testusdview_onion_skin.sh -- end-to-end test of the onion skin
# ghosts and the hierarchy's middle-drag reparenting
# (tests/testUsdviewOnionSkin.py) on examples/ArmShotAnim.usda. Prints
# RIGEXEC_ONION_SKIN_OK.
#
# Usage: bin/test/run_testusdview_onion_skin.sh [rendererDisplayName]
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]:-$0}")/../_env.sh"

rigexec_require_python
rigexec_require_usd "$TESTUSDVIEW"
rigexec_build

STAGE="$RIG/examples/ArmShotAnim.usda"
rigexec_require_stage "$STAGE"

if [ $# -gt 0 ] && [ "${1#-}" = "$1" ]; then
    set -- --renderer "$@"
fi

exec "$PY" "$TESTUSDVIEW" --testScript "$RIG/tests/testUsdviewOnionSkin.py" \
     "$@" "$STAGE"
