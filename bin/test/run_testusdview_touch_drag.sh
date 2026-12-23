#!/bin/bash
# bin/test/run_testusdview_touch_drag.sh -- headless end-to-end test of
# dragging the skin (tests/testUsdviewTouchDrag.py) on
# examples/biped/Biped_stack.usda. The POSIX twin of
# run_testusdview_touch_drag.bat.
#
# The arithmetic of a drag is in tests/python/test_touch_drag_model.py. This
# is what needs the app: that the deformed skin stays under the pointer from
# any camera, that nothing is authored or selected until the release, that a
# release is one key and one undo entry, that Escape puts the pose back, that
# clicks, boxes and gizmo handles still work around it, and that Manip is the
# gizmo instead. Prints RIGEXEC_TOUCHDRAG_OK.
#
# Usage: bin/test/run_testusdview_touch_drag.sh [stage.usda] [rendererDisplayName]
# Set TOUCHDRAG_SHOTS=/folder to keep frame grabs.
#
# No build step, for the reason run_testusdview_touchpose.sh gives.
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]:-$0}")/../_env.sh"

rigexec_require_python
rigexec_require_usd "$TESTUSDVIEW"

# APPENDED, never replaced: _env.sh is the canonical environment and
# points PXR_PLUGINPATH_NAME at the GENERATED schema resources.
export PXR_PLUGINPATH_NAME="${PXR_PLUGINPATH_NAME:-}:$RIG/plugin/touchPose"
export PYTHONPATH="$RIG/plugin/touchPose:${PYTHONPATH:-}"

export PXR_PLUGINPATH_NAME="${PXR_PLUGINPATH_NAME:-}:$RIG/plugin/shapeEditor"
export PYTHONPATH="$RIG/plugin/shapeEditor:${PYTHONPATH:-}"

# testusdview `exec`s the script, so it has no __file__ to locate the
# package from. Handed over explicitly rather than guessed at.
export TOUCHPOSE_PLUGIN_DIR="$RIG/plugin/touchPose"

STAGE="$RIG/examples/biped/Biped_stack.usda"
if [ $# -gt 0 ] && [ "${1#-}" = "$1" ] && [ -f "$1" ]; then
    STAGE="$1"
    shift
fi
rigexec_require_stage "$STAGE"

if [ $# -gt 0 ] && [ "${1#-}" = "$1" ]; then
    set -- --renderer "$@"
fi

exec "$PY" "$TESTUSDVIEW" \
     --testScript "$RIG/tests/testUsdviewTouchDrag.py" "$@" "$STAGE"
