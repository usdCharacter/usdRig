#!/usr/bin/env bash
# testusdview: the Shape Editor's Shapes tab lists, edits, sculpts and paints
# weights with the mouse, live, on the session layer.
#
# Usage: run_testusdview_shapes.sh [renderer]
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$here/../_env.sh"
if [ -f "$_RIGEXEC_BUILD/CMakeCache.txt" ]; then
    cmake --build "$_RIGEXEC_BUILD" >/dev/null
fi
export PXR_PLUGINPATH_NAME="$PXR_PLUGINPATH_NAME:$RIG/plugin/shapeEditor"
export PYTHONPATH="$RIG/plugin/shapeEditor:${PYTHONPATH:-}"
renderer=()
if [ $# -gt 0 ]; then renderer=(--renderer "$1"); fi
"$PY" "$USD/bin/testusdview" --testScript \
    "$RIG/tests/testUsdviewShapeSculpt.py" "${renderer[@]}" \
    "$RIG/examples/posed_shapes/PosedShapes.usda"
