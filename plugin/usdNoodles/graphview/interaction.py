#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Hit testing, rows, hover and viewport jumps: the interaction owner reads.

Every function here reads geometry and hit candidates; nothing authors to
the stage, pushes history, or mutates live native link data. Hover queries
record intent on the view (``_hoveredPort``, ``_valueHover``,
``_tooltipProperty``); the ``_syncLinksIfNeeded`` family that mirrors hover
onto live links stays with its owner for ``nv-render-links``.

Gestures extend the same module: node-drag, link-drag, reconnect, marquee
and viewport cores the Qt mouse handlers call, each ending by
dispatching its intent through the view's command registry when the view
has one, and running the same core directly for doubles that never ran
``__init__``. Link completion and reconnect teardown keep their existing
Connect/Reconnect/Disconnect dispatch; cancel paths dispatch nothing and
restore the pre-gesture state.

Moved verbatim from ``GraphView`` as module-level functions whose first
parameter is ``view``. Names the suite patches on the legacy module
(``QtWidgets``, ``_push_undo_command``,
``warn_if_non_persistent_edit_target``) and legacy-only helpers
(``_ProfileSection``, ``_ValueHit``) resolve at call time through
``legacy_symbol``; everything else is imported directly.

``guards_qt_boundary`` below is the wrapper the guarded Qt overrides keep.
``GraphWidgetBase``, the Qt base the composing view derives, moved to
``interaction_events.py`` next to the event functions it binds (plan stage
5), which broke the import cycle between the two modules. The per-event
phases of the mouse handlers (``press_*``, ``move_*``, ``release_*``,
``double_click_gesture``), the value-cell cursor and property-tooltip
helpers and ``start_refresh_timer`` followed them there in plan stage 6:
they read Qt events and drive the widget, which is the Qt mapping's job.
What stays here are the picking queries and the gesture cores the
registry dispatches.
"""

import functools
from collections import namedtuple
import traceback

from pxr import Gf, Tf, Usd
from pxr.Usdviewq.qt import QtCore

from ..widgets import valueCell
from . import editing as _editing
from UsdNoodles.model import intents as _intents
from . import selection as _selection
from .legacy import legacy_symbol
from .live_graph import live_graph_for
from .stage_sync import _nodeIdPrimPath


def _getNodeIdAtWorldPos(session, worldPos, margin=0.0):
    if margin > 0.0:
        queryBounds = Gf.Range2d(
            Gf.Vec2d(worldPos[0] - margin, worldPos[1] - margin),
            Gf.Vec2d(worldPos[0] + margin, worldPos[1] + margin),
        )
        nodeIds, _ = session._spatialIndex.queryRegion(queryBounds)
    else:
        nodeIds, _ = session._spatialIndex.queryPoint(worldPos)

    sortedNodeIds = sorted(
        (nid for nid in nodeIds if nid in session.nodes),
        key=lambda nid: session.nodes[nid].zOrder,
        reverse=True,
    )

    margin_vec = Gf.Vec2d(float(margin), float(margin))
    for nodeId in sortedNodeIds:
        node = session.nodes[nodeId]
        nodeBounds = Gf.Range2d(
            node.position - margin_vec,
            node.position + node.size + margin_vec,
        )
        if nodeBounds.Contains(worldPos):
            return nodeId
    return ""


def _getPropertyAtPoint(session, screenPos):
    """Return (nodeId, pinName) for the property row under screenPos, or None."""
    worldMousePos = (QtCore.QPointF(screenPos) / session.zoom) + QtCore.QPointF(
        session.panX, session.panY
    )
    worldPos = Gf.Vec2d(worldMousePos.x(), worldMousePos.y())

    renderer = session.defaultRenderer
    if not renderer:
        return None

    # Iterate topmost-first so overlapping nodes return the visible one.
    sortedNodes = sorted(
        session.nodes.items(),
        key=lambda kv: getattr(kv[1], "zOrder", 0),
        reverse=True,
    )
    for nodeId, node in sortedNodes:
        if node.is_title_collapsed:
            continue
        if (
            worldPos[0] < node.position[0]
            or worldPos[0] > node.position[0] + node.size[0]
        ):
            continue

        # Each pin's band is its cached center +/- half the row height — the
        # same per-pin layout the renderer uses, so clicks match what's drawn.
        half = node.layoutPortLineHeight * 0.5
        inputCenters = node.layoutInputCenterY
        for i, pinName in enumerate(node.inputPins):
            if i >= len(inputCenters):
                break
            center = node.position[1] + inputCenters[i]
            if center - half <= worldPos[1] <= center + half:
                return (nodeId, pinName)

        outputCenters = node.layoutOutputCenterY
        for i, pinName in enumerate(node.outputPins):
            if i >= len(outputCenters):
                break
            center = node.position[1] + outputCenters[i]
            if center - half <= worldPos[1] <= center + half:
                return (nodeId, pinName)

    return None


def _findPropertyRowHover(session, node, nodeId, worldPos):
    _temp_link = getattr(session, "_dragLinkTempLink", None)
    if not session._draggingLink or not getattr(
        _temp_link, "is_relationship_link", False
    ):
        return None
    if getattr(node, "_title_collapsed", False):
        return None
    renderer = node.renderer if node.renderer else session.defaultRenderer
    if not renderer:
        return None
    if (
        worldPos[0] < node.position[0]
        or worldPos[0] > node.position[0] + node.size[0]
    ):
        return None

    is_relationship_pin_for_node = getattr(
        node,
        "is_relationship_pin",
        lambda _pin_name, _is_output: False,
    )
    port_start_y, port_line_height = session._getRowHitMetrics(node, renderer)
    center_x = node.position[0] + node.size[0] * 0.5
    prefer_output = worldPos[0] >= center_x
    output_spec = (
        True,
        getattr(node, "outputPins", []),
        list(node.outputRowKinds),
        list(node.outputRowSlots),
    )
    input_spec = (
        False,
        getattr(node, "inputPins", []),
        list(node.inputRowKinds),
        list(node.inputRowSlots),
    )
    side_specs = (
        [output_spec, input_spec] if prefer_output else [input_spec, output_spec]
    )

    closest_hover = None
    closest_distance = None
    for is_output, pins, row_kinds, row_slots in side_specs:
        for i, pin_name in enumerate(pins):
            if is_relationship_pin_for_node(pin_name, is_output):
                continue

            row_kind = row_kinds[i] if i < len(row_kinds) else 0
            if row_kind == 1 or row_kind == 2:
                continue

            row_slot = row_slots[i] if i < len(row_slots) else i
            row_y = port_start_y + row_slot * port_line_height
            row_y1 = row_y + port_line_height
            if worldPos[1] < row_y or worldPos[1] > row_y1:
                continue

            port_pos = session._getPortPosition(node, pin_name, is_output)
            row_center_y = (
                float(port_pos[1])
                if port_pos is not None
                else row_y + port_line_height * 0.5
            )
            # Prefer the side closest to the cursor half when both sides
            # share the same visible row slot.
            side_bias = 0.0 if (is_output == prefer_output) else port_line_height
            distance = abs(float(worldPos[1]) - row_center_y) + side_bias
            if closest_distance is None or distance < closest_distance:
                closest_distance = distance
                closest_hover = (nodeId, pin_name, is_output)
    return closest_hover


def _findRelationshipRowHover(session, node, nodeId, worldPos):
    _temp_link = getattr(session, "_dragLinkTempLink", None)
    if not session._draggingLink or not getattr(
        _temp_link, "is_relationship_link", False
    ):
        return None
    if getattr(node, "_title_collapsed", False):
        return None
    renderer = node.renderer if node.renderer else session.defaultRenderer
    if not renderer:
        return None
    if (
        worldPos[0] < node.position[0]
        or worldPos[0] > node.position[0] + node.size[0]
    ):
        return None

    is_relationship_pin_for_node = getattr(
        node,
        "is_relationship_pin",
        lambda _pin_name, _is_output: False,
    )
    output_row_kinds = list(node.outputRowKinds)
    output_row_slots = list(node.outputRowSlots)
    port_start_y, port_line_height = session._getRowHitMetrics(node, renderer)

    closest_hover = None
    closest_distance = None
    for i, pinName in enumerate(getattr(node, "outputPins", [])):
        if not is_relationship_pin_for_node(pinName, True):
            continue
        if i < len(output_row_kinds) and output_row_kinds[i] == 2:
            continue
        row_slot = output_row_slots[i] if i < len(output_row_slots) else i
        row_y = port_start_y + row_slot * port_line_height
        row_y1 = row_y + port_line_height
        if worldPos[1] < row_y or worldPos[1] > row_y1:
            continue
        port_pos = session._getPortPosition(node, pinName, True)
        row_center_y = (
            float(port_pos[1])
            if port_pos is not None
            else row_y + port_line_height * 0.5
        )
        distance = abs(float(worldPos[1]) - row_center_y)
        if closest_distance is None or distance < closest_distance:
            closest_distance = distance
            closest_hover = (nodeId, pinName, True)
    return closest_hover


def _relationshipDragRowHover(session, worldPos, portExtent):
    """Whole-row relationship/property drop target during a relationship drag.

    Returns ``(nodeId, pinName, isOutput)`` for the relationship or property
    row under ``worldPos``, or ``None``. Only active while dragging a
    relationship link; the port glyphs themselves are hit by the C++
    ``portAtPoint`` pass in :meth:`_updateHoveredPort`.
    """
    _temp_link = getattr(session, "_dragLinkTempLink", None)
    if not session._draggingLink or not getattr(
        _temp_link, "is_relationship_link", False
    ):
        return None

    candidateNodes = []
    if session.nodeIdUnderCursor and session.nodeIdUnderCursor in session.nodes:
        candidateNodes.append(session.nodeIdUnderCursor)
    queryBounds = Gf.Range2d(
        Gf.Vec2d(worldPos[0] - portExtent, worldPos[1] - portExtent),
        Gf.Vec2d(worldPos[0] + portExtent, worldPos[1] + portExtent),
    )
    nearbyNodeIds, _ = session._spatialIndex.queryRegion(queryBounds)
    for nodeId in nearbyNodeIds:
        if nodeId not in candidateNodes:
            candidateNodes.append(nodeId)

    for nodeId in candidateNodes:
        node = session.nodes.get(nodeId)
        if node is None or not node.renderer:
            continue
        rowHover = session._findRelationshipRowHover(node, nodeId, worldPos)
        if rowHover is None:
            rowHover = session._findPropertyRowHover(node, nodeId, worldPos)
        if rowHover is not None:
            return rowHover
    return None


def _getRowHitMetrics(session, node, renderer):
    # Read from the cached layout (single source of truth) so hover row bands
    # match the rendered rows exactly. port_start_y is the band-area top (world);
    # row_slot * port_line_height gives each band top, [top, top+line_height].
    port_line_height = node.layoutPortLineHeight
    if port_line_height <= 0.0:
        # Layout not computed yet — degrade without crashing.
        port_line_height = max(renderer.getPortWidth() * 2.0, 16.0)
    return node.position[1] + node.layoutPortStartY, port_line_height


def _valueCellAtPoint(session, worldPoint):
    """The value cell under a WORLD position, or None."""
    if not session._cachedShowAttributeValues:
        return None
    x, y = session._asWorldXY(worldPoint)
    nodeId = session.nodeIdUnderCursor
    if not nodeId or nodeId not in session.nodes:
        nodeId = session._getNodeIdAtWorldPos(Gf.Vec2d(x, y))
    if not nodeId or nodeId not in session.nodes:
        return None
    node = session.nodes[nodeId]
    # The paint pass skips cells below _cachedValueMinPixelHeight; testing
    # what is not drawn would arm invisible cells, and costs a full
    # row-geometry walk per mouse-move for nothing.
    if (
        float(node.layoutPortLineHeight) * session.zoom
        < float(session._cachedValueMinPixelHeight)
    ):
        return None
    primPath = _nodeIdPrimPath(nodeId)
    for row, rect, subs, _h in session._valueRowGeometry(node):
        if not (rect.top <= y <= rect.bottom):
            continue
        if not valueCell.rect_contains(rect, x, y):
            continue
        # The gaps between sub-cells belong to the cell too: a press that
        # lands a pixel off a component must not fall through to a node
        # drag, so it resolves to the nearest component instead.
        index = min(
            range(len(subs)),
            key=lambda i: abs(x - (subs[i].left + subs[i].right) * 0.5),
        )
        for i, sub in enumerate(subs):
            if valueCell.rect_contains(sub, x, y):
                index = i
                break
        return legacy_symbol("_ValueHit")(nodeId, primPath, row.property_name, index, subs[index], row)
    return None


def _findRowEdgeDragStart(session, node, worldPos):
    """Resolve a press near a node's left/right edge to ``(pin, is_output)``
    for starting a new connection.

    Only the outer tenth of the node width on each side starts a connection:
    a press in the left band starts an input-side drag, the right band an
    output-side drag. A press in the middle of the row, on the title (above
    the first row), or below the last row falls through to a node-body drag
    (moving the node). A row is grabbable from its side even when no pin
    glyph is drawn (REQ 3 hides it until the pin is connected or dragged) -
    aim near the node edge rather than the inward-offset row label.
    """
    if getattr(node, "_title_collapsed", False):
        return None
    renderer = node.renderer if node.renderer else session.defaultRenderer
    if not renderer:
        return None
    nx = float(node.position[0])
    nw = float(node.size[0])
    if worldPos[0] < nx or worldPos[0] > nx + nw:
        return None
    # Only the outer tenth of each side starts a connection; the middle 80%
    # stays a node-body drag handle for moving the node.
    edge_band = nw * 0.1
    if worldPos[0] >= nx + nw - edge_band:
        is_output = True
    elif worldPos[0] <= nx + edge_band:
        is_output = False
    else:
        return None
    pin_name = session._pinAtRowEdge(node, worldPos, is_output)
    if pin_name is None:
        return None
    return (pin_name, is_output)


def _rowEdgePinCandidates(session, node, is_output):
    """(pin_name, row_slot) pairs that own a port on the ``is_output`` side.

    Output candidates include real output pins plus dual pins (whose right
    edge mirrors an input row); input candidates likewise include real input
    pins plus output-dual pins (whose left edge mirrors an output row). So a
    press on either edge of any dual row resolves to the right pin regardless
    of which list backs it.
    """
    candidates = []
    if is_output:
        out_pins = getattr(node, "outputPins", [])
        out_slots = list(node.outputRowSlots)
        out_kinds = list(node.outputRowKinds)
        for i, pin in enumerate(out_pins):
            if i < len(out_kinds) and out_kinds[i] == 2:
                continue
            candidates.append((pin, out_slots[i] if i < len(out_slots) else i))
        out_set = set(out_pins)
        dual = getattr(node, "_dual_pin_names", set())
        in_pins = getattr(node, "inputPins", [])
        in_slots = list(node.inputRowSlots)
        in_kinds = list(node.inputRowKinds)
        for i, pin in enumerate(in_pins):
            if pin not in dual or pin in out_set:
                continue
            if i < len(in_kinds) and in_kinds[i] == 2:
                continue
            candidates.append((pin, in_slots[i] if i < len(in_slots) else i))
    else:
        in_pins = getattr(node, "inputPins", [])
        in_slots = list(node.inputRowSlots)
        in_kinds = list(node.inputRowKinds)
        for i, pin in enumerate(in_pins):
            if i < len(in_kinds) and in_kinds[i] == 2:
                continue
            candidates.append((pin, in_slots[i] if i < len(in_slots) else i))
        in_set = set(in_pins)
        out_dual = getattr(node, "_output_dual_pin_names", set())
        out_pins = getattr(node, "outputPins", [])
        out_slots = list(node.outputRowSlots)
        out_kinds = list(node.outputRowKinds)
        for i, pin in enumerate(out_pins):
            if pin not in out_dual or pin in in_set:
                continue
            if i < len(out_kinds) and out_kinds[i] == 2:
                continue
            candidates.append((pin, out_slots[i] if i < len(out_slots) else i))
    return candidates


def _pinAtRowEdge(session, node, worldPos, is_output):
    """Pin whose row band contains ``worldPos[1]`` on the ``is_output`` side."""
    renderer = node.renderer if node.renderer else session.defaultRenderer
    if not renderer:
        return None
    port_start_y, port_line_height = session._getRowHitMetrics(node, renderer)
    best = None
    best_distance = None
    for pin_name, row_slot in session._rowEdgePinCandidates(node, is_output):
        row_y = port_start_y + row_slot * port_line_height
        if worldPos[1] < row_y or worldPos[1] > row_y + port_line_height:
            continue
        port_pos = session._getPortPosition(node, pin_name, is_output)
        row_center_y = (
            float(port_pos[1])
            if port_pos is not None
            else row_y + port_line_height * 0.5
        )
        distance = abs(float(worldPos[1]) - row_center_y)
        if best_distance is None or distance < best_distance:
            best_distance = distance
            best = pin_name
    return best


def _findArrowheadUnderCursor(session, worldPos):
    """Index into self.links of the relationship link whose arrowhead is
    under worldPos, or -1. Grabbing the arrowhead (the link's target end)
    starts a reconnect; dropping it on empty space disconnects the link.
    """
    arrow_length = max(10.0 / max(session.zoom, 1e-6), 2.0)
    arrow_width = max(8.0 / max(session.zoom, 1e-6), 2.0)
    hit_radius = max(arrow_length, arrow_width)
    hitRadiusSq = hit_radius * hit_radius
    best = -1
    best_distance = None
    for i, link in enumerate(session.links):
        if not bool(getattr(link, "is_relationship_link", False)):
            continue
        if getattr(link, "isDangling", False):
            continue
        dx = worldPos[0] - float(link.end[0])
        dy = worldPos[1] - float(link.end[1])
        distance = dx * dx + dy * dy
        if distance <= hitRadiusSq and (
            best_distance is None or distance < best_distance
        ):
            best_distance = distance
            best = i
    return best


def _findDanglingIndicatorUnderCursor(session, worldPos):
    """Find which dangling link's circle indicator is under the cursor.

    Returns the index into self.links of the dangling link whose indicator
    contains worldPos, or -1 if none.
    """
    INDICATOR_RADIUS = 6.0
    HIT_RADIUS = INDICATOR_RADIUS + 4.0
    hitRadiusSq = HIT_RADIUS * HIT_RADIUS

    for i, link in enumerate(session.links):
        if not link.isDangling:
            continue
        cx, cy = link.end[0], link.end[1]
        dx = worldPos[0] - cx
        dy = worldPos[1] - cy
        if dx * dx + dy * dy <= hitRadiusSq:
            return i
    return -1


def _findDanglingLinkAtPort(session, worldPos):
    """Find a dangling link whose present-node port is under worldPos.

    Returns the index into self.links, or -1 if none.
    """
    for i, link in enumerate(session.links):
        if not link.isDangling:
            continue
        if link.sourceNodeId in session.nodes:
            nodeId = link.sourceNodeId
            portName = link.sourcePort
            isOutput = True
        elif link.targetNodeId in session.nodes:
            nodeId = link.targetNodeId
            portName = link.targetPort
            isOutput = False
        else:
            continue
        node = session.nodes.get(nodeId)
        if not node:
            continue
        renderer = node.renderer if node.renderer else session.defaultRenderer
        if not renderer:
            continue
        portPos = session._getPortPosition(node, portName, isOutput)
        if not portPos:
            continue
        hitRadius = renderer.getPortWidth() * session._cachedPortHitRadiusMultiplier
        dx = worldPos[0] - portPos[0]
        dy = worldPos[1] - portPos[1]
        if dx * dx + dy * dy <= hitRadius * hitRadius:
            return i
    return -1


def _updateHoveredPort(session, pos):
    """
    Update which port (if any) the cursor is hovering over.

    Args:
        pos: Screen position of cursor (QPoint)

    Returns:
        bool: True if hover state changed, False otherwise
    """
    worldMousePos = (QtCore.QPointF(pos) / session.zoom) + QtCore.QPointF(
        session.panX, session.panY
    )
    worldPos = Gf.Vec2d(worldMousePos.x(), worldMousePos.y())

    # Hit radius = the drawn port circle (renderer.getPortWidth() ==
    # nodePortWidth / 2) scaled by the configured multiplier. One radius for
    # every port kind, matching what is drawn.
    portWidth = session.defaultRenderer.getPortWidth() if session.defaultRenderer else 8.0
    hitRadius = portWidth * session._cachedPortHitRadiusMultiplier

    # Single C++ hit-test over every node's ports (normal / folded-header /
    # dual / output-dual / synthetic relationship / collapsed aggregate),
    # spatially rejected to the cursor's neighbourhood inside portAtPoint.
    hit = session._nodeRenderManager.portAtPoint(
        live_graph_for(session),
        worldPos[0],
        worldPos[1],
        hitRadius,
    )
    if hit and hit["found"]:
        return session._setHoveredPort(
            (hit["nodeId"], hit["portName"], hit["isOutput"])
        )

    # During a relationship-link drag an attribute can also land on a whole
    # relationship / property row (a wider target than the port glyph).
    rowHover = session._relationshipDragRowHover(worldPos, portWidth * 2.0)
    if rowHover is not None:
        return session._setHoveredPort(rowHover)

    # No port found - clear hover if needed
    if session._hoveredPort is not None:
        session._hoveredPort = None
        return True

    return False  # No change


def _setHoveredPort(session, newHover):
    """Update _hoveredPort, returning True iff it actually changed."""
    if session._hoveredPort != newHover:
        session._hoveredPort = newHover
        return True
    return False


def _updateNodeUnderCursor(session, pos):
    with legacy_symbol("_ProfileSection")(session._profiler, "Update Node Under Cursor"):
        worldMousePos = (QtCore.QPointF(pos) / session.zoom) + QtCore.QPointF(
            session.panX, session.panY
        )
        mousePoint = Gf.Vec2d(worldMousePos.x(), worldMousePos.y())
        session.nodeIdUnderCursor = session._getNodeIdAtWorldPos(mousePoint)


def _centerOnNode(session, node, animate=True):
    nodeCenter = node.position + node.size * 0.5

    # Calculate the viewport size in world coordinates
    vpWidth = session.width() / session.zoom
    vpHeight = session.height() / session.zoom

    # Calculate target pan position
    targetPanX = nodeCenter[0] - vpWidth * 0.5
    targetPanY = nodeCenter[1] - vpHeight * 0.5

    if animate:
        # Set up animated pan with cached speed
        panSpeed = session._cachedPanAnimationSpeed

        session._panXAnim.current = session.panX
        session._panXAnim.target = targetPanX
        session._panXAnim.speed = panSpeed

        session._panYAnim.current = session.panY
        session._panYAnim.target = targetPanY
        session._panYAnim.speed = panSpeed

        session._panAnimating = True
    else:
        # Immediate jump
        session.panX = targetPanX
        session.panY = targetPanY
        session._panAnimating = False

    session.update()


def _setZoom(session, newZoom):
    center = Gf.Vec2d(session.width() * 0.5, session.height() * 0.5)
    session._zoomAroundPoint(newZoom, center)
    session.update()


def _zoomAroundPoint(session, newZoom, focusPoint):
    """Zoom the view around a specific point.

    Zoom limits:
    - Min zoom: graph bounds occupy about 25% of screen (can zoom out 4x beyond fit)
    - Max zoom: a typical node (200x100) takes up about 1/5 of the screen
    """
    # Calculate min zoom so graph bounds occupy ~25% of screen
    # This means we can zoom out 4x beyond the "fit to screen" level
    minZoom = 0.001
    graphBounds = session.minimap.getGraphBounds()
    if not graphBounds.IsEmpty():
        graphSize = graphBounds.GetSize()
        if graphSize[0] > 0 and graphSize[1] > 0:
            # Calculate zoom where graph fills screen, then allow 4x more zoom out
            # (graph at 25% of screen = 4x zoom out from fill)
            zoomForWidth = session.width() / graphSize[0] if graphSize[0] > 0 else 1.0
            zoomForHeight = (
                session.height() / graphSize[1] if graphSize[1] > 0 else 1.0
            )
            fitZoom = min(zoomForWidth, zoomForHeight)
            minZoom = fitZoom * 0.25  # Allow zooming out to 25% of fit
            minZoom = max(0.001, minZoom)

    # Calculate max zoom so one node takes up about 1/5 of the screen
    # Typical node size is around 200x100 units
    typicalNodeWidth = 200.0
    typicalNodeHeight = 100.0
    # Node should be ~1/5 of screen, so screen = 5 * node
    maxZoomForWidth = (
        session.width() / (typicalNodeWidth * 5.0) if typicalNodeWidth > 0 else 100.0
    )
    maxZoomForHeight = (
        session.height() / (typicalNodeHeight * 5.0)
        if typicalNodeHeight > 0
        else 100.0
    )
    # Use the larger zoom (more zoomed in) but cap at reasonable maximum
    maxZoom = min(max(maxZoomForWidth, maxZoomForHeight), 100.0)
    # Ensure max is at least greater than min
    maxZoom = max(maxZoom, minZoom * 2.0)

    newZoom = max(minZoom, min(newZoom, maxZoom))
    focus = Gf.Vec2d(focusPoint[0], focusPoint[1])
    delta = focus * (1.0 / session.zoom - 1.0 / newZoom)
    session.panX += delta[0]
    session.panY += delta[1]
    session.zoom = newZoom


def navigateBackward(session):
    """Navigate backward (toward inputs/sources) using the [ key.

    Behavior:
    - If a link is selected: jump to the source node (data provider)
    - If a node is selected: select the first input link
    - If the node has no inputs: swap direction and select first output link
    """
    link = session._getFirstSelectedLink()
    node = session._getFirstSelectedNode()

    if link and not node:
        session._jumpToSourceNode(link)
    elif node:
        session._selectFirstLinkInDirection(node, "input")


def navigateForward(session):
    """Navigate forward (toward outputs/targets) using the ] key.

    Behavior:
    - If a link is selected: jump to the target node (data receiver)
    - If a node is selected: select the first output link
    - If the node has no outputs: swap direction and select first input link
    """
    link = session._getFirstSelectedLink()
    node = session._getFirstSelectedNode()

    if link and not node:
        session._jumpToTargetNode(link)
    elif node:
        session._selectFirstLinkInDirection(node, "output")


def _jumpToSourceNode(session, link):
    session._showHotkeyPopup("[", "left")

    # Track direction for subsequent pin selection
    session._lastJumpDirection = "source"

    # Get the data source node (the node providing data via its output)
    sourceNodeId = getattr(link, "data_sourceNodeId", None)

    # Check if this is a dangling link
    if link.isDangling and sourceNodeId and sourceNodeId not in session.nodes:
        # Get the link index
        linkIndex = -1
        for i, l in enumerate(session.links):
            if l is link:
                linkIndex = i
                break

        # Check if this is the same dangling link we tried to follow before
        if linkIndex == session._lastDanglingLinkIndex:
            session._danglingLinkFollowCount += 1
            if session._danglingLinkFollowCount >= 1:
                # Second attempt - add the missing node
                if session._addNodeFromDanglingLink(link):
                    session._lastDanglingLinkIndex = -1
                    session._danglingLinkFollowCount = 0
                    # Now jump to the newly added node
                    if sourceNodeId in session.nodes:
                        session._jumpToSourceNodeInternal(link, sourceNodeId)
                return
        else:
            # First time selecting this dangling link - just show it's selected
            session._lastDanglingLinkIndex = linkIndex
            session._danglingLinkFollowCount = 0
            session._showPopupMessage("Follow again to add node")
            return

    if not sourceNodeId or sourceNodeId not in session.nodes:
        return

    session._jumpToSourceNodeInternal(link, sourceNodeId)


def _jumpToTargetNode(session, link):
    session._showHotkeyPopup("]", "right")

    # Track direction for subsequent pin selection
    session._lastJumpDirection = "target"

    # Get the data target node (the node receiving data via its input)
    targetNodeId = getattr(link, "data_targetNodeId", None)

    # Check if this is a dangling link
    if link.isDangling and targetNodeId and targetNodeId not in session.nodes:
        # Get the link index
        linkIndex = -1
        for i, l in enumerate(session.links):
            if l is link:
                linkIndex = i
                break

        # Check if this is the same dangling link we tried to follow before
        if linkIndex == session._lastDanglingLinkIndex:
            session._danglingLinkFollowCount += 1
            if session._danglingLinkFollowCount >= 1:
                # Second attempt - add the missing node
                if session._addNodeFromDanglingLink(link):
                    session._lastDanglingLinkIndex = -1
                    session._danglingLinkFollowCount = 0
                    # Now jump to the newly added node
                    if targetNodeId in session.nodes:
                        session._jumpToTargetNodeInternal(link, targetNodeId)
                return
        else:
            # First time selecting this dangling link - just show it's selected
            session._lastDanglingLinkIndex = linkIndex
            session._danglingLinkFollowCount = 0
            session._showPopupMessage("Follow again to add node")
            return

    if not targetNodeId or targetNodeId not in session.nodes:
        return

    session._jumpToTargetNodeInternal(link, targetNodeId)


def _jumpToSourceNodeInternal(session, link, sourceNodeId):
    """Internal helper to complete the jump to source node."""
    sourceNode = session.nodes[sourceNodeId]




    for i, l in enumerate(session.links):
        if l is link:
            session._lastOutputLinkIndex = i
            break

    # Clear current selection and select the source node
    session.clearSelection()
    session.clearLinkSelection()
    _selection.select_node(session, sourceNode.id)
    session._lastSelectedNode = sourceNode

    # Reset dangling link tracking
    session._lastDanglingLinkIndex = -1
    session._danglingLinkFollowCount = 0

    # Center on the node (maintains current zoom)
    session._centerOnNode(sourceNode)

    # Sync selection to primtree
    session._syncSelectionToPrimtree()


def _jumpToTargetNodeInternal(session, link, targetNodeId):
    """Internal helper to complete the jump to target node."""
    targetNode = session.nodes[targetNodeId]




    for i, l in enumerate(session.links):
        if l is link:
            session._lastInputLinkIndex = i
            break

    # Clear current selection and select the target node
    session.clearSelection()
    session.clearLinkSelection()
    _selection.select_node(session, targetNode.id)
    session._lastSelectedNode = targetNode

    # Reset dangling link tracking
    session._lastDanglingLinkIndex = -1
    session._danglingLinkFollowCount = 0

    # Center on the node (maintains current zoom)
    session._centerOnNode(targetNode)

    # Sync selection to primtree
    session._syncSelectionToPrimtree()


def _navigateAlongRelationshipLink(session, link, worldPos):
    """Jump to the endpoint of ``link`` farthest from ``worldPos``.

    Returns True when navigation occurred. Used by the double-click
    handler so users can follow a relationship into a connected node
    that may be scrolled outside the current viewport.
    """
    sourceNodeId = getattr(link, "data_sourceNodeId", "") or getattr(
        link, "sourceNodeId", ""
    )
    targetNodeId = getattr(link, "data_targetNodeId", "") or getattr(
        link, "targetNodeId", ""
    )

    startPos = getattr(link, "start", None)
    endPos = getattr(link, "end", None)
    prefer_target = True
    if startPos is not None and endPos is not None:
        dx_start = float(worldPos[0]) - float(startPos[0])
        dy_start = float(worldPos[1]) - float(startPos[1])
        dx_end = float(worldPos[0]) - float(endPos[0])
        dy_end = float(worldPos[1]) - float(endPos[1])
        prefer_target = (dx_start * dx_start + dy_start * dy_start) <= (
            dx_end * dx_end + dy_end * dy_end
        )

    if prefer_target and targetNodeId and targetNodeId in session.nodes:
        session._jumpToTargetNodeInternal(link, targetNodeId)
        return True
    if not prefer_target and sourceNodeId and sourceNodeId in session.nodes:
        session._jumpToSourceNodeInternal(link, sourceNodeId)
        return True
    # Fall back to whichever endpoint is reachable.
    if targetNodeId and targetNodeId in session.nodes:
        session._jumpToTargetNodeInternal(link, targetNodeId)
        return True
    if sourceNodeId and sourceNodeId in session.nodes:
        session._jumpToSourceNodeInternal(link, sourceNodeId)
        return True
    return False


def _clearValueInteractionState(session):
    """Cancel value interactions before detaching their graph."""
    session._cancelMung()
    session._valueHover = None
    session._valueFlash = None
    if session._valueCursorSet is not None:
        session._valueCursorSet = None
        session.setCursor(QtCore.Qt.ArrowCursor)
    session._valueEditTarget = None
    session._valueEditInput.clear()
    session._valueEditFresh = True
    session._valueEditError = False
    session._tokenPopup = None
    # The fitted-text cache is keyed by node id, so a rebuilt graph must
    # not inherit it (stale entries would only miss on their component
    # keys, but clearing bounds the map's growth across reloads).
    session._valueFitCache.clear()


def _updateAnimator(session):
    """Advance the animator by the elapsed frame time."""
    if not session.frameTimer.isValid():
        session.frameTimer.start()
        session.animator.update(0)
    else:
        nsecsElapsed = session.frameTimer.nsecsElapsed()
        session.frameTimer.restart()
        dt = nsecsElapsed / 1e9
        session.animator.update(dt)


def _updatePanAnimation(session):
    """Update pan position from animation and check for completion."""
    if not session._panAnimating:
        return
    session.panX = session._panXAnim.current
    session.panY = session._panYAnim.current

    panXDone = abs(session._panXAnim.current - session._panXAnim.target) < 0.5
    panYDone = abs(session._panYAnim.current - session._panYAnim.target) < 0.5
    if panXDone and panYDone:
        session.panX = session._panXAnim.target
        session.panY = session._panYAnim.target
        session._panAnimating = False


def _updateKeyboardState(session):
    """Poll keyboard modifiers and update animation state."""
    if session.animator.isAnimating():
        session.update()
    else:
        session.frameTimer.invalidate()


def _startLinkDrag(session, nodeId, portName, isOutput):
    """
    Begin dragging a new link from a port.

    Args:
        nodeId: ID of the source node
        portName: Name of the source port
        isOutput: True if dragging from output port, False for input port
    """
    session._draggingLink = True
    session._dragLinkSourceNode = nodeId
    session._dragLinkSourcePort = portName
    session._dragLinkSourceIsOutput = isOutput
    session._dragLinkSyntheticTarget = None
    session._dragLinkResolvedTarget = None
    _start_node = session.nodes.get(session._dragLinkSourceNode)
    session._dragLinkTempLink.is_relationship_link = (
        _start_node is not None
        and _start_node.is_relationship_pin(
            str(portName), session._dragLinkSourceIsOutput
        )
    )
    session._dragLinkTempLink.sourcePropertyName = ""
    session._dragLinkTempLink.targetPropertyName = ""

    # Initialize temporary link
    node = session.nodes[nodeId]
    portPos = session._getPortPosition(node, portName, isOutput)

    # Link renderer expects start=output, end=input for correct bezier direction.
    # When dragging from an input port, the fixed port is the "end" (input side)
    # and the cursor will be the "start" (output side).
    if isOutput:
        session._dragLinkTempLink.sourceNodeId = nodeId
        session._dragLinkTempLink.sourcePort = portName
        session._dragLinkTempLink.targetNodeId = ""
        session._dragLinkTempLink.targetPort = ""
        if session._dragLinkTempLink.is_relationship_link:
            session._dragLinkTempLink.sourcePropertyName = str(portName)
        session._dragLinkTempLink.start = portPos
        session._dragLinkTempLink.end = portPos
    else:
        session._dragLinkTempLink.sourceNodeId = ""
        session._dragLinkTempLink.sourcePort = ""
        session._dragLinkTempLink.targetNodeId = nodeId
        session._dragLinkTempLink.targetPort = portName
        if session._dragLinkTempLink.is_relationship_link:
            session._dragLinkTempLink.targetPropertyName = str(portName)
        session._dragLinkTempLink.end = portPos
        session._dragLinkTempLink.start = portPos

    session._dragLinkValidTarget = False

    if not isOutput and not session._reconnectingLink:
        existingLink = session._findLinkToInput(nodeId, portName)
        if existingLink and not getattr(existingLink, "isDangling", False):
            session._reconnectingLink = True
            session._reconnectCapture = _editing._capture_reconnect(session, existingLink)
            session._reconnectOldSourceNodeId = existingLink.sourceNodeId
            session._reconnectOldSourcePort = existingLink.sourcePort
            session._reconnectOldTargetNodeId = existingLink.targetNodeId
            session._reconnectOldTargetPort = existingLink.targetPort
            session._reconnectOldSourcePropertyName = str(
                getattr(existingLink, "sourcePropertyName", "")
            )
            session._reconnectOldTargetPropertyName = str(
                getattr(existingLink, "targetPropertyName", "")
            )
            session._removeLinkFromGraph(
                existingLink.sourceNodeId,
                existingLink.sourcePort,
                existingLink.targetNodeId,
                existingLink.targetPort,
                sourcePropertyName=str(
                    getattr(existingLink, "sourcePropertyName", "")
                ),
                targetPropertyName=str(
                    getattr(existingLink, "targetPropertyName", "")
                ),
            )


def _snapLinkDragToPort(session, nodeId, portName, isOutput, relationship_hover):
    """Snap the temporary drag link to a hovered port and record the resolved target."""
    targetNode = session.nodes[nodeId]
    if relationship_hover:
        # Attribute → relationship pin: store a resolved target so
        # _completeLinkDrag uses it directly instead of falling back
        # to _hoveredPort, which would apply the output-swap logic
        # and incorrectly invert source/target routing.
        targetPropertyName = session._resolvePortPropertyName(
            targetNode, portName, isOutput
        )
        session._dragLinkResolvedTarget = (
            nodeId,
            portName,
            isOutput,
            targetPropertyName,
        )
        portPos = session._getPortPosition(targetNode, portName, isOutput)
        session._dragLinkTempLink.targetNodeId = nodeId
        session._dragLinkTempLink.targetPort = portName
        session._dragLinkTempLink.end = portPos
    else:
        portPos = session._getPortPosition(targetNode, portName, isOutput)
        if isOutput:
            session._dragLinkTempLink.sourceNodeId = nodeId
            session._dragLinkTempLink.sourcePort = portName
            session._dragLinkTempLink.start = portPos
        else:
            session._dragLinkTempLink.targetNodeId = nodeId
            session._dragLinkTempLink.targetPort = portName
            session._dragLinkTempLink.end = portPos


def _updateLinkDrag(session, screenPos):
    """
    Update the temporary link being dragged.

    Args:
        screenPos: Screen position of cursor (QPoint)
    """
    worldMousePos = (QtCore.QPointF(screenPos) / session.zoom) + QtCore.QPointF(
        session.panX, session.panY
    )
    worldPos = Gf.Vec2d(worldMousePos.x(), worldMousePos.y())
    session._dragLinkCursorPos = worldPos

    # Link renderer expects start=output, end=input for correct bezier direction.
    # When dragging from an output port, cursor moves the "end" (input side).
    # When dragging from an input port, cursor moves the "start" (output side).
    if session._dragLinkSourceIsOutput:
        session._dragLinkTempLink.targetNodeId = ""
        session._dragLinkTempLink.targetPort = ""
        session._dragLinkTempLink.targetPropertyName = ""
        session._dragLinkTempLink.end = worldPos
    else:
        session._dragLinkTempLink.sourceNodeId = ""
        session._dragLinkTempLink.sourcePort = ""
        session._dragLinkTempLink.sourcePropertyName = ""
        session._dragLinkTempLink.start = worldPos

    # Check if hovering over a valid target port
    session._dragLinkValidTarget = False
    session._dragLinkSyntheticTarget = None
    session._dragLinkResolvedTarget = None

    if session._hoveredPort:
        nodeId, portName, isOutput = session._hoveredPort

        # Validate: output can only connect to input (and vice versa)
        relationship_drag = getattr(
            session._dragLinkTempLink, "is_relationship_link", False
        )
        _hover_node = session.nodes.get(nodeId)
        relationship_hover = _hover_node is not None and getattr(
            _hover_node, "is_relationship_pin", lambda *_: False
        )(str(portName), isOutput)
        if relationship_drag:
            if nodeId in session.nodes and not (
                nodeId == session._dragLinkSourceNode
                and portName == session._dragLinkSourcePort
                and isOutput == session._dragLinkSourceIsOutput
            ):
                targetNode = session.nodes[nodeId]
                targetPropertyName = session._resolvePortPropertyName(
                    targetNode,
                    portName,
                    isOutput,
                )
                linkTargetIsOutput = not bool(session._dragLinkSourceIsOutput)
                session._dragLinkResolvedTarget = (
                    nodeId,
                    portName,
                    linkTargetIsOutput,
                    targetPropertyName,
                )
                session._dragLinkValidTarget = True
                session._dragLinkTempLink.is_relationship_link = True
                portPos = session._getLinkEndpointPosition(
                    targetNode,
                    portName,
                    linkTargetIsOutput,
                    targetPropertyName,
                    preferPropertySide=relationship_drag,
                )
                if linkTargetIsOutput:
                    session._dragLinkTempLink.sourceNodeId = nodeId
                    session._dragLinkTempLink.sourcePort = portName
                    session._dragLinkTempLink.sourcePropertyName = targetPropertyName
                    session._dragLinkTempLink.start = portPos
                else:
                    session._dragLinkTempLink.targetNodeId = nodeId
                    session._dragLinkTempLink.targetPort = portName
                    session._dragLinkTempLink.targetPropertyName = targetPropertyName
                    session._dragLinkTempLink.end = portPos
                return
        elif (
            isOutput != session._dragLinkSourceIsOutput or relationship_hover
        ) and not (
            nodeId == session._dragLinkSourceNode
            and portName == session._dragLinkSourcePort
        ):
            # Valid direction: opposite port types, or attribute dragged onto a
            # relationship pin (USD relationships are directionless so the
            # output/input distinction is relaxed for relationship drop targets).
            session._dragLinkValidTarget = True
            session._snapLinkDragToPort(nodeId, portName, isOutput, relationship_hover)
            return

    if getattr(session._dragLinkTempLink, "is_relationship_link", False):
        targetNodeId = session.nodeIdUnderCursor
        if not targetNodeId:
            hover_margin = max(2.0, 4.0 / max(float(session.zoom), 1e-6))
            targetNodeId = session._getNodeIdAtWorldPos(worldPos, margin=hover_margin)
        if targetNodeId and targetNodeId in session.nodes:
            targetNode = session.nodes[targetNodeId]
            # Restrict the prim-target drop zone to the title bar area at the top of
            # the node. Without this, dropping on a property row (especially when the
            # relationship pin is itself the first property) creates a prim-target
            # connection — which surprises users who meant to drop on the property's
            # port or to cancel the drag. Self-prim-targets remain allowed as long
            # as the drop lands inside the title bar.
            renderer = getattr(targetNode, "renderer", None) or getattr(
                session, "defaultRenderer", None
            )
            if renderer is not None:
                get_metrics = getattr(session, "_getRowHitMetrics", None)
                if get_metrics is not None:
                    port_start_y, _ = get_metrics(targetNode, renderer)
                    if worldPos[1] >= port_start_y:
                        return
            targetIsOutput = not bool(session._dragLinkSourceIsOutput)
            portPos = session._getNodeTopCenterPosition(
                targetNode,
            )
            session._dragLinkSyntheticTarget = (
                targetNodeId,
                "",
                targetIsOutput,
                "",
            )
            session._dragLinkValidTarget = True
            session._dragLinkTempLink.is_relationship_link = True
            if targetIsOutput:
                session._dragLinkTempLink.sourceNodeId = targetNodeId
                session._dragLinkTempLink.sourcePort = ""
                session._dragLinkTempLink.sourcePropertyName = ""
                session._dragLinkTempLink.start = portPos
            else:
                session._dragLinkTempLink.targetNodeId = targetNodeId
                session._dragLinkTempLink.targetPort = ""
                session._dragLinkTempLink.targetPropertyName = ""
                session._dragLinkTempLink.end = portPos


def _completeLinkDrag(session):
    """
    Complete link drag - create connection if valid target.

    This is called when the mouse is released during a link drag.
    If a valid target port is hovered, creates the connection.
    If the target is a collapsed node with multiple pins, shows a
    context menu to let the user choose which pin to connect to.
    Otherwise (released on empty space), cancels the drag.
    """
    targetData = session._dragLinkResolvedTarget or session._dragLinkSyntheticTarget
    _temp_link = getattr(session, "_dragLinkTempLink", None)
    relationship_drag = getattr(_temp_link, "is_relationship_link", False)
    if targetData is None and session._hoveredPort and not relationship_drag:
        hoveredNodeId, hoveredPortName, hoveredIsOutput = session._hoveredPort
        targetData = (hoveredNodeId, hoveredPortName, hoveredIsOutput, "")
    if not session._dragLinkValidTarget or not targetData:
        # Cancelled - released on empty space or invalid target
        session._dragLinkSyntheticTarget = None
        session._dragLinkResolvedTarget = None
        if session._reconnectingLink:
            session._finishReconnectDisconnect()
        return

    targetNodeId, targetPortName, targetIsOutput, targetPropertyName = targetData
    usingSyntheticTarget = targetData == session._dragLinkSyntheticTarget

    # Check if target node is title-collapsed with multiple pins on this side
    if (
        not relationship_drag
        and not usingSyntheticTarget
        and targetNodeId in session.nodes
    ):
        targetNode = session.nodes[targetNodeId]
        if getattr(targetNode, "_title_collapsed", False):
            # Get the original pins for this side
            if targetIsOutput:
                originalPins = list(
                    getattr(targetNode, "_original_output_pins", None)
                    or targetNode.outputPins
                )
            else:
                originalPins = list(
                    getattr(targetNode, "_original_input_pins", None)
                    or targetNode.inputPins
                )
            if len(originalPins) > 1:
                # Show context menu to choose pin
                session._showPinSelectionMenu(
                    targetNodeId,
                    originalPins,
                    targetIsOutput,
                )
                return
            elif len(originalPins) == 1:
                # Only one pin, use it directly
                targetPortName = originalPins[0]

    # Normalize so we know which is input and which is output
    target_node_model = session.nodes.get(targetNodeId)
    target_is_relationship = (
        target_node_model is not None
        and target_node_model.is_relationship_pin(
            str(targetPortName), targetIsOutput
        )
    )
    if relationship_drag:
        if session._dragLinkSourceIsOutput:
            outputNodeId, outputPortName = (
                session._dragLinkSourceNode,
                session._dragLinkSourcePort,
            )
            inputNodeId, inputPortName = targetNodeId, targetPortName
            outputPropertyName = str(session._dragLinkSourcePort)
            inputPropertyName = targetPropertyName
        else:
            outputNodeId, outputPortName = targetNodeId, targetPortName
            inputNodeId, inputPortName = (
                session._dragLinkSourceNode,
                session._dragLinkSourcePort,
            )
            outputPropertyName = targetPropertyName
            inputPropertyName = str(session._dragLinkSourcePort)
    elif target_is_relationship:
        # Attribute → relationship pin: preserve the drag-source's original
        # direction so the relationship-owner ends up on the opposite endpoint
        # and create_connection can find it via GetRelationship(target_port).
        if session._dragLinkSourceIsOutput:
            outputNodeId, outputPortName = (
                session._dragLinkSourceNode,
                session._dragLinkSourcePort,
            )
            inputNodeId, inputPortName = targetNodeId, targetPortName
        else:
            outputNodeId, outputPortName = targetNodeId, targetPortName
            inputNodeId, inputPortName = (
                session._dragLinkSourceNode,
                session._dragLinkSourcePort,
            )
        outputPropertyName = ""
        inputPropertyName = ""
    elif targetIsOutput:
        # Target is output, source must be input - swap them
        outputNodeId, outputPortName = targetNodeId, targetPortName
        inputNodeId, inputPortName = (
            session._dragLinkSourceNode,
            session._dragLinkSourcePort,
        )
        outputPropertyName = ""
        inputPropertyName = ""
    else:
        # Target is input, source must be output
        inputNodeId, inputPortName = targetNodeId, targetPortName
        outputNodeId, outputPortName = (
            session._dragLinkSourceNode,
            session._dragLinkSourcePort,
        )
        outputPropertyName = ""
        inputPropertyName = ""

    if session._reconnectingLink and (
        outputNodeId == session._reconnectOldSourceNodeId
        and outputPortName == session._reconnectOldSourcePort
        and inputNodeId == session._reconnectOldTargetNodeId
        and inputPortName == session._reconnectOldTargetPort
    ):
        session._cancelLinkReconnect()
        return

    # Reject exact duplicate connections
    if session._hasExactLink(
        outputNodeId,
        outputPortName,
        inputNodeId,
        inputPortName,
        outputPropertyName,
        inputPropertyName,
    ):
        if session._reconnectingLink:
            session._cancelLinkReconnect()
        return

    # Check if target input already has a connection
    oldLink = (
        None
        if relationship_drag or target_is_relationship
        else session._findLinkToInput(inputNodeId, inputPortName)
    )
    if oldLink:
        # Highlight old link in red for brief moment
        oldLink.highlighted = True
        oldLink.highlightColor = (1.0, 0.0, 0.0, 1.0)
        session._linksNeedSync = True
        session.update()

        # Snapshot and consume reconnect state now so a new reconnect
        # started during the highlight delay cannot overwrite it.
        reconnect_state = None
        if session._reconnectingLink:
            reconnect_state = (_editing._reconnect_endpoints(session)
                               if isinstance(session.nodeGraph.getStage(), Usd.Stage) else (
                                   session._reconnectOldSourceNodeId, session._reconnectOldSourcePort,
                                   session._reconnectOldTargetNodeId, session._reconnectOldTargetPort,
                                   session._reconnectOldSourcePropertyName,
                                   session._reconnectOldTargetPropertyName,
                               ))
            session._clearReconnectState()

        # Use QTimer to remove highlight after 200ms, then create new connection
        from PySide6 import QtCore

        QtCore.QTimer.singleShot(
            200,
            lambda: session._finishConnectionReplacement(
                oldLink,
                outputNodeId,
                outputPortName,
                inputNodeId,
                inputPortName,
                reconnect_state,
                outputPropertyName,
                inputPropertyName,
            ),
        )
    else:
        # No existing connection, create directly
        session._createConnection(
            outputNodeId,
            outputPortName,
            inputNodeId,
            inputPortName,
            sourcePropertyName=outputPropertyName,
            targetPropertyName=inputPropertyName,
        )
    session._dragLinkSyntheticTarget = None
    session._dragLinkResolvedTarget = None


def _startLinkReconnect(session, linkIndex, worldClickPos):
    """Disconnect a link from its nearest end and start dragging to reconnect.

    The link is removed visually (local graph only) while the user drags.
    USD is not modified until the drag completes, so cancelling restores
    the original connection and a successful reconnection is a single undo.
    """
    link = session.links[linkIndex]

    is_relationship_link = bool(getattr(link, "is_relationship_link", False))

    if is_relationship_link:
        # Relationship links always anchor on the source (the relationship
        # pin) because the target is a whole-node prim target, not a pin.
        anchorNodeId = link.sourceNodeId
        anchorPort = link.sourcePort
        anchorIsOutput = True
    else:
        startPos = link.start
        endPos = link.end
        startDistSq = (worldClickPos[0] - startPos[0]) ** 2 + (
            worldClickPos[1] - startPos[1]
        ) ** 2
        endDistSq = (worldClickPos[0] - endPos[0]) ** 2 + (
            worldClickPos[1] - endPos[1]
        ) ** 2

        if startDistSq < endDistSq:
            anchorNodeId = link.targetNodeId
            anchorPort = link.targetPort
            anchorIsOutput = False
        else:
            anchorNodeId = link.sourceNodeId
            anchorPort = link.sourcePort
            anchorIsOutput = True

    session._reconnectingLink = True
    session._reconnectCapture = _editing._capture_reconnect(session, link)
    session._reconnectOldSourceNodeId = link.sourceNodeId
    session._reconnectOldSourcePort = link.sourcePort
    session._reconnectOldTargetNodeId = link.targetNodeId
    session._reconnectOldTargetPort = link.targetPort
    session._reconnectOldSourcePropertyName = str(
        getattr(link, "sourcePropertyName", "")
    )
    session._reconnectOldTargetPropertyName = str(
        getattr(link, "targetPropertyName", "")
    )

    session._removeLinkFromGraph(
        link.sourceNodeId,
        link.sourcePort,
        link.targetNodeId,
        link.targetPort,
        sourcePropertyName=str(getattr(link, "sourcePropertyName", "")),
        targetPropertyName=str(getattr(link, "targetPropertyName", "")),
    )

    if anchorNodeId not in session.nodes:
        session._cancelLinkReconnect()
        return

    session._startLinkDrag(anchorNodeId, anchorPort, anchorIsOutput)

    if anchorIsOutput:
        session._dragLinkTempLink.end = worldClickPos
    else:
        session._dragLinkTempLink.start = worldClickPos


def _clearReconnectState(session):
    """Zero reconnect bookkeeping fields."""
    session._reconnectingLink = False
    session._reconnectOldSourceNodeId = None
    session._reconnectOldSourcePort = None
    session._reconnectOldTargetNodeId = None
    session._reconnectOldTargetPort = None
    session._reconnectOldSourcePropertyName = ""
    session._reconnectOldTargetPropertyName = ""
    session._reconnectCapture = None


def _cancelLinkReconnect(session):
    """Restore the original link when reconnection fails (error recovery)."""
    srcId = session._reconnectOldSourceNodeId
    srcPort = session._reconnectOldSourcePort
    tgtId = session._reconnectOldTargetNodeId
    tgtPort = session._reconnectOldTargetPort
    srcPropName = session._reconnectOldSourcePropertyName
    tgtPropName = session._reconnectOldTargetPropertyName
    capture = getattr(session, "_reconnectCapture", None)
    session._clearReconnectState()
    if isinstance(capture, _editing.ReconnectCapture):
        _editing._refresh_connections(session, capture.order)
        return

    srcNode = session.nodes.get(srcId)
    tgtNode = session.nodes.get(tgtId)
    if srcNode and tgtNode:
        session._addLinkToGraph(
            srcId,
            srcPort,
            tgtId,
            tgtPort,
            srcNode,
            tgtNode,
            sourcePropertyName=srcPropName,
            targetPropertyName=tgtPropName,
        )


def _finishReconnectDisconnect(session):
    """Delete the original connection when dropped on empty space."""
    if not isinstance(session.nodeGraph.getStage(), Usd.Stage):
        session._cancelLinkReconnect()
        return None
    capture = _editing._reconnect_endpoints(session)
    session._clearReconnectState()
    return _editing._dispatch_connection(session, _intents.Disconnect(
        capture.endpoints, description="Disconnect", prior_order=capture.order))


def _finalizeNodeDrag(session):
    """Finalize a node drag: author the moved positions as one ``SetPositions``."""
    # Capture old positions (pre-drag) and new positions (post-drag)
    # before ending the drags.
    old_positions = {}
    new_positions = {}
    for nid, node in session.nodes.items():
        if node.selected and node._dragging:
            old_positions[nid] = (node._position[0], node._position[1])
            if node._dragPosition is not None:
                new_positions[nid] = (
                    node._dragPosition[0],
                    node._dragPosition[1],
                )

    def finish():
        for node in session.nodes.values():
            if node.selected:
                node.endDrag()

    if new_positions:
        _editing.edit_node_positions(session, new_positions, "Move Nodes", finish,
                                     old_display=old_positions, warn=True)
        return
    finish()
    Tf.Status(
        f"_finalizeNodeDrag: old_positions={len(old_positions)}, "
        f"new_positions={len(new_positions)}"
    )


def _dispatch_gesture(session, intent, fallback):
    """Dispatch a gesture intent, or run the fallback without a registry.

    Doubles that never ran ``__init__`` carry no command registry; they
    take the fallback, which is the same core the registered handler runs
    for a real view, so both paths stay behavior-identical.
    """
    registry = getattr(session, "_commandRegistry", None)
    if registry is None:
        return fallback()
    return registry.dispatch(intent)


def begin_node_drag(session, node_id, toggle):
    """Select the pressed node and begin dragging the selection."""
    clickedNode = session.nodes[node_id]
    if not toggle:
        if not clickedNode.selected:
            session.clearSelection()
            session.clearLinkSelection()
        _selection.select_node(session, clickedNode.id)
    else:
        _selection.select_node(session, clickedNode.id, toggle=True)
    session.draggingNodes = True

    # Bring the clicked node to front. Node-background quads are
    # regenerated from node.zOrder every frame, so the box raises
    # for free; for text we patch only this node's depth in the held
    # vertex buffer (O(node glyphs)). We must NOT set
    # self.textChanged here — that re-lays out every node's text and
    # cost ~2s for a dozen nodes due to the O(N^2) string-by-string
    # Python<->C++ vertex marshalling.
    session._nextZOrder += 1
    clickedNode.zOrder = session._nextZOrder
    session.textRenderer.patchNodeTextDepth(clickedNode)
    # Node-quad depth is baked at generation; re-bumping z-order needs
    # a regen (the selection-set check above misses a re-click on an
    # already-selected node).
    session._nodeRenderManager.markNodeQuadDirty(True)
    # The title icon's depth is also baked at generation, but the icon
    # path only rebuilds on a content change (which selection skips for
    # perf). Without this, the icon stays at its old depth and the
    # re-raised node quad occludes it (the icon visibly drops on
    # select). markIconsDirty re-bakes it at the new zOrder next frame,
    # reading the snapshot the node-quad path re-syncs this same frame,
    # so the icon rides to front with the node.
    session._cppIconRenderer.markIconsDirty()

    # Begin drag on all selected nodes for batched USD writes
    for node in session.nodes.values():
        if node.selected:
            node.beginDrag()

    # Update link selection based on current mode
    session._updateLinkSelectionFromNodes()


def move_dragged_nodes(session, dx, dy):
    """Move every selected node by a world-space delta."""
    movedNodeIds = set()
    for node in session.nodes.values():
        if node.selected:
            node.position = node.position + Gf.Vec2d(dx, dy)
            movedNodeIds.add(node.id)
            # Cheap render-offset move (text + quad ride one frame).
            session._nodeTransformFrame.translate(node.id, dx, dy)

    # Refresh derived state for the dragged nodes (the reconcile is
    # skipped while dragging). This does not advance the reconcile
    # watermark, so the release frame reconciles these nodes once more
    # from their final positions.
    session._applyMovedNodeDerivedState(movedNodeIds)


def begin_marquee(session, origin, mode):
    """Arm a marquee selection from a world-space origin point."""
    session._marqueeBase = session._selection.copy()
    session._marqueeMode = mode
    session.marqueeActive = True
    session.marqueeStart = QtCore.QPointF(origin[0], origin[1])
    session.marqueeCurrent = QtCore.QPointF(origin[0], origin[1])


def update_marquee(session, current):
    """Extend the marquee rectangle and reselect from its base."""
    session.marqueeCurrent = QtCore.QPointF(current[0], current[1])
    session._updateMarqueeSelection()


def finish_marquee(session):
    """Commit the marquee selection and disarm the rectangle."""
    session._updateMarqueeSelection()
    session.marqueeActive = False
    session._marqueeBase = _selection.empty_selection(session)
    if session._selectedLinks and not session._selectedNodes:
        session._syncLinkSelectionToPrimtree()


def pan_viewport(session, dx, dy):
    """Pan the viewport by a screen-space pixel delta."""
    session.panX -= dx / session.zoom
    session.panY -= dy / session.zoom


def zoom_viewport(session, focus, zoom):
    """Zoom the viewport around a screen-space focus point."""
    session._zoomAroundPoint(zoom, focus)


def guards_qt_boundary(handler):
    """Stop a Python exception escaping into Qt's virtual dispatch.

    These handlers override C++ virtuals, so an exception raised inside one has
    to be carried back out through shiboken. That path is not robust in this
    PySide build: a mouse release whose handler raised took the process down
    with SIGSEGV inside PepException_GetArgs, reading 0xffffffffffffffff, with
    no traceback -- so the Python bug that started it was invisible, which is
    the worst part.

    event()'s own `except RuntimeError` cannot cover this. It wraps
    super().event(), and super().event() is where the boundary crash happens,
    so it only ever sees the failures shiboken survived long enough to report.
    Catching here, before the exception is handed back to C++, is what keeps
    the process alive AND produces a traceback to act on.

    The event is dropped, which for a mouse or key handler means one lost
    interaction rather than a lost session.
    """
    @functools.wraps(handler)
    def guarded(self, event):
        try:
            return handler(self, event)
        except Exception:
            Tf.Warn("%s.%s raised; the event was dropped. This is a bug -- "
                    "please report the traceback:\n%s"
                    % (type(self).__name__, handler.__name__,
                       traceback.format_exc()))
            return None

    return guarded


# One value cell under the cursor. ``rect`` is the SUB-cell (one component of
# a vector), which is the unit everything downstream edits.
_ValueHit = namedtuple("_ValueHit", "nodeId primPath propertyName comp rect row")


