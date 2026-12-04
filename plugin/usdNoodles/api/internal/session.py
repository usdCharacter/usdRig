#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""``EditorSession``: one graph editor's host-neutral state and operations.

The session owns what the editor knows apart from any toolkit: the view
model (camera, selection, gestures, settings), the graph (``nodeGraph``)
and its derived indexes, the ``Editor`` and the command registry, the
undo history binding, the stage lifecycle service, the node libraries
and factory, and the host ports (the usdview api, the selection sink and
the ``StagePort``). The graph handlers (population and reconcile, links,
selection, editing, gestures and picking) are bound here and take the
session as their first argument.

What only a canvas can do (repaint, measure its size, the render caches,
popups, the text-input and token widgets, GL context calls) is reached
through ``canvas``, the object hosting the session. ``CANVAS_PORT`` lists
every name the handlers reach on it; each is a ``_CanvasAttribute`` that
reads, writes or deletes that name on the canvas at call time, so a
canvas that replaces one (a test's ``patch.object``) is seen at once.
Nothing else on the canvas is reachable from the session.

``VIEW_MODEL_FORWARDS`` keeps the old flat names of the view-model state
(``zoom``, ``draggingNodes``, ``_cachedLinkLineWidth``, ...) readable and
writable on the session, each forwarding to one attribute of
``viewModel``, while the handlers still spell them that way.

The session imports no toolkit and no host: the composer injects the
config provider, the native animator, spatial index and temporary link.
"""

from __future__ import annotations

import traceback
import types

from pxr import Gf, Tf, Usd

from UsdNoodles.model import intents as _intents
from UsdNoodles.viewmodel import GraphEditorViewModel

from ...nodeFactory import NodeFactory
from ...nodeGraph import NodeGraph
from ...nodeLibs.registry import NodeLibraryRegistry
from ...widgets import valueCell
from ...graphview import editing as _editing
from ...graphview import interaction as _interaction
from ...graphview import intents as _graphview_intents
from ...graphview import model as _graphview_model
from ...graphview import selection as _selection
from ...graphview import stage_adapter


# Names the session reaches on its canvas. Each is installed on
# EditorSession as a _CanvasAttribute: reading, writing or deleting it
# acts on the canvas object at that moment.
CANVAS_PORT = (
    # Qt widget calls: repaint, size, cursor, GL context.
    "update", "width", "height", "setCursor", "setUpdatesEnabled",
    "context", "makeCurrent", "doneCurrent",
    # The graph-replaced signal and the owner-thread posting service.
    "nodeGraphReplaced", "_isOwnerThread", "_postOwnerCallback", "_postDeferred",
    # Messages and popups the canvas shows.
    "_showPopupMessage", "_showWarningPopup", "_showHotkeyPopup",
    "_showPinSelectionMenu", "_startValueFlash", "_afterUsdviewRefresh",
    # Render resources and caches (graphview/render*.py, resources.py).
    "initialized", "fontAtlas", "textRenderer", "linkRenderer",
    "defaultRenderer", "_cppIconRenderer", "_nodeRenderManager",
    "_nodeTransformFrame", "_profiler", "frameTimer", "minimap",
    "_cachedRenderConfig", "_clearRenderCache", "_clearPendingRenderCache",
    "_hasCurrentRenderContext", "_invalidateGraphGeometry",
    "_resetRenderCachesAfterBulkMove", "_seedNodeZOrders",
    "_deferRenderCacheClear", "_renderCacheClearPending",
    "_valueGlyph", "_valueTextBand", "liveGraph",
    # Text-input, token-popup, tooltip and value-cursor widget state.
    "_renameInput", "_valueEditInput", "_tokenPopup", "_tokenPopupList",
    "_tooltipTimer", "_tooltipScreenPos", "_valueCursorSet", "_valueFlash",
    # The canvas' own teardown, which also closes this session.
    "_disposeView",
)

# (old flat name, view-model part, attribute of that part); a part of
# None means the view model's own attribute. The handlers still spell the
# view-model state by these names; each forwards to ``viewModel``.
VIEW_MODEL_FORWARDS = (
    ("zoom", "viewport", "zoom"),
    ("panX", "viewport", "pan_x"),
    ("panY", "viewport", "pan_y"),
    ("_panXAnim", "viewport", "pan_x_anim"),
    ("_panYAnim", "viewport", "pan_y_anim"),
    ("_panAnimating", "viewport", "pan_animating"),
    ("drawLinks", "display", "draw_links"),
    ("drawNodes", "display", "draw_nodes"),
    ("drawText", "display", "draw_text"),
    ("linkDimming", "display", "link_dimming"),
    ("_selection", None, "selection"),
    ("_marqueeBase", "marquee", "base"),
    ("_marqueeMode", "marquee", "mode"),
    ("marqueeActive", "marquee", "active"),
    ("draggingNodes", "pointer", "dragging_nodes"),
    ("spacePressed", "pointer", "space_pressed"),
    ("ctrlPressedOnMouseDown", "pointer", "ctrl_on_press"),
    ("nodeIdUnderCursor", "hover", "node_id"),
    ("_linkUnderCursor", "hover", "link_index"),
    ("_hoveredPort", "hover", "port"),
    ("_valueHover", "hover", "value"),
    ("_tooltipProperty", "hover", "tooltip_property"),
    ("_draggingLink", "link_drag", "active"),
    ("_dragLinkSourceNode", "link_drag", "source_node"),
    ("_dragLinkSourcePort", "link_drag", "source_port"),
    ("_dragLinkSourceIsOutput", "link_drag", "source_is_output"),
    ("_dragLinkCursorPos", "link_drag", "cursor"),
    ("_dragLinkValidTarget", "link_drag", "valid_target"),
    ("_dragLinkSyntheticTarget", "link_drag", "synthetic_target"),
    ("_dragLinkResolvedTarget", "link_drag", "resolved_target"),
    ("_reconnectingLink", "reconnect", "active"),
    ("_reconnectOldSourceNodeId", "reconnect", "old_source_node"),
    ("_reconnectOldSourcePort", "reconnect", "old_source_port"),
    ("_reconnectOldTargetNodeId", "reconnect", "old_target_node"),
    ("_reconnectOldTargetPort", "reconnect", "old_target_port"),
    ("_reconnectOldSourcePropertyName", "reconnect", "old_source_property"),
    ("_reconnectOldTargetPropertyName", "reconnect", "old_target_property"),
    ("_reconnectCapture", "reconnect", "capture"),
    ("_renamingNodeId", "edit", "renaming_node"),
    ("_valueEditTarget", "edit", "value_target"),
    ("_valueEditFresh", "edit", "value_fresh"),
    ("_valueEditError", "edit", "value_error"),
    ("_mungState", "edit", "mung"),
    ("_mungActive", "edit", "mung_active"),
    ("_currentTimeCode", "edit", "time_code"),
    ("_lastJumpDirection", "navigation", "last_jump_direction"),
    ("_lastSelectedNode", "navigation", "last_selected_node"),
    ("_lastPinIndex", "navigation", "last_pin_index"),
    ("_lastLinkCycleIndex", "navigation", "last_link_cycle_index"),
    ("_lastInputLinkIndex", "navigation", "last_input_link_index"),
    ("_lastOutputLinkIndex", "navigation", "last_output_link_index"),
    ("_lastDanglingLinkIndex", "navigation", "last_dangling_link_index"),
    ("_danglingLinkFollowCount", "navigation", "dangling_follow_count"),
) + tuple(
    # The per-frame settings: _cachedLinkLineWidth -> settings.linkLineWidth.
    ("_cached" + key[0].upper() + key[1:], "settings", key)
    for key in GraphEditorViewModel.SETTING_KEYS
)

# Instance state the session owns besides the view model. Hosts and the
# canvas reach these names on the session (the canvas forwards them).
SESSION_STATE = (
    "canvas", "viewModel", "animator",
    "_hostConnections", "_nodeGraph", "_undoHistory", "_commandRegistry",
    "_editor", "_config",
    "_usdviewApi", "_stagePort", "_selectionSink",
    "_nodeLibraries", "_nodeFactory",
    "_lastPrimTreeSelection", "_linkSelectionMode", "_primTreeAdapter",
    "_frameInPrimTreeOnSelect", "_mungSuppression",
    "_linksNeedSync", "_lastSyncedLinkHover", "_portHighlightsDirty",
    "_reconcilePositionGen", "_reconciledPositionVersions",
    "_dragLinkTempLink", "marqueeStart", "marqueeCurrent", "textChanged",
    "_spatialIndex", "_nextZOrder", "_stageSync",
    # Value-cell layout caches (_initCachedSettings recreates them).
    "_cachedValueTheme", "_valueDigitAdvanceCache", "_valueFitCache",
    "_valueGlyphCache", "_valueAxisWidthCache", "_valueTextBandCache",
    # Set on first use by the handlers.
    "_graphModelState", "_backReferenceLinkDataCache",
    "_marqueeBaseSelectedNodes", "_marqueeBaseSelectedLinks",
    "_marqueePrevSelectedNodes", "_marqueePrevSelectedLinks",
    "_noticeHandler", "_historyReplayGuard",
)


# Session members a host never reaches by the old widget names.
_OWN_ONLY = frozenset(("canvas", "close", "owned_names"))


class _CanvasAttribute:
    """One ``CANVAS_PORT`` name: acts on the session's canvas at call time."""

    __slots__ = ("name",)

    def __init__(self, name):
        self.name = name

    def __get__(self, session, owner=None):
        if session is None:
            return self
        return getattr(session.canvas, self.name)

    def __set__(self, session, value):
        setattr(session.canvas, self.name, value)

    def __delete__(self, session):
        delattr(session.canvas, self.name)


def _view_model_forward(part, name):
    if part is None:
        def owner(session):
            return session.viewModel
    else:
        def owner(session):
            return getattr(session.viewModel, part)

    def get(session):
        return getattr(owner(session), name)

    def put(session, value):
        setattr(owner(session), name, value)

    return property(get, put, doc=f"Forwards to viewModel.{part + '.' if part else ''}{name}.")


def _disconnect(connections):
    while connections:
        signal, callback = connections.pop()
        signal.disconnect(callback)


class _HostStage:
    """The session's StagePort (UsdNoodles.model) over the usdview api it holds.

    Reads ``_usdviewApi`` when asked, never before: a closed editor decides
    to stop before it asks, and a replaced api is read through.
    """

    __slots__ = ("_session",)

    def __init__(self, session):
        self._session = session

    def stage(self):
        api = self._session._usdviewApi
        return api.stage if api else None

    def frame(self):
        api = self._session._usdviewApi
        if not api:
            return Usd.TimeCode.Default()
        return getattr(api, "frame", Usd.TimeCode.Default())


def _isStageViewMidTeardown(session):
    if not session._usdviewApi:
        return False
    try:
        controller = session._usdviewApi._UsdviewApi__appController
        sv = getattr(controller, "_stageView", None)
        return sv is not None and not sv.updatesEnabled()
    except AttributeError:
        return False


def _getNodeGraph(session):
    return session._nodeGraph


def _setNodeGraph(session, value):
    if session._nodeGraph is value:
        return
    session._nodeGraph = value
    if hasattr(session, "_selection"):
        session._selection.update("replace", (), ())
        session._marqueeBase = _selection.empty_selection(session)
        session.marqueeActive = False
    replaced = getattr(session, "nodeGraphReplaced", None)
    if replaced is not None:
        replaced.emit()


def nodes(session):
    return session.nodeGraph.nodes


def links(session):
    return session.nodeGraph.links


def groupStickers(session):
    return session.nodeGraph.groupStickers


def _getLinksChanged(session):
    return session.nodeGraph.linksChanged


def _setLinksChanged(session, value):
    session.nodeGraph.linksChanged = value


def _connect(connections, signal, callback):
    signal.connect(callback)
    connections.append((signal, callback))


def setUsdviewApi(session, usdviewApi):
    if session._stageSync.isClosed():
        return
    _disconnect(session._hostConnections)
    session._usdviewApi = usdviewApi
    dataModel = getattr(usdviewApi, "dataModel", None)
    selection = getattr(dataModel, "selection", None)
    for source, signal_name, callback in (
        (selection, "signalPrimSelectionChanged", session._onPrimSelectionChanged),
        (selection, "signalPropSelectionChanged", session._onPropSelectionChanged),
        (dataModel, "signalStageReplaced", session._onStageReplaced),
        (dataModel, "currentFrameChanged", session._onFrameChanged),
    ):
        signal = getattr(source, signal_name, None)
        if signal is not None:
            _connect(session._hostConnections, signal, callback)

    session._currentTimeCode = stage_adapter._frameOf(
        getattr(usdviewApi, "frame", Usd.TimeCode.Default())
    )


def _onFrameChanged(session, frame):
    """Follow usdview's playhead so time-sampled values read at the frame.

    The SIGNAL's frame, never ``dataModel.currentFrame``: the setter emits
    before it assigns, so reading the model back here gives the PREVIOUS
    frame. (The avar editor records the same trap at
    rigExecUsdview/avarEditorUI.py:573.)

    Guarded explicitly: this is a Qt slot, not a call from inside an
    already-guarded handler, so an exception escaping it would take the
    shiboken path @_guardsQtBoundary exists to keep us off.
    """
    try:
        newTime = stage_adapter._frameOf(frame)
        if newTime == session._currentTimeCode:
            return
        session._currentTimeCode = newTime
        # Only the rows that can change with time need re-reading, but the
        # per-node dict is cheap and dropping it whole cannot go stale.
        for node in session.nodes.values():
            if hasattr(node, "invalidate_value_row"):
                node.invalidate_value_row()
        session.update()
    except Exception:
        Tf.Warn(
            "GraphView._onFrameChanged raised; the frame was ignored:\n%s"
            % traceback.format_exc()
        )


def _initCachedSettings(session):
    """Initialize/update all cached settings from the config.
    Called on init and when settings change."""
    config = session._config()
    # Drop the cached RenderConfig so the next paint rebuilds it from the new
    # settings.
    session._cachedRenderConfig = None
    # The plain per-frame values (_cached<Key>) and the keymap live on the
    # view model.
    session.viewModel.reload_settings(config)
    # Every value-cell colour is derived from the node theme, so a change
    # to the node background or the selection accent carries through to
    # the cells without anyone maintaining a second palette.
    session._cachedValueTheme = valueCell.build_theme(
        config.get("nodeBgHigh", 90),
        config.get("nodeBgLow", 86),
        config.get("selectedNodeStrokeColor", [1.0, 1.0, 0.117, 1.0]),
        config.get("portConnectedFillColor", [0.7, 0.8, 0.0, 1.0]),
        config.get(
            "portDisconnectedFillColor", [0.235, 0.235, 0.235, 1.0]
        ),
        config.get("valueConnectedColor", [0.45, 0.62, 0.85, 1.0]),
        config.get("valueAnimatedColor", [0.95, 0.72, 0.25, 1.0]),
        config.get("valueAuthoredColor", [0.93, 0.93, 0.95, 1.0]),
        config.get("valueFallbackColor", [0.93, 0.93, 0.95, 0.42]),
    )
    # Digit advances are measured once per font size so numbers are set
    # TABULAR: a value dragged from 1.9 to 2.0 must not make the whole
    # number jump sideways because '1' is half the width of '0'.
    session._valueDigitAdvanceCache = {}
    # Paint-pass caches, recreated here (and only here) so a font change
    # cannot leave stale glyphs behind: fitted value texts keyed by
    # (node, property, components, width, font), single-glyph vertices
    # keyed by (character, size), axis-label widths, and text-band
    # geometry. Every key carries what the entry depends on, so a value,
    # layout or font change misses and recomputes instead of going stale.
    session._valueFitCache = {}
    session._valueGlyphCache = {}
    session._valueAxisWidthCache = {}
    session._valueTextBandCache = {}


def _toggleDrawLinks(session, checked):
    session.viewModel.display.draw_links = checked
    session.update()


def _toggleDrawNodes(session, checked):
    session.viewModel.display.draw_nodes = checked
    session.update()


def _toggleDrawText(session, checked):
    session.viewModel.display.draw_text = checked
    session.update()


def _toggleShowAttributeValues(session, checked):
    """Turn the inline value cells on or off.

    Shipped alongside the feature on purpose: the cells WIDEN nodes, so a
    graph laid out before they existed gets denser, and the user needs one
    switch rather than an argument.
    """
    session.viewModel.settings.showAttributeValues = bool(checked)
    session._config().set("showAttributeValues", bool(checked))
    session._clearValueInteractionState()
    # The width reserve is decided by the layout pass, so this is a
    # content change, not a repaint.
    session.textChanged = True
    session.linksChanged = True
    session._nodeRenderManager.invalidateAll()
    session.update()


def _setValueWriteMode(session, mode):
    """Where inline value edits land: auto / default / animation.

    Same three tokens the avar editor and the gizmo toolbar use
    (gizmoMath.WRITE_DEFAULT / WRITE_ANIMATION), so a user who knows one
    knows this one.
    """
    session.viewModel.settings.valueWriteMode = mode
    session._config().set("valueWriteMode", mode)


def _toggleLinkDimming(session, checked):
    session.viewModel.display.set_link_dimming(checked)
    session.update()


def _visibleWorldBounds(session):
    """What the camera currently shows, as a world-space rect.

    ``(panX, panY)`` is its top-left corner; the extent is the canvas size
    divided by the zoom.
    """
    zoom = session.zoom if session.zoom else 1.0
    return Gf.Range2d(
        Gf.Vec2d(session.panX, session.panY),
        Gf.Vec2d(session.panX + session.width() / zoom,
                 session.panY + session.height() / zoom),
    )


def _isVisible(session, bounds):
    """Whether any part of *bounds* falls inside the current view."""
    if bounds.IsEmpty():
        return False
    return not Gf.Range2d.GetIntersection(
        session._visibleWorldBounds(), bounds
    ).IsEmpty()


def _viewportAnchor(session):
    """Top-left of what the camera currently shows, in world space, inset.

    The inset is a fraction of the visible extent rather than a fixed
    distance so it reads as the same margin whatever the zoom.
    """
    visible = session._visibleWorldBounds()
    size = Gf.Vec2d(visible.GetSize())
    return (
        visible.GetMin()[0] + size[0] * 0.05,
        visible.GetMin()[1] + size[1] * 0.05,
    )


def frameAll(session):
    """Frame all nodes in the graph, ignoring current selection."""
    if not session.nodes:
        return

    sceneBounds = Gf.Range2d()
    for node in session.nodes.values():
        nodeBounds = Gf.Range2d(node.position, node.position + node.size)
        sceneBounds = Gf.Range2d.GetUnion(sceneBounds, nodeBounds)

    if sceneBounds.IsEmpty():
        return

    boundsSize = Gf.Vec2d(sceneBounds.GetSize())
    if boundsSize[0] == 0 or boundsSize[1] == 0:
        return

    # Frame with a comfortable margin (1.1 = 10% padding)
    session._frameNodeBounds(sceneBounds, margin=1.1)
    session.update()


def frameScene(session):
    if not session.nodes:
        return

    sink = _selection.selection_sink(session)
    if sink is not None:
        try:
            if sink.available():
                selectedPrims = sink.prims()
                if selectedPrims:
                    matchedNodes = []
                    for prim in selectedPrims:
                        primPathStr = str(prim.GetPath())
                        if primPathStr in session.nodes:
                            matchedNodes.append(session.nodes[primPathStr])

                    if matchedNodes:
                        session.clearSelection()
                        for node in matchedNodes:
                            _selection.select_node(session, node.id)
        except Exception:
            pass

    hasSelection = any(node.selected for node in session.nodes.values())
    sceneBounds = Gf.Range2d()
    selectionBounds = Gf.Range2d()

    for node in session.nodes.values():
        nodeBounds = Gf.Range2d(node.position, node.position + node.size)
        sceneBounds = Gf.Range2d.GetUnion(sceneBounds, nodeBounds)
        if node.selected:
            selectionBounds = Gf.Range2d.GetUnion(selectionBounds, nodeBounds)

    bounds = selectionBounds if hasSelection else sceneBounds
    if bounds.IsEmpty():
        return

    boundsSize = Gf.Vec2d(bounds.GetSize())
    if boundsSize[0] == 0 or boundsSize[1] == 0:
        return

    if hasSelection:
        # Expand bounds to 3x so selection occupies ~1/3 of view
        boundsCenter = Gf.Vec2d(
            (bounds.GetMin()[0] + bounds.GetMax()[0]) * 0.5,
            (bounds.GetMin()[1] + bounds.GetMax()[1]) * 0.5,
        )
        expandedSize = boundsSize * 3.0
        bounds = Gf.Range2d(
            boundsCenter - expandedSize * 0.5, boundsCenter + expandedSize * 0.5
        )
        boundsSize = Gf.Vec2d(bounds.GetSize())

    viewSize = Gf.Vec2d(session.width(), session.height())
    scale = Gf.Vec2d(viewSize[0] / boundsSize[0], viewSize[1] / boundsSize[1])
    session.zoom = min(scale[0], scale[1])

    scaledView = viewSize / session.zoom
    offset = (scaledView - boundsSize) * 0.5
    session.panX = bounds.GetMin()[0] - offset[0]
    session.panY = bounds.GetMin()[1] - offset[1]
    session.update()


def frameSelectionWithConnections(session):
    if not session.nodes:
        return

    selectedNodeIds = set()
    for nodeId, node in session.nodes.items():
        if node.selected:
            selectedNodeIds.add(nodeId)

    if not selectedNodeIds:
        session.frameScene()
        return

    connectedNodeIds = set()
    for nodeId in selectedNodeIds:
        connectedNodeIds.update(session.getConnectedNodes(nodeId))

    allNodeIds = selectedNodeIds | connectedNodeIds

    bounds = Gf.Range2d()
    for nodeId in allNodeIds:
        if nodeId not in session.nodes:
            continue
        node = session.nodes[nodeId]
        nodeBounds = Gf.Range2d(node.position, node.position + node.size)
        bounds = Gf.Range2d.GetUnion(bounds, nodeBounds)

    if not bounds.IsEmpty():
        session._frameNodeBounds(bounds)


def _frameNodeBounds(session, bounds, margin=1.0):
    """Frame the camera to show the given bounds with an optional margin.

    Args:
        bounds: Gf.Range2d containing the bounds to frame
        margin: Scale factor for the view (1.0 = fit exactly, 1.4 = 40% extra space)
    """
    if bounds.IsEmpty():
        return

    boundsSize = Gf.Vec2d(bounds.GetSize())
    if boundsSize[0] == 0 or boundsSize[1] == 0:
        return

    boundsCenter = Gf.Vec2d(
        (bounds.GetMin()[0] + bounds.GetMax()[0]) * 0.5,
        (bounds.GetMin()[1] + bounds.GetMax()[1]) * 0.5,
    )
    expandedSize = boundsSize * margin
    bounds = Gf.Range2d(
        boundsCenter - expandedSize * 0.5, boundsCenter + expandedSize * 0.5
    )
    boundsSize = Gf.Vec2d(bounds.GetSize())

    viewSize = Gf.Vec2d(session.width(), session.height())
    scale = Gf.Vec2d(viewSize[0] / boundsSize[0], viewSize[1] / boundsSize[1])
    session.zoom = min(scale[0], scale[1])

    scaledView = viewSize / session.zoom
    offset = (scaledView - boundsSize) * 0.5
    session.panX = bounds.GetMin()[0] - offset[0]
    session.panY = bounds.GetMin()[1] - offset[1]


def _makeCommandRegistry(session):
    registry = _intents.CommandRegistry()
    for intent_type, method in (
        (_intents.SelectAll, "selectAll"),
        (_intents.ClearSelection, "_clearSelectionAndSync"),
        (_intents.FinishNodeDrag, "_finalizeNodeDrag"),
        (_intents.AutoLayout, "_autoLayoutNodes"),
        (_intents.SaveStage, "_saveStage"),
        (_intents.Undo, "_performUndo"),
        (_intents.Redo, "_performRedo"),
        (_intents.DeleteSelection, "_deleteAllSelected"),
    ):
        registry.register(intent_type, lambda _, method=method: getattr(session, method)())
    registry.register(
        _intents.Navigate,
        lambda request: getattr(session, {
            "backward": "navigateBackward",
            "forward": "navigateForward",
        }[request.direction])(),
    )
    registry.register(
        _intents.BeginNodeDrag,
        lambda request: _interaction.begin_node_drag(
            session, request.node_id, request.toggle
        ),
    )
    registry.register(
        _intents.UpdateNodeDrag,
        lambda request: _interaction.move_dragged_nodes(
            session, request.dx, request.dy
        ),
    )
    registry.register(
        _intents.BeginMarquee,
        lambda request: _interaction.begin_marquee(
            session, request.origin, request.mode
        ),
    )
    registry.register(
        _intents.UpdateMarquee,
        lambda request: _interaction.update_marquee(session, request.current),
    )
    registry.register(
        _intents.FinishMarquee,
        lambda request: _interaction.finish_marquee(session),
    )
    registry.register(
        _intents.Pan,
        lambda request: _interaction.pan_viewport(session, request.dx, request.dy),
    )
    registry.register(
        _intents.Zoom,
        lambda request: _interaction.zoom_viewport(
            session, request.focus, request.zoom
        ),
    )

    return registry


class EditorSession:
    """One graph editor's state and operations, apart from any toolkit.

    ``canvas`` hosts the session (the Qt ``GraphCanvas``, or None headless);
    the session reaches it only through ``CANVAS_PORT``. ``config`` returns
    the settings object (``get``/``set``/``settings``) when called, so a
    replaced config is read through. The composer injects the native
    ``animator`` the view model animates on, the ``spatial_index``, the
    ``temp_link`` drawn while a link is dragged and the initial
    ``link_selection_mode``.
    """

    _AUTO_GRID_COLUMNS = 30
    _AUTO_GRID_GAP = 150.0

    def __init__(self, canvas=None, config=None, *, animator=None,
                 spatial_index=None, temp_link=None, link_selection_mode=None):
        self.canvas = canvas if canvas is not None else types.SimpleNamespace()
        self._config = config
        self._hostConnections = []
        self._nodeGraph = None
        self._undoHistory = None
        self._commandRegistry = self._makeCommandRegistry()
        self._editor = _editing.editor_for_view(self, self._commandRegistry)
        settings = config() if config is not None else None
        # Camera, selection, gesture, display and per-frame settings state
        # live on the view model; VIEW_MODEL_FORWARDS maps the old names.
        self.animator = animator
        port = getattr(canvas, "view_model_port", None)
        self.viewModel = GraphEditorViewModel(
            settings=settings, canvas=port() if callable(port) else None,
            animator=animator,
        )
        self.nodeGraph = NodeGraph()
        self.textChanged = True

        self._usdviewApi = None
        self._stagePort = _HostStage(self)
        self._selectionSink = None
        self._nodeLibraries = NodeLibraryRegistry().discover()
        enabled_names = settings.get("enabledLibraries", None) if settings else None
        if enabled_names is not None:
            for lib in self._nodeLibraries:
                lib.enabled = lib.get_name() in enabled_names
        self._nodeFactory = NodeFactory(self._nodeLibraries)

        self._lastPrimTreeSelection = []
        self._linkSelectionMode = link_selection_mode
        self._primTreeAdapter = _selection.make_prim_tree_adapter(self)
        self._mungSuppression = None
        self._currentTimeCode = Usd.TimeCode.Default()

        self._linksNeedSync = True
        self._lastSyncedLinkHover = -1
        self._portHighlightsDirty = True
        self._reconcilePositionGen = 0
        self._reconciledPositionVersions = {}

        # The temporary LinkData drawn while a link is dragged out of a port.
        self._dragLinkTempLink = temp_link
        self._frameInPrimTreeOnSelect = (
            settings.get("frameInPrimTreeOnSelect", True) if settings else True
        )

        self._spatialIndex = spatial_index
        self._nextZOrder = 0
        self._stageSync = stage_adapter._makeStageSync(self)

    @classmethod
    def owned_names(cls):
        """Every name the session owns: its members, its view-model
        forwards and its instance state (a host forwards these)."""
        members = (name for name, value in vars(cls).items()
                   if not (name.startswith("__") and name.endswith("__"))
                   and not isinstance(value, _CanvasAttribute)
                   and name not in _OWN_ONLY)
        return tuple(dict.fromkeys(
            name for name in (*members, *SESSION_STATE) if name not in _OWN_ONLY))

    def close(self):
        """Disconnect from the host and close the view model."""
        _disconnect(self._hostConnections)
        self._usdviewApi = None
        self._selectionSink = None
        self.viewModel.close()

    # Graph, read through the session.
    nodeGraph = property(_getNodeGraph, _setNodeGraph)
    nodes = property(nodes)
    links = property(links)
    groupStickers = property(groupStickers)
    linksChanged = property(_getLinksChanged, _setLinksChanged)
    _selectedNodes = property(_selection.selected_node_ids)
    _selectedLinks = property(_selection.selected_link_indices)
    _syncingSelection = property(_selection.syncing_selection)

    # Host, camera framing, display toggles, settings.
    setUsdviewApi = setUsdviewApi
    _isStageViewMidTeardown = _isStageViewMidTeardown
    _onFrameChanged = _onFrameChanged
    _initCachedSettings = _initCachedSettings
    _toggleDrawLinks = _toggleDrawLinks
    _toggleDrawNodes = _toggleDrawNodes
    _toggleDrawText = _toggleDrawText
    _toggleShowAttributeValues = _toggleShowAttributeValues
    _setValueWriteMode = _setValueWriteMode
    _toggleLinkDimming = _toggleLinkDimming
    _visibleWorldBounds = _visibleWorldBounds
    _isVisible = _isVisible
    _viewportAnchor = _viewportAnchor
    frameAll = frameAll
    frameScene = frameScene
    frameSelectionWithConnections = frameSelectionWithConnections
    _frameNodeBounds = _frameNodeBounds
    _makeCommandRegistry = _makeCommandRegistry

    # Stage lifecycle, population and reconcile (graphview/stage_adapter.py).
    _onStageReplaced = stage_adapter._onStageReplaced
    _prepareGraphSwitch = stage_adapter.prepareGraphSwitch
    _resetUnboundGraph = stage_adapter.resetUnboundGraph
    _graphScopeParentPath = stage_adapter.graphScopeParentPath
    _validateNodesAgainstStage = stage_adapter.validateNodesAgainstStage
    _adoptPrimsNewToScope = stage_adapter.adoptPrimsNewToScope
    _adoptRenamedPrim = stage_adapter.adoptRenamedPrim
    _remapMovedNodes = stage_adapter.remapMovedNodes
    _handleUsdChanges = stage_adapter.handleUsdChanges
    loadStage = stage_adapter.loadStage
    _populateStage = stage_adapter.populateStage
    _valueRowOnlyChange = staticmethod(stage_adapter._valueRowOnlyChange)
    _isPinPropertyChange = staticmethod(stage_adapter._isPinPropertyChange)
    _reloadLinksFromUSD = stage_adapter._reloadLinksFromUSD
    _reloadCurrentGraph = stage_adapter._reloadCurrentGraph

    # Editing: undo, save, delete, create, rename, connections, values
    # (graphview/editing.py).
    _initUndoTracking = _editing._initUndoTracking
    _performUndo = _editing._performUndo
    _performRedo = _editing._performRedo
    _persistNodePositions = _editing._persistNodePositions
    _saveLayerAsSpelled = staticmethod(_editing._saveLayerAsSpelled)
    _saveStage = _editing._saveStage
    _deleteAllSelected = _editing._deleteAllSelected
    deleteSelectedNodes = _editing.deleteSelectedNodes
    _createNodeFromHotbox = _editing._createNodeFromHotbox
    _resolveParentPath = _editing._resolveParentPath
    _beginRename = _editing._beginRename
    _cancelRename = _editing._cancelRename
    _commitRename = _editing._commitRename
    _autoLayoutNodes = _editing.auto_layout_nodes
    _finishConnectionReplacement = _editing._finishConnectionReplacement
    _createConnection = _editing._createConnection
    _deleteConnection = _editing._deleteConnection
    _applyApiSchemaFromHotbox = _editing._applyApiSchemaFromHotbox
    _showApiSchemaResult = _editing._showApiSchemaResult
    _writeValueComponents = _editing._writeValueComponents
    _updateMung = _editing._updateMung
    _finishMung = _editing._finishMung
    _cancelMung = _editing._cancelMung
    _toggleBoolValue = _editing._toggleBoolValue
    _beginValueEdit = _editing._beginValueEdit
    _cancelValueEdit = _editing._cancelValueEdit
    _commitValueEdit = _editing._commitValueEdit
    _advanceValueEdit = _editing._advanceValueEdit
    _commitTokenPopup = _editing._commitTokenPopup

    # Selection, link selection and the prim-tree mirror
    # (graphview/selection.py).
    linkSelectionMode = property(
        _selection.get_link_selection_mode, _selection.set_link_selection_mode
    )
    _updateLinkSelectionFromNodes = _selection._updateLinkSelectionFromNodes
    _selectLink = _selection._selectLink
    _toggleLinkSelection = _selection._toggleLinkSelection
    _syncLinkSelectionToPrimtree = _selection._syncLinkSelectionToPrimtree
    clearLinkSelection = _selection.clearLinkSelection
    _getFirstSelectedLink = _selection._getFirstSelectedLink
    _selectFirstLinkInDirection = _selection._selectFirstLinkInDirection
    _getFirstSelectedNode = _selection._getFirstSelectedNode
    selectLinkByPinIndex = _selection.selectLinkByPinIndex
    _onPropSelectionChanged = _selection._onPropSelectionChanged
    _onPrimSelectionChanged = _selection._onPrimSelectionChanged
    _syncSelectionToPrimtree = _selection._syncSelectionToPrimtree
    _frameInPrimTree = _selection._frameInPrimTree
    _setLinkSelectionMode = _selection._setLinkSelectionMode
    _toggleFrameInPrimTree = _selection._toggleFrameInPrimTree
    _clearSelectionAndSync = _selection._clearSelectionAndSync
    _selectNodesInMarquee = _selection._selectNodesInMarquee
    _selectLinksInMarquee = _selection._selectLinksInMarquee
    _updateMarqueeSelection = _selection._updateMarqueeSelection
    selectAll = _selection.selectAll
    clearSelection = _selection.clearSelection
    addNodesFromPrimTreeSelection = _selection.addNodesFromPrimTreeSelection
    removeSelectedNodes = _selection.removeSelectedNodes
    _resolveSelectedPrims = _selection._resolveSelectedPrims
    _resolveSelectedParentPrim = _selection._resolveSelectedParentPrim

    # Graph, links, placement and value-row layout (graphview/model.py).
    _addBackReferenceDanglingLinks = _graphview_model.add_back_reference_dangling_links
    _addLinkToGraph = _graphview_model.add_link_to_graph
    _addNewNodeFast = _graphview_model.add_new_node_fast
    _addNodeFromDanglingLink = _graphview_model.add_node_from_dangling_link
    _addNodesFromDanglingLink = _graphview_model.add_nodes_from_dangling_link
    _addPrimAsNode = _graphview_model.add_prim_as_node
    _classifyRelationshipLinkFromUsd = staticmethod(_graphview_model.classify_relationship_link_from_usd)
    _collectSiblingDanglingLinks = _graphview_model.collect_sibling_dangling_links
    _computeLinkBounds = _graphview_model.compute_link_bounds
    _findLinkToInput = _graphview_model.find_link_to_input
    _findPinIndex = _graphview_model.find_pin_index
    _getLinkEndpointPosition = _graphview_model.get_link_endpoint_position
    _getLinksForNodeDirection = _graphview_model.get_links_for_node_direction
    _getLinksForNodeFlat = _graphview_model.get_links_for_node_flat
    _hasExactLink = _graphview_model.has_exact_link
    _invalidateBackReferenceLinkDataCache = _graphview_model.invalidate_back_reference_link_data_cache
    _makeLinkFromUsdData = staticmethod(_graphview_model.make_link_from_usd_data)
    _populateNodeLinksFromPrim = _graphview_model.populate_node_links_from_prim
    _processNodeLinks = _graphview_model.process_node_links
    _rebuildLinks = _graphview_model.rebuild_links
    _reconcileMovedNodes = _graphview_model.reconcile_moved_nodes
    _removeLinkFromGraph = _graphview_model.remove_link_from_graph
    _resolveLinkDisplayPinName = _graphview_model.resolve_link_display_pin_name
    _resolvePortPropertyName = _graphview_model.resolve_port_property_name
    _setupDanglingLinkEndpoint = _graphview_model.setup_dangling_link_endpoint
    _setupLinkEndpoints = _graphview_model.setup_link_endpoints
    _surfaceConnectionEndpointPins = _graphview_model.surface_connection_endpoint_pins
    _syncLinksIfNeeded = _graphview_model.sync_links_if_needed
    _updateLinksForMovedNodes = _graphview_model.update_links_for_moved_nodes
    _updateNodeLinkEndpoints = _graphview_model.update_node_link_endpoints
    _appendTriangleVertices = _graphview_model.append_triangle_vertices
    _applyMovedNodeDerivedState = _graphview_model.apply_moved_node_derived_state
    _batchExtents = _graphview_model.batch_extents
    _getNodeTopCenterPosition = staticmethod(
        _graphview_model.get_node_top_center_position
    )
    _getPortPosition = _graphview_model.get_port_position
    _getPropertyOutputSide = staticmethod(_graphview_model.get_property_output_side)
    _getRelationshipRowEndpointPosition = (
        _graphview_model.get_relationship_row_endpoint_position
    )
    _getVisiblePortPosition = _graphview_model.get_visible_port_position
    _gridPlaceNodes = _graphview_model.grid_place_nodes
    _mirrorPortPosition = staticmethod(_graphview_model.mirror_port_position)
    _nodeHasAuthoredPosition = _graphview_model.node_has_authored_position
    _nodeHasVisiblePort = _graphview_model.node_has_visible_port
    _placeAddedNodes = _graphview_model.place_added_nodes
    _positionNodeInViewport = _graphview_model.position_node_in_viewport
    _pushBelowOccupied = _graphview_model.push_below_occupied
    _updateNodeSpatialBounds = _graphview_model.update_node_spatial_bounds
    getConnectedNodes = _graphview_model.get_connected_nodes
    _asWorldXY = staticmethod(_graphview_model.as_world_xy)
    _editableValueCells = _graphview_model.editable_value_cells
    _findValueRow = _graphview_model.find_value_row
    _valueAxisWidth = _graphview_model.value_axis_width
    _valueCellRectFor = _graphview_model.value_cell_rect_for
    _valueDigitAdvance = _graphview_model.value_digit_advance
    _valueFittedTexts = _graphview_model.value_fitted_texts
    _valueFontSize = _graphview_model.value_font_size
    _valueRowGeometry = _graphview_model.value_row_geometry
    _valueRowLayout = _graphview_model.value_row_layout
    _valueStateColors = _graphview_model.value_state_colors
    _valueTextWidth = _graphview_model.value_text_width

    # Connection records and authoring-layer lookup (graphview/intents.py).
    _collectSelectedLinkData = _graphview_intents._collectSelectedLinkData
    _collectIncidentLinkKeys = _graphview_intents._collectIncidentLinkKeys
    _makeSerializedLinkRecord = staticmethod(_graphview_intents._makeSerializedLinkRecord)
    _deserializeLinkRecord = staticmethod(_graphview_intents._deserializeLinkRecord)
    _linkMatchesRecord = classmethod(_graphview_intents._linkMatchesRecord)
    _expandSdfListOpItems = staticmethod(_graphview_intents._expandSdfListOpItems)
    _buildAttrSearchPaths = staticmethod(_graphview_intents._buildAttrSearchPaths)
    _buildRelSearchEntries = staticmethod(_graphview_intents._buildRelSearchEntries)
    _layerAuthorsAttrConnection = classmethod(_graphview_intents._layerAuthorsAttrConnection)
    _layerAuthorsRelTarget = classmethod(_graphview_intents._layerAuthorsRelTarget)
    _findConnectionAuthoringLayer = _graphview_intents._findConnectionAuthoringLayer
    _findLibraryForPrim = _graphview_intents._findLibraryForPrim

    # Picking, gestures, navigation and animation (graphview/interaction.py).
    _getNodeIdAtWorldPos = _interaction._getNodeIdAtWorldPos
    _getPropertyAtPoint = _interaction._getPropertyAtPoint
    _findPropertyRowHover = _interaction._findPropertyRowHover
    _findRelationshipRowHover = _interaction._findRelationshipRowHover
    _relationshipDragRowHover = _interaction._relationshipDragRowHover
    _getRowHitMetrics = _interaction._getRowHitMetrics
    _valueCellAtPoint = _interaction._valueCellAtPoint
    _findRowEdgeDragStart = _interaction._findRowEdgeDragStart
    _rowEdgePinCandidates = _interaction._rowEdgePinCandidates
    _pinAtRowEdge = _interaction._pinAtRowEdge
    _findArrowheadUnderCursor = _interaction._findArrowheadUnderCursor
    _findDanglingIndicatorUnderCursor = _interaction._findDanglingIndicatorUnderCursor
    _findDanglingLinkAtPort = _interaction._findDanglingLinkAtPort
    _updateHoveredPort = _interaction._updateHoveredPort
    _setHoveredPort = _interaction._setHoveredPort
    _updateNodeUnderCursor = _interaction._updateNodeUnderCursor
    _centerOnNode = _interaction._centerOnNode
    _setZoom = _interaction._setZoom
    _zoomAroundPoint = _interaction._zoomAroundPoint
    navigateBackward = _interaction.navigateBackward
    navigateForward = _interaction.navigateForward
    _jumpToSourceNode = _interaction._jumpToSourceNode
    _jumpToTargetNode = _interaction._jumpToTargetNode
    _jumpToSourceNodeInternal = _interaction._jumpToSourceNodeInternal
    _jumpToTargetNodeInternal = _interaction._jumpToTargetNodeInternal
    _navigateAlongRelationshipLink = _interaction._navigateAlongRelationshipLink
    _clearValueInteractionState = _interaction._clearValueInteractionState
    _updateAnimator = _interaction._updateAnimator
    _updatePanAnimation = _interaction._updatePanAnimation
    _updateKeyboardState = _interaction._updateKeyboardState
    _finalizeNodeDrag = _interaction._finalizeNodeDrag
    _startLinkDrag = _interaction._startLinkDrag
    _snapLinkDragToPort = _interaction._snapLinkDragToPort
    _updateLinkDrag = _interaction._updateLinkDrag
    _completeLinkDrag = _interaction._completeLinkDrag
    _startLinkReconnect = _interaction._startLinkReconnect
    _clearReconnectState = _interaction._clearReconnectState
    _cancelLinkReconnect = _interaction._cancelLinkReconnect
    _finishReconnectDisconnect = _interaction._finishReconnectDisconnect


for _name in CANVAS_PORT:
    if _name in vars(EditorSession):
        raise TypeError(f"EditorSession.{_name} is a canvas name; it may not "
                        "also be a session member")
    setattr(EditorSession, _name, _CanvasAttribute(_name))
for _attribute, _part, _target in VIEW_MODEL_FORWARDS:
    if _attribute in vars(EditorSession):
        raise TypeError(f"EditorSession.{_attribute} already exists; a "
                        "forwarded name may not shadow a member")
    setattr(EditorSession, _attribute, _view_model_forward(_part, _target))
del _name, _attribute, _part, _target
