#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""``GraphCanvas``: the Qt widget that hosts one editor session.

The canvas maps Qt events onto its session's handlers and paints; it owns
only what needs a toolkit or GL: the render resources and caches, the
renderers, the overlay widgets (popups, minimap, hotbox, status), the
text-input and token-popup widgets, the context menu, the shortcuts and
the timers. Everything else (the graph, the view model, the editor, the
host ports) belongs to the session the composer makes for it: it hands
``make_session`` the canvas once the widget exists, and the canvas keeps
the result as ``session``. What the session owns, the canvas reads as
``view.session.<name>``; ``UsdNoodles.api.open_editor`` composes the two.

``view_model_port()`` is the canvas' side of the view model's canvas
port (``WidgetCanvas``): the live graph, the time code, the default
renderer, the animator step, the canvas size and the widget-only overlay
state a frame pins.
"""

from . import events as _events
from .render import renderer as _render
from .render import nodes as _render_nodes
from .render import text as _render_text
from .render import resources as _resources
from .canvas_inputs import WidgetCanvas
from .events import GraphWidgetBase
from .render.live_graph import LiveGraph
from ...widgets import HotkeyPopup, Minimap, NavigationHotkeyPopup, NodeCreationHotbox
from ...widgets.selectableList import SelectableList
from ...widgets.textInputWidget import TextInputWidget
from .resources import make_resources
from UsdNoodles.viewmodel import SessionView


def _connect(connections, signal, callback):
    signal.connect(callback)
    connections.append((signal, callback))


def _disconnect(connections):
    while connections:
        signal, callback = connections.pop()
        signal.disconnect(callback)


def __init__(view, parent=None, *, config, make_session, resources=None):
    GraphWidgetBase.__init__(view, parent)
    view._initOwnerCallbacks()
    view._connections = []
    view._assetsPath = None
    view._configureWidgetFormat()
    # The session owns the graph, the view model, the editor and the host
    # ports; the rest of this widget reads them through it.
    view.session = make_session(view)
    view.lastMousePos = view._widgetPoint()

    if resources is None:
        resources = make_resources()
    view.initialized = False
    view.shaderLibrary = None
    view.linkRenderer = resources.link_renderer
    view.textRenderer = resources.text_renderer
    view.statusOverlay = resources.status_overlay
    view.defaultRenderer = resources.default_renderer
    view.mousePosOnMouseDown = view._widgetPoint()
    view.session.marqueeStart = view._widgetPointF()
    view.session.marqueeCurrent = view._widgetPointF()

    view.hotkeyPopup = HotkeyPopup(view.session.animator)
    view.hotkeyPopup.set_parent_widget(view)
    view.navigationHotkeyPopup = NavigationHotkeyPopup(view.session.animator)
    view.frameTimer = view._widgetElapsedTimer()
    view.minimap = Minimap(view)

    view.nodeCreationHotbox = NodeCreationHotbox(view.session.animator)
    view.nodeCreationHotbox.set_parent_widget(view)
    view._updateNodeCreationHotbox()  # Configure from libraries
    view.nodeCreationHotbox.on_create = SessionView(view.session).create_node_from_hotbox
    view._configureWidgetInput()

    view._previousActiveWindow = None

    view._renameInput = TextInputWidget()
    view._renameInput.placeholder = "prim name"

    view._valueEditInput = TextInputWidget()
    view._valueEditInput.placeholder = "value"
    view._tokenPopup = None
    view._tokenPopupList = SelectableList(max_visible_items=8)
    view._valueCursorSet = None
    view._valueFlash = None

    view._portHitRadiusMultiplierDefault = 1.5

    view._hoveredPortColor = (1.0, 1.0, 0.0, 1.0)  # Yellow

    view._tooltipScreenPos = None  # QPoint for tooltip position
    view._tooltipTimer = view._createTooltipTimer()

    view._contextMenu = None
    view._contextMenuActions = {}
    view._initContextMenu()

    view._setupShortcuts()

    view._preferencesDlg = None

    SessionView(view.session).init_cached_settings()

    settings = config().settings()
    if settings:
        _connect(view._connections, settings.signalSettingChanged, view._onSettingsChanged)

    view.fontAtlas = None

    view._profiler = resources.profiler
    view._profiler.enabled = config().get("enableRenderProfiling", False)
    view._profilingFrameCount = 0

    view._nodeRenderManager = resources.node_render_manager
    view._nodeTransformFrame = resources.node_transform_frame
    view._cachedRenderConfig = None
    view._groupStickerRenderer = resources.group_sticker_renderer

    view._deferRenderCacheClear = False
    view._renderCacheClearPending = False
    # The graph the live native passes and the port hit-test hand the
    # bindings: the session's nodes over the renderer's mirror.
    view.liveGraph = LiveGraph(view)


def _disposeView(view):
    _disconnect(SessionView(view.session).host_connections)
    _disconnect(view._connections)
    SessionView(view.session).usdview_api = None
    SessionView(view.session).selection_sink = None
    view._disposeOwnerCallbacks()
    view.session.viewModel.close()


def view_model_port(view):
    """The view model's canvas port over this widget."""
    return WidgetCanvas(view)


def _onSettingsChanged(view):
    """Called when settings change via preferences dialog.
    Updates cached values so we don't read from config every frame."""
    SessionView(view.session).init_cached_settings()
    view.updateShortcuts()
    settings = view.session.viewModel.settings
    view._profiler.enabled = settings.enableRenderProfiling
    if view._profiler.enabled:
        view._profiler.reset()
    view.session.viewModel.viewport.pan_x_anim.speed = settings.panAnimationSpeed
    view.session.viewModel.viewport.pan_y_anim.speed = settings.panAnimationSpeed
    # Recalculate all node sizes + layouts (font sizes / margins may have
    # changed, which affects the cached layout metrics every renderer reads).
    if view.session.nodeGraph and view.fontAtlas:
        for node in view.session.nodes.values():
            view.session.nodeGraph._calculateNodeSize(
                node,
                view.textRenderer.calculateTextWidth
                if view.textRenderer
                else lambda t, s: s * 5,
                view.fontAtlas,
            )
    view.session.textChanged = True
    view._clearRenderCache()
    view.update()


def _printProfilingStatsIfNeeded(view):
    """Print profiling stats every N frames when profiling is enabled."""
    if view._profiler.enabled:
        view._profilingFrameCount += 1
        print_interval = view.session.viewModel.settings.profilingPrintInterval
        if view._profilingFrameCount >= print_interval:
            view._profiler.printStats()
            view._profilingFrameCount = 0
            view._profiler.reset()


def _afterUsdviewRefresh(view, callback):
    """Run after usdview has rebuilt the prim browser for a namespace edit."""
    _events.start_refresh_timer(view, callback)


class GraphCanvas(GraphWidgetBase):
    """The graph editor's Qt widget: maps events to its session, paints.

    ``make_session(canvas)`` returns the session this canvas hosts;
    ``config()`` returns the settings object the canvas reads;
    ``resources`` are the render resources it paints with
    (``make_resources()`` when omitted).
    """

    __init__ = __init__
    _disposeView = _disposeView
    view_model_port = view_model_port
    _onSettingsChanged = _onSettingsChanged
    _printProfilingStatsIfNeeded = _printProfilingStatsIfNeeded
    _afterUsdviewRefresh = _afterUsdviewRefresh

    # Projection caches and popup timing.
    _worldProjCacheKey = None
    _worldProjCache = None
    _screenProjCacheKey = None
    _screenProjCache = None
    _WARNING_POPUP_DURATION_MS = 1400

    # Mouse events, guarded at the Qt boundary.
    mouseDoubleClickEvent = _events.guards_qt_boundary(_events.mouseDoubleClickEvent)
    mousePressEvent = _events.guards_qt_boundary(_events.mousePressEvent)
    mouseMoveEvent = _events.guards_qt_boundary(_events.mouseMoveEvent)
    mouseReleaseEvent = _events.guards_qt_boundary(_events.mouseReleaseEvent)

    # Value-cell cursor and the property tooltip.
    _updateValueHoverCursor = _events._updateValueHoverCursor
    _showPropertyTooltip = _events._showPropertyTooltip
    _updatePropertyTooltip = _events._updatePropertyTooltip
    _clearPropertyTooltip = _events._clearPropertyTooltip

    # GL lifecycle and render caches (render/resources.py, render/renderer.py).
    initializeGL = _resources.initializeGL
    _reinitializeGL = _resources._reinitializeGL
    resizeGL = _resources.resizeGL
    paintGL = _render.paintGL
    _paintGLInner = _render._paintGLInner
    _renderConfig = _render._renderConfig
    _seedNodeZOrders = _render._seedNodeZOrders
    _worldSpaceProjectionMatrix = _render._worldSpaceProjectionMatrix
    _screenSpaceProjectionMatrix = _render._screenSpaceProjectionMatrix
    _clearRenderCache = _render._clearRenderCache
    _hasCurrentRenderContext = _render._hasCurrentRenderContext
    _clearPendingRenderCache = _render._clearPendingRenderCache
    _clearRenderCacheInContext = _render._clearRenderCacheInContext
    _invalidateGraphGeometry = _render._invalidateGraphGeometry
    _resetRenderCachesAfterBulkMove = _render._resetRenderCachesAfterBulkMove

    # Node-side canvas passes (render/nodes.py); the node quads paint from
    # the frame in _paintGLInner.
    _drawNodeVertices = _render_nodes._drawNodeVertices
    _renderPortHighlightsCpp = _render_nodes._renderPortHighlightsCpp
    paintGroupStickers = _render_nodes.paintGroupStickers
    _relationshipLinkColor = _render_nodes._relationshipLinkColor
    _isPrimTargetRelationshipLink = staticmethod(
        _render_nodes._isPrimTargetRelationshipLink
    )

    # Value cells, rename, mung, token popup and hotkey popups
    # (render/text.py); node text paints from the frame in _paintGLInner.
    _paintValueCells = _render_text._paintValueCells
    _paintValueEditor = _render_text._paintValueEditor
    _emitValueText = _render_text._emitValueText
    _valueTextBand = _render_text._valueTextBand
    _valueGlyph = _render_text._valueGlyph
    _valueBaselineY = _render_text._valueBaselineY
    _appendBoolSwitch = _render_text._appendBoolSwitch
    _appendChevron = _render_text._appendChevron
    _paintNodeRename = _render_text._paintNodeRename
    _paintMungLadder = _render_text._paintMungLadder
    _paintTokenPopup = _render_text._paintTokenPopup
    _activeValueFlash = _render_text._activeValueFlash
    _startValueFlash = _render_text._startValueFlash
    paintHotkeyPopup = _render_text.paintHotkeyPopup
    paintNavigationHotkeyPopup = _render_text.paintNavigationHotkeyPopup
    _paintHotkeyPopups = _render_text._paintHotkeyPopups
