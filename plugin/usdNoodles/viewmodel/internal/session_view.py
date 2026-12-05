#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""``SessionView``: the view's whole surface onto its editor session.

The canvas widget and its event and paint code (``view/internal/``) reach
the session through this object and nothing else that is private: each
member names one operation or piece of state the view may use, and
forwards to the session's own (private, handler-era) name at the moment
it is used. Forwarding late keeps every caller's behaviour exactly what
it was when it spelled ``view.session._name`` itself -- a test that
replaces the session's method with ``patch.object`` is still seen, a
stand-in session works unchanged, and ``getattr(SessionView(s), name,
default)`` falls back as ``getattr(s, "_name", default)`` did.

``SessionView(session)`` is cheap (one slot), so callers make one where
they read. The members are generated from what the view used when it
was introduced; the layer checker counts any private session name the
view still spells (R15; none is left) and the count may only fall, and
the API manifest records the methods, so widening this surface is a
reviewed diff. ``world_point``, ``warn`` and ``status`` are the pxr helpers the
event code needs (``Gf.Vec2d``, ``Tf.Warn``, ``Tf.Status``), so the view
imports no pxr of its own; each is read from pxr when used, so a warning
still reports its caller's line and a patched ``pxr.Tf.Warn`` is seen.
State the session keeps only on its view model (``draw_links``,
``draw_nodes``, ``draw_text``, ``value_edit_error``) is read from
``session.viewModel`` the same late way.
"""

from pxr import Gf, Tf


class _Late:
    """A class attribute that reads ``module.name`` each time it is used.

    The event code calls the pxr function itself (so ``Tf.Warn`` still
    reports the caller's line) and a test that patches ``pxr.Tf.Warn``
    is still seen.
    """

    __slots__ = ("_module", "_name")

    def __init__(self, module, name):
        self._module = module
        self._name = name

    def __get__(self, instance, owner=None):
        return getattr(self._module, self._name)


def _forward(name):
    def get(surface):
        return getattr(surface._session, name)

    def put(surface, value):
        setattr(surface._session, name, value)

    return property(get, put, doc=f"The session's ``{name}``.")


def _view_model(part, name):
    """State the session keeps only on its view model (no flat name)."""
    def get(surface):
        return getattr(getattr(surface._session.viewModel, part), name)

    def put(surface, value):
        setattr(getattr(surface._session.viewModel, part), name, value)

    return property(get, put, doc=f"The session's ``viewModel.{part}.{name}``.")


class SessionView:
    """The view's surface onto one session (see the module docstring)."""

    __slots__ = ("_session",)

    def __init__(self, session):
        self._session = session

    @property
    def session(self):
        """The session this surface forwards to."""
        return self._session

    # pxr helpers the event code needs, so the view imports no pxr.
    world_point = _Late(Gf, "Vec2d")
    warn = _Late(Tf, "Warn")
    status = _Late(Tf, "Status")

    # Operations: each calls the session's handler of the same meaning.
    def add_nodes_from_dangling_link(self, *args, **kwargs):
        """``session._addNodesFromDanglingLink``."""
        return self._session._addNodesFromDanglingLink(*args, **kwargs)

    def advance_value_edit(self, *args, **kwargs):
        """``session._advanceValueEdit``."""
        return self._session._advanceValueEdit(*args, **kwargs)

    def begin_rename(self, *args, **kwargs):
        """``session._beginRename``."""
        return self._session._beginRename(*args, **kwargs)

    def begin_value_edit(self, *args, **kwargs):
        """``session._beginValueEdit``."""
        return self._session._beginValueEdit(*args, **kwargs)

    def cancel_link_reconnect(self, *args, **kwargs):
        """``session._cancelLinkReconnect``."""
        return self._session._cancelLinkReconnect(*args, **kwargs)

    def cancel_mung(self, *args, **kwargs):
        """``session._cancelMung``."""
        return self._session._cancelMung(*args, **kwargs)

    def cancel_rename(self, *args, **kwargs):
        """``session._cancelRename``."""
        return self._session._cancelRename(*args, **kwargs)

    def cancel_value_edit(self, *args, **kwargs):
        """``session._cancelValueEdit``."""
        return self._session._cancelValueEdit(*args, **kwargs)

    def commit_rename(self, *args, **kwargs):
        """``session._commitRename``."""
        return self._session._commitRename(*args, **kwargs)

    def commit_token_popup(self, *args, **kwargs):
        """``session._commitTokenPopup``."""
        return self._session._commitTokenPopup(*args, **kwargs)

    def commit_value_edit(self, *args, **kwargs):
        """``session._commitValueEdit``."""
        return self._session._commitValueEdit(*args, **kwargs)

    def complete_link_drag(self, *args, **kwargs):
        """``session._completeLinkDrag``."""
        return self._session._completeLinkDrag(*args, **kwargs)

    def create_connection(self, *args, **kwargs):
        """``session._createConnection``."""
        return self._session._createConnection(*args, **kwargs)

    def find_arrowhead_under_cursor(self, *args, **kwargs):
        """``session._findArrowheadUnderCursor``."""
        return self._session._findArrowheadUnderCursor(*args, **kwargs)

    def find_dangling_link_at_port(self, *args, **kwargs):
        """``session._findDanglingLinkAtPort``."""
        return self._session._findDanglingLinkAtPort(*args, **kwargs)

    def find_row_edge_drag_start(self, *args, **kwargs):
        """``session._findRowEdgeDragStart``."""
        return self._session._findRowEdgeDragStart(*args, **kwargs)

    def find_value_row(self, *args, **kwargs):
        """``session._findValueRow``."""
        return self._session._findValueRow(*args, **kwargs)

    def finish_mung(self, *args, **kwargs):
        """``session._finishMung``."""
        return self._session._finishMung(*args, **kwargs)

    def finish_reconnect_disconnect(self, *args, **kwargs):
        """``session._finishReconnectDisconnect``."""
        return self._session._finishReconnectDisconnect(*args, **kwargs)

    def get_node_id_at_world_pos(self, *args, **kwargs):
        """``session._getNodeIdAtWorldPos``."""
        return self._session._getNodeIdAtWorldPos(*args, **kwargs)

    def get_property_at_point(self, *args, **kwargs):
        """``session._getPropertyAtPoint``."""
        return self._session._getPropertyAtPoint(*args, **kwargs)

    def init_cached_settings(self, *args, **kwargs):
        """``session._initCachedSettings``."""
        return self._session._initCachedSettings(*args, **kwargs)

    def is_stage_view_mid_teardown(self, *args, **kwargs):
        """``session._isStageViewMidTeardown``."""
        return self._session._isStageViewMidTeardown(*args, **kwargs)

    def is_visible(self, *args, **kwargs):
        """``session._isVisible``."""
        return self._session._isVisible(*args, **kwargs)

    def navigate_along_relationship_link(self, *args, **kwargs):
        """``session._navigateAlongRelationshipLink``."""
        return self._session._navigateAlongRelationshipLink(*args, **kwargs)

    def perform_redo(self, *args, **kwargs):
        """``session._performRedo``."""
        return self._session._performRedo(*args, **kwargs)

    def perform_undo(self, *args, **kwargs):
        """``session._performUndo``."""
        return self._session._performUndo(*args, **kwargs)

    def rebuild_links(self, *args, **kwargs):
        """``session._rebuildLinks``."""
        return self._session._rebuildLinks(*args, **kwargs)

    def reconcile_moved_nodes(self, *args, **kwargs):
        """``session._reconcileMovedNodes``."""
        return self._session._reconcileMovedNodes(*args, **kwargs)

    def select_link(self, *args, **kwargs):
        """``session._selectLink``."""
        return self._session._selectLink(*args, **kwargs)

    def set_link_selection_mode(self, *args, **kwargs):
        """``session._setLinkSelectionMode``."""
        return self._session._setLinkSelectionMode(*args, **kwargs)

    def set_value_write_mode(self, *args, **kwargs):
        """``session._setValueWriteMode``."""
        return self._session._setValueWriteMode(*args, **kwargs)

    def set_zoom(self, *args, **kwargs):
        """``session._setZoom``."""
        return self._session._setZoom(*args, **kwargs)

    def start_link_drag(self, *args, **kwargs):
        """``session._startLinkDrag``."""
        return self._session._startLinkDrag(*args, **kwargs)

    def start_link_reconnect(self, *args, **kwargs):
        """``session._startLinkReconnect``."""
        return self._session._startLinkReconnect(*args, **kwargs)

    def sync_selection_to_primtree(self, *args, **kwargs):
        """``session._syncSelectionToPrimtree``."""
        return self._session._syncSelectionToPrimtree(*args, **kwargs)

    def toggle_bool_value(self, *args, **kwargs):
        """``session._toggleBoolValue``."""
        return self._session._toggleBoolValue(*args, **kwargs)

    def toggle_link_selection(self, *args, **kwargs):
        """``session._toggleLinkSelection``."""
        return self._session._toggleLinkSelection(*args, **kwargs)

    def update_animator(self, *args, **kwargs):
        """``session._updateAnimator``."""
        return self._session._updateAnimator(*args, **kwargs)

    def update_hovered_port(self, *args, **kwargs):
        """``session._updateHoveredPort``."""
        return self._session._updateHoveredPort(*args, **kwargs)

    def update_keyboard_state(self, *args, **kwargs):
        """``session._updateKeyboardState``."""
        return self._session._updateKeyboardState(*args, **kwargs)

    def update_link_drag(self, *args, **kwargs):
        """``session._updateLinkDrag``."""
        return self._session._updateLinkDrag(*args, **kwargs)

    def update_mung(self, *args, **kwargs):
        """``session._updateMung``."""
        return self._session._updateMung(*args, **kwargs)

    def update_node_under_cursor(self, *args, **kwargs):
        """``session._updateNodeUnderCursor``."""
        return self._session._updateNodeUnderCursor(*args, **kwargs)

    def update_pan_animation(self, *args, **kwargs):
        """``session._updatePanAnimation``."""
        return self._session._updatePanAnimation(*args, **kwargs)

    def value_axis_width(self, *args, **kwargs):
        """``session._valueAxisWidth``."""
        return self._session._valueAxisWidth(*args, **kwargs)

    def value_cell_at_point(self, *args, **kwargs):
        """``session._valueCellAtPoint``."""
        return self._session._valueCellAtPoint(*args, **kwargs)

    def value_cell_rect_for(self, *args, **kwargs):
        """``session._valueCellRectFor``."""
        return self._session._valueCellRectFor(*args, **kwargs)

    def value_digit_advance(self, *args, **kwargs):
        """``session._valueDigitAdvance``."""
        return self._session._valueDigitAdvance(*args, **kwargs)

    def value_fitted_texts(self, *args, **kwargs):
        """``session._valueFittedTexts``."""
        return self._session._valueFittedTexts(*args, **kwargs)

    def value_row_geometry(self, *args, **kwargs):
        """``session._valueRowGeometry``."""
        return self._session._valueRowGeometry(*args, **kwargs)

    def value_state_colors(self, *args, **kwargs):
        """``session._valueStateColors``."""
        return self._session._valueStateColors(*args, **kwargs)

    def value_text_width(self, *args, **kwargs):
        """``session._valueTextWidth``."""
        return self._session._valueTextWidth(*args, **kwargs)

    def zoom_around_point(self, *args, **kwargs):
        """``session._zoomAroundPoint``."""
        return self._session._zoomAroundPoint(*args, **kwargs)

    # State, caches and callbacks: read and written on the session.
    auto_layout_nodes = _forward("_autoLayoutNodes")
    cached_enable_render_profiling = _view_model("settings", "enableRenderProfiling")
    cached_link_active_color = _view_model("settings", "linkActiveColor")
    cached_link_line_width = _forward("_cachedLinkLineWidth")
    cached_link_relationship_base_color = _forward("_cachedLinkRelationshipBaseColor")
    cached_node_pin_font_size = _forward("_cachedNodePinFontSize")
    cached_node_selected_stroke_color = _forward("_cachedNodeSelectedStrokeColor")
    cached_port_connected_fill_color = _forward("_cachedPortConnectedFillColor")
    cached_port_connected_ring_color = _forward("_cachedPortConnectedRingColor")
    cached_port_disconnected_fill_color = _forward("_cachedPortDisconnectedFillColor")
    cached_port_disconnected_ring_color = _forward("_cachedPortDisconnectedRingColor")
    cached_port_hit_radius_multiplier = _forward("_cachedPortHitRadiusMultiplier")
    cached_port_hover_color = _forward("_cachedPortHoverColor")
    cached_port_ring_thickness = _forward("_cachedPortRingThickness")
    cached_show_attribute_values = _forward("_cachedShowAttributeValues")
    cached_show_minimap = _forward("_cachedShowMinimap")
    cached_value_min_pixel_height = _forward("_cachedValueMinPixelHeight")
    cached_value_theme = _forward("_cachedValueTheme")
    cached_value_write_mode = _forward("_cachedValueWriteMode")
    clear_selection_and_sync = _forward("_clearSelectionAndSync")
    create_node_from_hotbox = _forward("_createNodeFromHotbox")
    current_time_code = _forward("_currentTimeCode")
    drag_link_resolved_target = _forward("_dragLinkResolvedTarget")
    drag_link_source_is_output = _forward("_dragLinkSourceIsOutput")
    drag_link_source_node = _forward("_dragLinkSourceNode")
    drag_link_source_port = _forward("_dragLinkSourcePort")
    drag_link_synthetic_target = _forward("_dragLinkSyntheticTarget")
    drag_link_temp_link = _forward("_dragLinkTempLink")
    drag_link_valid_target = _forward("_dragLinkValidTarget")
    dragging_link = _forward("_draggingLink")
    draw_links = _view_model("display", "draw_links")
    draw_nodes = _view_model("display", "draw_nodes")
    draw_text = _view_model("display", "draw_text")
    frame_in_prim_tree_on_select = _forward("_frameInPrimTreeOnSelect")
    host_connections = _forward("_hostConnections")
    hovered_port = _forward("_hoveredPort")
    link_selection_mode = _forward("_linkSelectionMode")
    link_under_cursor = _forward("_linkUnderCursor")
    mung_active = _forward("_mungActive")
    mung_state = _forward("_mungState")
    next_z_order = _forward("_nextZOrder")
    node_libraries = _forward("_nodeLibraries")
    pan_animating = _forward("_panAnimating")
    pan_x_anim = _forward("_panXAnim")
    pan_y_anim = _forward("_panYAnim")
    port_highlights_dirty = _forward("_portHighlightsDirty")
    reconnect_old_source_node_id = _forward("_reconnectOldSourceNodeId")
    reconnect_old_source_port = _forward("_reconnectOldSourcePort")
    reconnect_old_target_node_id = _forward("_reconnectOldTargetNodeId")
    reconnect_old_target_port = _forward("_reconnectOldTargetPort")
    reconnecting_link = _forward("_reconnectingLink")
    renaming_node_id = _forward("_renamingNodeId")
    save_stage = _forward("_saveStage")
    selected_links = _forward("_selectedLinks")
    selected_nodes = _forward("_selectedNodes")
    selection = _forward("_selection")
    selection_sink = _forward("_selectionSink")
    spatial_index = _forward("_spatialIndex")
    toggle_draw_links = _forward("_toggleDrawLinks")
    toggle_draw_nodes = _forward("_toggleDrawNodes")
    toggle_draw_text = _forward("_toggleDrawText")
    toggle_frame_in_prim_tree = _forward("_toggleFrameInPrimTree")
    toggle_link_dimming = _forward("_toggleLinkDimming")
    toggle_show_attribute_values = _forward("_toggleShowAttributeValues")
    tooltip_property = _forward("_tooltipProperty")
    usdview_api = _forward("_usdviewApi")
    value_axis_width_cache = _forward("_valueAxisWidthCache")
    value_digit_advance_cache = _forward("_valueDigitAdvanceCache")
    value_edit_error = _view_model("edit", "value_error")
    value_edit_fresh = _forward("_valueEditFresh")
    value_edit_target = _forward("_valueEditTarget")
    value_fit_cache = _forward("_valueFitCache")
    value_font_size = _forward("_valueFontSize")
    value_glyph_cache = _forward("_valueGlyphCache")
    value_hover = _forward("_valueHover")
    value_text_band_cache = _forward("_valueTextBandCache")
