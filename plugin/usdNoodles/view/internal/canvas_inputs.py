#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The widget's side of the view model's canvas port.

``WidgetCanvas`` is what ``GraphCanvas`` hands ``GraphEditorViewModel`` as
its canvas: the live graph, the time code value rows read at, the
default renderer port widths fall back to, the animator step, the canvas
size and the widget-only overlay state (popups, hotbox, value editor,
mung, the temporary link) a frame pins. The two adapters below detach
that from the widget; they moved to ``graphview/canvas_inputs.py`` from
``graphview/frame.py`` (plan stage 5) because they read the widget, which
is the view layer's job, and into the view package in plan stage 6.
Most of what they read now forwards to the view model.
"""

from __future__ import annotations

from UsdNoodles.viewmodel import (
    FlashRecord,
    HotboxRecord,
    InteractionState,
    OverlayState,
    PanAnim,
    PopupRecord,
    PortHighlightRecord,
    SessionView,
    StickerRecord,
    TemporaryLinkRecord,
    TransformFrameInputs,
    ValueEditorRecord,
    Viewport,
    build_link_record,
    is_relationship_pin,
    link_id_from_key,
)


class WidgetCanvas:
    """The canvas port over a live ``GraphCanvas`` (see ``FrameBuilder``)."""

    def __init__(self, widget):
        self._widget = widget

    def graph(self):
        return getattr(self._widget.session, "nodeGraph", None)

    def time_code(self):
        return getattr(SessionView(self._widget.session), "current_time_code", None)

    def default_renderer(self):
        return getattr(self._widget, "defaultRenderer", None)

    def advance_animations(self):
        """Step the animator, then settle the pan (input before paint).

        The steps are the session's (``_updateAnimator`` and
        ``_updatePanAnimation``), the same two the paint callback runs
        before it builds its frame with ``advance=False``; a frame built
        on input before the first paint steps them here.
        """
        session = getattr(self._widget, "session", None)
        if session is None:
            return
        surface = SessionView(session)
        surface.update_animator()
        surface.update_pan_animation()

    def graph_bounds(self):
        minimap = getattr(self._widget, "minimap", None)
        bounds = minimap.getGraphBounds() if minimap is not None else None
        if bounds is None or bounds.IsEmpty():
            return None
        low, high = bounds.GetMin(), bounds.GetMax()
        return (low[0], low[1], high[0], high[1])

    def viewport(self):
        return viewport_from_view(self._widget)

    def interaction_state(self):
        return interaction_state_from_view(self._widget)


def _float(value, default=0.0):
    try:
        return float(value)
    except Exception:
        return float(default)


def _str(value, default=""):
    try:
        if value is None:
            return default
        return str(value)
    except Exception:
        return default


def _pair(point, default=(0.0, 0.0)):
    """A ``(x, y)`` float pair from any point-like value.

    Accepts indexable pairs (tuples, lists, Gf.Vec2d) and Qt point-likes
    (``x()``/``y()``); anything else yields ``default``.
    """
    try:
        if hasattr(point, "x") and callable(point.x):
            return (float(point.x()), float(point.y()))
        return (float(point[0]), float(point[1]))
    except Exception:
        return (float(default[0]), float(default[1]))


def _rect(value):
    """A ``(x0, y0, x1, y1)`` float rect from a Rect-like, or None."""
    if value is None:
        return None
    try:
        if hasattr(value, "left"):
            return (
                float(value.left),
                float(value.top),
                float(value.right),
                float(value.bottom),
            )
        return (
            float(value[0]),
            float(value[1]),
            float(value[2]),
            float(value[3]),
        )
    except Exception:
        return None


def _key_tuple(key):
    """Field-tuple identity of a model- or selection-layer link key.

    Duck-typed so this module never imports the key's owner.
    """
    return (
        _str(getattr(key, "kind", "")),
        _str(getattr(key, "owner_property", "")),
        _str(getattr(key, "source_id", "")),
        _str(getattr(key, "source_pin", "")),
        _str(getattr(key, "target_id", "")),
        _str(getattr(key, "target_pin", "")),
        _str(getattr(key, "dangling_id", "")),
    )


def _widget_size(view, name):
    """Widget dimension through a Qt method or a plain attribute."""
    value = getattr(view, name, 0.0)
    if callable(value):
        try:
            value = value()
        except Exception:
            return 0.0
    return _float(value)


def viewport_from_view(view):
    """Detach a :class:`Viewport` from a live (or stub) view."""
    return Viewport(
        pan_x=_float(getattr(view.session, "panX", 0.0)),
        pan_y=_float(getattr(view.session, "panY", 0.0)),
        zoom=_float(getattr(view.session, "zoom", 1.0), 1.0),
        width=_widget_size(view, "width"),
        height=_widget_size(view, "height"),
    )


def _popup_from(obj):
    """Detach a :class:`PopupRecord` from a live popup, guarded."""
    if obj is None:
        return PopupRecord()
    visible = getattr(obj, "is_visible", None)
    if visible is None:
        visible = getattr(obj, "visible", False)
    try:
        entries = tuple(
            _str(e) for e in (getattr(obj, "entries", ()) or ())
        )
    except Exception:
        entries = ()
    if not entries:
        try:
            entries = tuple(
                _str(getattr(item, "label", item))
                for item in (getattr(obj, "items", ()) or ())
            )
        except Exception:
            entries = ()
    return PopupRecord(
        visible=bool(visible),
        rect=_rect(getattr(obj, "rect", None)),
        entries=entries,
    )


def _flash_from(value):
    """Detach a :class:`FlashRecord` from a live flash tuple, or None.

    Accepts the 5-tuple ``(node, prop, comp, end, kind)`` and the legacy
    4-tuple without a component.
    """
    if value is None:
        return None
    try:
        parts = tuple(value)
    except Exception:
        return None
    if len(parts) == 5:
        node_id, prop, comp, end, kind = parts
    elif len(parts) == 4:
        node_id, prop, end, kind = parts
        comp = 0
    else:
        return None
    try:
        return FlashRecord(
            node_id=_str(node_id),
            property_name=_str(prop),
            component=int(comp),
            end_time=float(end),
            kind=_str(kind, "commit"),
        )
    except Exception:
        return None


def _flash_from_view_model(view):
    """The view model's running value-cell flash (a FlashRecord), or None.

    A stand-in view without a view model may still hold the legacy flash
    tuple as ``_valueFlash``.
    """
    view_model = getattr(getattr(view, "session", None), "viewModel", None)
    if view_model is not None and hasattr(view_model, "flash"):
        flash = view_model.flash
        return flash if isinstance(flash, FlashRecord) else _flash_from(flash)
    return _flash_from(getattr(view, "_valueFlash", None))


def _stickers_from(view):
    """Detach the session's group stickers as :class:`StickerRecord`s."""
    try:
        stickers = tuple(getattr(view.session, "groupStickers", None) or ())
    except Exception:
        stickers = ()
    records = []
    for sticker in stickers:
        try:
            color = sticker.getColorRGB()
        except Exception:
            color = (0.5, 0.5, 0.5)
        try:
            records.append(StickerRecord(
                name=_str(getattr(sticker, "name", "")),
                position=getattr(sticker, "position", (0.0, 0.0)),
                size=getattr(sticker, "size", (0.0, 0.0)),
                color=tuple(float(c) for c in color),
                corner_radius=_float(getattr(sticker, "cornerRadius", 0.0)),
                stroke_color=tuple(
                    float(c) for c in getattr(sticker, "strokeColor", (0.0,) * 4)
                ),
            ))
        except Exception:
            continue
    return tuple(records)


def _port_highlights_from(view, hovered):
    """Detach the port-highlight pass inputs (see :class:`PortHighlightRecord`).

    ``geometry_changed`` is the condition the pass used to read at draw
    time: an in-place connection change (``_portHighlightsDirty``), a
    content change (``textChanged``, which the text pass clears later in
    the paint), or a node or link drag in progress. Nothing between the
    frame's capture and the port pass changes any of them.
    """
    surface = SessionView(view.session)
    dragging_link = bool(getattr(surface, "dragging_link", False))
    return PortHighlightRecord(
        hovered_port=hovered,
        dragging_link=dragging_link,
        source_node=getattr(surface, "drag_link_source_node", None) or "",
        source_port=getattr(surface, "drag_link_source_port", None) or "",
        source_is_output=bool(getattr(surface, "drag_link_source_is_output", False)),
        geometry_changed=bool(
            getattr(surface, "port_highlights_dirty", False)
            or getattr(view.session, "textChanged", False)
            or getattr(view.session, "draggingNodes", False)
            or dragging_link
        ),
        ring_thickness=getattr(surface, "cached_port_ring_thickness", 2.0),
        connected_fill=getattr(surface, "cached_port_connected_fill_color", (0.7, 0.8, 0.0, 1.0)),
        connected_ring=getattr(surface, "cached_port_connected_ring_color", (1.0, 1.0, 1.0, 0.0)),
        disconnected_fill=getattr(
            surface, "cached_port_disconnected_fill_color", (0.235, 0.235, 0.235, 1.0)),
        disconnected_ring=getattr(
            surface, "cached_port_disconnected_ring_color", (0.7, 0.8, 0.0, 1.0)),
        hover_color=getattr(surface, "cached_port_hover_color", (0.4, 0.7, 1.0, 1.0)),
    )


def _mung_target_from(view):
    """The ``(node_id, property_name)`` mung drag target, or None."""
    if not bool(getattr(SessionView(view.session), "mung_active", False)):
        return None
    state = getattr(SessionView(view.session), "mung_state", None)
    if not isinstance(state, dict):
        return None
    node_id = _str(state.get("nodeId", ""))
    prop = _str(state.get("prop", ""))
    if not node_id or not prop:
        return None
    return (node_id, prop)


def _value_editor_from(view):
    """Detach the inline value editor state, or None when idle."""
    target = getattr(SessionView(view.session), "value_edit_target", None)
    if target is None:
        return None
    try:
        node_id, prop, comp = tuple(target)
    except Exception:
        return None
    editor = getattr(view, "_valueEditInput", None)
    text = ""
    if editor is not None:
        for attr in ("text", "value", "get_text"):
            candidate = getattr(editor, attr, None)
            if isinstance(candidate, str):
                text = candidate
                break
            if callable(candidate):
                try:
                    text = _str(candidate())
                    break
                except Exception:
                    continue
    return ValueEditorRecord(
        node_id=_str(node_id),
        property_name=_str(prop),
        component=int(comp or 0),
        text=text,
        rect=_rect(getattr(view, "_valueEditRect", None)),
        has_error=bool(getattr(SessionView(view.session), "value_edit_error", False)),
    )


def _marquee_from(view):
    """Normalized world-space marquee rect, or None when idle."""
    if not bool(getattr(view.session, "marqueeActive", False)):
        return None
    try:
        x0, y0 = _pair(getattr(view.session, "marqueeStart", None))
        x1, y1 = _pair(getattr(view.session, "marqueeCurrent", None))
    except Exception:
        return None
    if abs(x1 - x0) < 1.0 or abs(y1 - y0) < 1.0:
        return None
    return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))


def _hotbox_from(view):
    """Detach the node-creation hotbox state."""
    box = getattr(view, "nodeCreationHotbox", None)
    if box is None:
        return HotboxRecord()
    capture = getattr(box, "capture_layout", None)
    if callable(capture):
        viewport = viewport_from_view(view)
        return capture(getattr(view, "textRenderer", None), viewport.width, viewport.height)
    try:
        entries = tuple(
            _str(e) for e in (getattr(box, "entries", ()) or ())
        )
    except Exception:
        entries = ()
    try:
        selected = int(getattr(box, "selected_index", -1))
    except Exception:
        selected = -1
    return HotboxRecord(
        visible=bool(getattr(box, "is_visible", False)),
        rect=_rect(getattr(box, "rect", None)),
        entries=entries,
        selected_index=selected,
    )


def _temporary_link_from(view, hovered):
    link = getattr(SessionView(view.session), "drag_link_temp_link", None)
    if link is None or not getattr(SessionView(view.session), "dragging_link", False):
        return None
    record = build_link_record(link, -1, generation=0)
    valid = bool(SessionView(view.session).drag_link_valid_target)
    free_at_end = bool(SessionView(view.session).drag_link_source_is_output)
    if valid:
        color = (0.0, 1.0, 0.0)
    elif hovered and hovered[2] == free_at_end:
        color = (1.0, 0.0, 0.0)
    elif is_relationship_pin(str(SessionView(view.session).drag_link_source_port)):
        color = tuple(SessionView(view.session).cached_link_relationship_base_color[:3])
    else:
        color = tuple(SessionView(view.session).cached_link_active_color[:3])
    renderer = getattr(view, "defaultRenderer", None)
    return TemporaryLinkRecord(
        record, free_at_end, valid and record.is_relationship, color,
        renderer.getPortWidth() if renderer else 8.0, SessionView(view.session).cached_port_ring_thickness,
    )


def _pan_from(view):
    """Detach the pan animation state."""
    anim_x = getattr(SessionView(view.session), "pan_x_anim", None)
    anim_y = getattr(SessionView(view.session), "pan_y_anim", None)
    speed = _float(getattr(anim_x, "speed", 18.0), 18.0)
    return PanAnim(
        current_x=_float(
            getattr(anim_x, "current", getattr(view.session, "panX", 0.0))
        ),
        current_y=_float(
            getattr(anim_y, "current", getattr(view.session, "panY", 0.0))
        ),
        target_x=_float(
            getattr(anim_x, "target", getattr(view.session, "panX", 0.0))
        ),
        target_y=_float(
            getattr(anim_y, "target", getattr(view.session, "panY", 0.0))
        ),
        speed=speed,
        animating=bool(getattr(SessionView(view.session), "pan_animating", False)),
    )


def _port_hit_radius_from(view):
    """Port pick radius: drawn glyph width times the cached multiplier."""
    multiplier = getattr(SessionView(view.session), "cached_port_hit_radius_multiplier", None)
    if multiplier is None:
        multiplier = getattr(view, "_portHitRadiusMultiplierDefault", 1.5)
    renderer = getattr(view, "defaultRenderer", None)
    width_fn = getattr(renderer, "getPortWidth", None)
    try:
        width = float(width_fn()) if callable(width_fn) else 8.0
    except Exception:
        width = 8.0
    try:
        return float(multiplier) * width
    except Exception:
        return 8.0


def _detached_time_code(view):
    """Best-effort float annotation of the view's live time code."""
    code = getattr(SessionView(view.session), "current_time_code", None)
    if code is None:
        return None
    get_value = getattr(code, "GetValue", None)
    if callable(get_value):
        try:
            value = float(get_value())
        except Exception:
            return None
    else:
        try:
            value = float(code)
        except Exception:
            return None
    try:
        if value != value:  # NaN would poison every value-key compare
            return None
    except Exception:
        return None
    return value


def _link_colors_from(view):
    """The configured link colours, as the link pass reads them.

    The session's view model answers them from its settings (reloaded from
    the config), the values the pre-split paint read as
    ``_cachedLink<Name>Color``; without a view model the frame keeps its
    defaults.
    """
    view_model = getattr(getattr(view, "session", None), "viewModel", None)
    colors_fn = getattr(view_model, "link_colors", None)
    if callable(colors_fn):
        return colors_fn()
    return InteractionState.__dataclass_fields__["link_colors"].default


def interaction_state_from_view(view):
    """Detach an :class:`InteractionState` from a live (or stub) view.

    Reads selection, hover, pick constants, value/glyph inputs,
    transform generation, pan animation, and overlay/hotbox geometry
    through duck-typed attributes. The native transform frame has no
    readback, so drag offsets and caller-measured value cells arrive
    via explicit :class:`InteractionState` fields, never re-measured
    here.
    """
    selection = getattr(SessionView(view.session), "selection", None)
    try:
        node_ids = tuple(
            sorted(_str(n) for n in (selection.node_ids or ()))
        )
    except Exception:
        node_ids = ()
    try:
        link_keys = tuple(
            sorted(
                (link_id_from_key(k) for k in (selection.link_keys or ())),
                key=_key_tuple,
            )
        )
    except Exception:
        link_keys = ()
    hovered = getattr(SessionView(view.session), "hovered_port", None)
    if hovered is not None:
        try:
            node_id, pin, is_output = tuple(hovered)
            hovered = (_str(node_id), _str(pin), bool(is_output))
        except Exception:
            hovered = None
    value_hover = getattr(SessionView(view.session), "value_hover", None)
    if value_hover is not None:
        try:
            node_id, prop, comp = tuple(value_hover)
            value_hover = (_str(node_id), _str(prop), int(comp))
        except Exception:
            value_hover = None
    try:
        link_under = int(getattr(SessionView(view.session), "link_under_cursor", -1))
    except Exception:
        link_under = -1
    font_size = 12.0
    font_fn = getattr(SessionView(view.session), "value_font_size", None)
    if callable(font_fn):
        try:
            font_size = float(font_fn())
        except Exception:
            font_size = 12.0
    token_popup = getattr(view, "_tokenPopup", None)
    token_record = PopupRecord(
        visible=token_popup is not None,
        rect=_rect(
            getattr(view, "_tokenPopupRect", None)
            if not isinstance(token_popup, dict)
            else (token_popup or {}).get("rect")
        ),
    )
    overlay = OverlayState(
        status_node_id=_str(getattr(view.session, "nodeIdUnderCursor", "")),
        marquee_rect=_marquee_from(view),
        hotkey_popup=_popup_from(getattr(view, "hotkeyPopup", None)),
        navigation_popup=_popup_from(
            getattr(view, "navigationHotkeyPopup", None)
        ),
        rename_node_id=_str(getattr(SessionView(view.session), "renaming_node_id", "")),
        value_editor=_value_editor_from(view),
        token_popup=token_record,
        mung_visible=bool(getattr(SessionView(view.session), "mung_active", False)),
        mung_rect=_rect(getattr(view, "_mungRect", None)),
        mung_target=_mung_target_from(view),
        flash=_flash_from_view_model(view),
    )
    try:
        generation = int(getattr(view, "_transformGeneration", 0))
    except Exception:
        generation = 0
    return InteractionState(
        selected_nodes=node_ids,
        selected_links=link_keys,
        node_under_cursor=_str(getattr(view.session, "nodeIdUnderCursor", "")),
        link_under_cursor=link_under,
        hovered_port=hovered,
        value_hover=value_hover,
        port_hit_radius=_port_hit_radius_from(view),
        link_line_width=_float(
            getattr(SessionView(view.session), "cached_link_line_width", 12.0), 12.0
        ),
        show_values=bool(getattr(SessionView(view.session), "cached_show_attribute_values", True)),
        value_min_pixel_height=_float(
            getattr(SessionView(view.session), "cached_value_min_pixel_height", 0.0)
        ),
        content_changed=bool(getattr(view.session, "textChanged", False)),
        font_size=font_size,
        time_code=_detached_time_code(view),
        transform_inputs=TransformFrameInputs(generation=generation),
        pan=_pan_from(view),
        link_dimming=_float(
            getattr(getattr(view.session, "linkDimming", None), "current", 1.0), 1.0
        ),
        overlay=overlay,
        hotbox=_hotbox_from(view),
        temporary_link=_temporary_link_from(view, hovered),
        draw_links=bool(getattr(SessionView(view.session), "draw_links", True)),
        dangling_hover=int(getattr(view, "_danglingIndicatorUnderCursor", -1)),
        link_colors=_link_colors_from(view),
        value_cells=(),
        draw_nodes=bool(getattr(SessionView(view.session), "draw_nodes", True)),
        draw_text=bool(getattr(SessionView(view.session), "draw_text", True)),
        show_minimap=bool(getattr(SessionView(view.session), "cached_show_minimap", True)),
        stickers=_stickers_from(view),
        port_highlights=_port_highlights_from(view, hovered),
    )
