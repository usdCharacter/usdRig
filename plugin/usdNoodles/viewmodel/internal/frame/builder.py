#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""``FrameBuilder``: detach the live graph and view-model state into frames.

Builds one immutable :class:`Frame` per paint (or on demand before the
first paint, so input works): it pins the graph revision, the viewport,
the interaction state, transform inputs and hit candidates, rebuilding
only the records a model publication or an interaction change dirtied
and sharing every unchanged record object with the previous frame.

Builds are confined to the owner thread; ``Frame.hit`` is pure and may
run anywhere. Moved from ``graphview/frame.py`` (plan stage 5): the
widget no longer hands itself in -- what the builder needs from the
widget comes through a small canvas port.
"""

from __future__ import annotations

import threading
import time

from .hit import Frame, _curve_bounds, _uses_vertical_curve
from .records import (
    AnimationOutputs,
    GlyphInputs,
    HitCandidates,
    HitParams,
    LinkHitCandidate,
    LinkRecord,
    NodeHitCandidate,
    NodeRecord,
    OverlayState,
    PortRecord,
    ValueInput,
    _float,
    _key_tuple,
    _pair,
    _str,
    advance_pan,
    link_id_for,
)


# Model publications queued between builds before the builder stops
# tracking them one by one and verifies the whole graph instead.
_MAX_PENDING_CHANGESETS = 64
_EMPTY_NODES = {}
_EMPTY_LINKS = []


def _detached_components(row):
    """Plain-tuple components of a value row (floats stay floats)."""
    detached = []
    for value in getattr(row, "components", ()) or ():
        try:
            detached.append(float(value))
        except Exception:
            detached.append(_str(value))
    return tuple(detached)


def _value_inputs_for(node, live_time_code, show_values):
    """Detached :class:`ValueInput` tuple for one node, input rows only."""
    if not show_values:
        return ()
    rows_fn = getattr(node, "value_rows", None)
    if not callable(rows_fn):
        return ()
    try:
        rows = rows_fn(live_time_code)
    except Exception:
        return ()
    if not rows:
        return ()
    try:
        items = sorted(
            rows.items(), key=lambda kv: (_str(kv[0][0]), bool(kv[0][1]))
        )
    except Exception:
        return ()
    inputs = []
    for (pin_name, is_output), row in items:
        if is_output:
            continue
        inputs.append(
            ValueInput(
                pin_name=_str(pin_name),
                property_name=_str(getattr(row, "property_name", "")),
                kind=_str(getattr(row, "kind", "")),
                count=int(getattr(row, "count", 0) or 0),
                components=_detached_components(row),
                has_swatch=bool(getattr(row, "has_swatch", False)),
                type_name=_str(getattr(row, "type_name", "")),
                state=_str(getattr(row, "state", "authored"), "authored"),
                editable=bool(getattr(row, "editable", True)),
            )
        )
    return tuple(inputs)


def _port_records(node_id, node, position, collapsed):
    """Detached :class:`PortRecord` tuple from the node's cached layout."""
    del node_id
    if collapsed:
        return ()
    try:
        input_pins = [_str(p) for p in (node.inputPins or ())]
    except Exception:
        input_pins = []
    try:
        output_pins = [_str(p) for p in (node.outputPins or ())]
    except Exception:
        output_pins = []
    try:
        in_centers = [float(v) for v in (node.layoutInputCenterY or ())]
    except Exception:
        in_centers = []
    try:
        out_centers = [float(v) for v in (node.layoutOutputCenterY or ())]
    except Exception:
        out_centers = []
    try:
        in_kinds = [int(v) for v in (node.inputRowKinds or ())]
    except Exception:
        in_kinds = []
    try:
        in_slots = [int(v) for v in (node.inputRowSlots or ())]
    except Exception:
        in_slots = []
    try:
        out_kinds = [int(v) for v in (node.outputRowKinds or ())]
    except Exception:
        out_kinds = []
    try:
        out_slots = [int(v) for v in (node.outputRowSlots or ())]
    except Exception:
        out_slots = []
    x, y = position
    try:
        width = float(node.size[0])
    except Exception:
        width = 0.0
    ports = []
    for i, name in enumerate(input_pins):
        if i >= len(in_centers):
            break
        ports.append(
            PortRecord(
                name=name,
                is_output=False,
                center=(x, y + in_centers[i]),
                row_slot=in_slots[i] if i < len(in_slots) else i,
                row_kind=in_kinds[i] if i < len(in_kinds) else 0,
            )
        )
    for i, name in enumerate(output_pins):
        if i >= len(out_centers):
            break
        ports.append(
            PortRecord(
                name=name,
                is_output=True,
                center=(x + width, y + out_centers[i]),
                row_slot=out_slots[i] if i < len(out_slots) else i,
                row_kind=out_kinds[i] if i < len(out_kinds) else 0,
            )
        )
    return tuple(ports)


def _display_color_for(node):
    """Detached ``(r, g, b[, a])`` display color, or None."""
    color = getattr(node, "displayColor", None)
    if color is None:
        color = getattr(node, "_display_color", None)
    if color is None:
        return None
    try:
        return tuple(float(v) for v in color)
    except Exception:
        return None


def _port_width_for(node, default_renderer):
    """World-space port glyph width from the node's (or default) renderer."""
    renderer = getattr(node, "renderer", None)
    if renderer is None:
        renderer = default_renderer
    width_fn = getattr(renderer, "getPortWidth", None)
    if not callable(width_fn):
        return 0.0
    try:
        return float(width_fn())
    except Exception:
        return 0.0


def _pin_type_pairs(mapping):
    """Deterministic ``((pin, type), ...)`` pairs for a pin-type map."""
    if mapping is None:
        return ()
    try:
        if hasattr(mapping, "items"):
            items = list(mapping.items())
        elif hasattr(mapping, "keys"):
            items = [(key, mapping[key]) for key in mapping.keys()]
        else:
            items = [(key, mapping[key]) for key in list(mapping)]
    except Exception:
        return ()
    try:
        return tuple(sorted((str(k), str(v)) for k, v in items))
    except Exception:
        return ()


def build_node_record(
    node_id,
    node,
    *,
    generation,
    selected=False,
    hovered=False,
    glyph_inputs=None,
    live_time_code=None,
    default_renderer=None,
):
    """Detach one live node into a :class:`NodeRecord`.

    Reads geometry, pins, the cached C++ layout, value-row inputs (via
    the node's own ``value_rows`` at the canvas's live time code) and
    display color; keeps no reference to the node.
    """
    position = _pair(getattr(node, "position", (0.0, 0.0)))
    size = _pair(getattr(node, "size", (0.0, 0.0)))
    collapsed = bool(
        getattr(node, "is_title_collapsed", False)
        or getattr(node, "_title_collapsed", False)
    )
    try:
        input_pins = tuple(_str(p) for p in (node.inputPins or ()))
    except Exception:
        input_pins = ()
    try:
        output_pins = tuple(_str(p) for p in (node.outputPins or ()))
    except Exception:
        output_pins = ()
    try:
        in_centers = tuple(float(v) for v in (node.layoutInputCenterY or ()))
    except Exception:
        in_centers = ()
    try:
        out_centers = tuple(
            float(v) for v in (node.layoutOutputCenterY or ())
        )
    except Exception:
        out_centers = ()
    try:
        in_kinds = tuple(int(v) for v in (node.inputRowKinds or ()))
    except Exception:
        in_kinds = ()
    try:
        in_slots = tuple(int(v) for v in (node.inputRowSlots or ()))
    except Exception:
        in_slots = ()
    try:
        out_kinds = tuple(int(v) for v in (node.outputRowKinds or ()))
    except Exception:
        out_kinds = ()
    try:
        out_slots = tuple(int(v) for v in (node.outputRowSlots or ()))
    except Exception:
        out_slots = ()
    glyphs = glyph_inputs if glyph_inputs is not None else GlyphInputs()
    return NodeRecord(
        node_id=_str(node_id),
        position=position,
        size=size,
        z_order=int(getattr(node, "zOrder", 0) or 0),
        title=_str(getattr(node, "name", "") or getattr(node, "title", "")),
        type_name=_str(
            getattr(node, "schemaTypeName", "")
            or getattr(node, "typeName", "")
        ),
        node_type=_str(getattr(node, "type", "")),
        title_icon_path=_str(getattr(node, "titleIconPath", "") or ""),
        title_collapsed=collapsed,
        input_pins=input_pins,
        output_pins=output_pins,
        input_pin_types=_pin_type_pairs(getattr(node, "inputPinTypes", None)),
        output_pin_types=_pin_type_pairs(
            getattr(node, "outputPinTypes", None)
        ),
        port_start_y=_float(getattr(node, "layoutPortStartY", 0.0)),
        port_line_height=_float(
            getattr(node, "layoutPortLineHeight", 0.0)
        ),
        input_centers=in_centers,
        output_centers=out_centers,
        input_row_kinds=in_kinds,
        input_row_slots=in_slots,
        output_row_kinds=out_kinds,
        output_row_slots=out_slots,
        ports=_port_records(node_id, node, position, collapsed),
        value_inputs=_value_inputs_for(
            node, live_time_code, glyphs.show_values
        ),
        glyph_inputs=glyphs,
        value_cell_width=_float(getattr(node, "_value_cell_width", 0.0)),
        port_width=_port_width_for(node, default_renderer),
        display_color=_display_color_for(node),
        selected=bool(selected),
        hovered=bool(hovered),
        has_renderer=bool(getattr(node, "renderer", None)),
        generation=int(generation),
    )


def build_link_record(
    link, index, *, generation, selected=False, hovered=False
):
    """Detach one live link into a :class:`LinkRecord`."""
    start = _pair(getattr(link, "start", (0.0, 0.0)))
    end = _pair(getattr(link, "end", (0.0, 0.0)))
    vertical = _uses_vertical_curve(link)
    return LinkRecord(
        link_id=link_id_for(link),
        index=int(index),
        start=start,
        end=end,
        vertical_end_tangent=vertical,
        bounds=_curve_bounds(start, end, vertical),
        is_dangling=bool(getattr(link, "isDangling", False)),
        dangling_direction=_str(getattr(link, "danglingDirection", "")),
        is_relationship=bool(getattr(link, "is_relationship_link", False)),
        selected=bool(selected),
        hovered=bool(hovered),
        generation=int(generation),
        highlighted=bool(getattr(link, "highlighted", False)),
        target_property=_str(getattr(link, "targetPropertyName", "")),
    )


def _now():
    """Wall-clock seconds (module-level: ``capture`` shadows ``time``)."""
    return time.time()


class FrameBuilder:
    """Builds frames from view-model state: subscription, record caches,
    and generations.

    ``FrameBuilder(model_state)`` subscribes to the state when one is
    given and reads the graph through it; with ``model_state=None`` it
    reads the canvas's ``graph()`` (or a fixed ``graph``) duck-typed and
    detects edits by comparing rebuilt records. Either way ``build``
    shares unchanged record objects across frames.

    ``canvas`` is the widget-side port (any object; each method is
    optional): ``graph()`` the live graph with ``nodes``/``links``,
    ``time_code()`` the live time code value rows read at,
    ``default_renderer()`` the renderer port widths fall back to, and
    ``advance_animations()`` the animator step run before a build. A
    headless view model passes none and builds from its own state.

    (Was ``graphview.frame.FrameSource``: ``capture(viewport,
    interaction_state)`` is now ``build``, and ``capture_from_view``
    retired with the widget adapters, which moved to the view layer.)
    """

    def __init__(self, model_state=None, *, canvas=None, graph=None):
        self._canvas = canvas
        self._graph = graph
        self._state = None
        self._unsubscribe = None
        self._owner_thread = threading.get_ident()
        self._identity_generation = 0
        self._graph_token = None
        self._revision = None
        self._duck_revision = 0
        self._node_cache = {}
        self._link_cache = ()
        self._node_tuple = ()
        self._dangling_marker = None
        self._dangling_tuple = ()
        self._candidates_cache = None
        self._candidates_key = None
        self._pending = []
        self._pending_overflow = False
        self._latest = None
        self._last_time = None
        self._last_selection = (frozenset(), frozenset())
        self._last_hover = ("", -1, None, None)
        self._last_value_key = None
        if model_state is not None:
            self.attach(model_state)

    @property
    def latest(self):
        """The most recently captured frame, or None."""
        return self._latest

    @property
    def revision(self):
        """The revision pinned by the latest capture (None before any)."""
        return self._revision

    @property
    def identity_generation(self):
        return self._identity_generation

    def _check_thread(self):
        if threading.get_ident() != self._owner_thread:
            raise RuntimeError(
                "FrameBuilder builds are confined to its owner thread"
            )

    def attach(self, model_state):
        """Subscribe to ``model_state`` (a stage switch or replacement).

        Unsubscribes the previous state; the next capture pins the new
        graph, bumps the identity generation when the graph object
        changed, and rebuilds. Attaching a state over the same graph
        reuses every equal record.
        """
        self._check_thread()
        if model_state is self._state:
            return
        self.detach()
        subscribe = getattr(model_state, "subscribe", None)
        if not callable(subscribe):
            raise TypeError("attach needs a state with subscribe()")
        self._state = model_state
        self._unsubscribe = subscribe(self._on_change)

    def detach(self):
        """Drop the model subscription; later builds read the canvas."""
        self._check_thread()
        if self._unsubscribe is not None:
            try:
                self._unsubscribe()
            finally:
                self._unsubscribe = None
        self._state = None
        self._pending = []
        self._pending_overflow = False

    def close(self):
        """Detach; the retained frames stay usable."""
        self.detach()

    def _on_change(self, changeset):
        """Queue one model publication for the next capture."""
        self._pending.append(changeset)
        if len(self._pending) > _MAX_PENDING_CHANGESETS:
            self._pending = []
            self._pending_overflow = True

    def _canvas_call(self, name, default=None):
        """Call an optional canvas method, or return ``default``."""
        method = getattr(self._canvas, name, None)
        if not callable(method):
            return default
        return method()

    def _resolve_graph(self):
        """``(nodes, links, token, revision)`` from state or canvas."""
        if self._state is not None:
            graph = self._state.graph
            return (
                graph.nodes,
                graph.links,
                ("state", id(graph)),
                int(self._state.revision),
            )
        graph = self._canvas_call("graph", self._graph)
        if graph is not None:
            nodes = getattr(graph, "nodes", None)
            links = getattr(graph, "links", None)
            if isinstance(nodes, dict) and isinstance(links, list):
                return (nodes, links, ("graph", id(graph)), None)
        # No graph yet: one stable empty pair, so an empty canvas does
        # not read as a fresh graph (and a new generation) every build.
        return (_EMPTY_NODES, _EMPTY_LINKS, ("empty",), None)

    def _interaction_dirty(self, interaction_state):
        """Dirties from selection, hover, and value inputs.

        Returns ``(dirty_nodes, dirty_links, dirty_link_indices,
        value_dirty)``: node ids, link-key tuples, link indices whose
        hover flag may have changed, and whether every node's value
        inputs must rebuild.
        """
        selected_nodes = frozenset(interaction_state.selected_nodes)
        selected_links = frozenset(
            _key_tuple(key) for key in interaction_state.selected_links
        )
        last_nodes, last_links = self._last_selection
        dirty_nodes = set(selected_nodes ^ last_nodes)
        dirty_links = set(selected_links ^ last_links)
        dirty_link_indices = set()
        self._last_selection = (selected_nodes, selected_links)
        hover = (
            interaction_state.node_under_cursor,
            interaction_state.link_under_cursor,
            interaction_state.hovered_port,
            interaction_state.value_hover,
        )
        last_hover = self._last_hover
        self._last_hover = hover
        if hover != last_hover:
            for tag in (hover, last_hover):
                if tag[0]:
                    dirty_nodes.add(tag[0])
                if tag[2]:
                    try:
                        dirty_nodes.add(_str(tag[2][0]))
                    except Exception:
                        pass
                if tag[3]:
                    try:
                        dirty_nodes.add(_str(tag[3][0]))
                    except Exception:
                        pass
                try:
                    dirty_link_indices.add(int(tag[1]))
                except Exception:
                    pass
        value_key = (
            bool(interaction_state.show_values),
            float(interaction_state.font_size),
            interaction_state.time_code,
            bool(interaction_state.content_changed),
        )
        previous = self._last_value_key
        self._last_value_key = value_key
        value_dirty = previous is not None and (
            value_key != previous or value_key[3]
        )
        return dirty_nodes, dirty_links, dirty_link_indices, value_dirty

    def _changeset_dirty(self):
        """Node/link dirties from the queued model publications."""
        dirty_nodes = set()
        dirty_links = set()
        for changeset in self._pending:
            for node_id in getattr(changeset, "changed_nodes", ()):
                dirty_nodes.add(_str(node_id))
            for node_id in getattr(changeset, "removed_nodes", ()):
                dirty_nodes.add(_str(node_id))
            for remap in getattr(changeset, "remaps", ()):
                try:
                    dirty_nodes.add(_str(remap[0]))
                    dirty_nodes.add(_str(remap[1]))
                except Exception:
                    pass
            for key in getattr(changeset, "changed_links", ()):
                dirty_links.add(_key_tuple(key))
            for key in getattr(changeset, "removed_links", ()):
                dirty_links.add(_key_tuple(key))
        self._pending = []
        return dirty_nodes, dirty_links

    def _build_nodes(
        self, nodes, dirty, selected, hover_ids, glyphs, live_time_code,
        default_renderer,
    ):
        """Node records in graph order, reusing clean cached objects.

        Clean ids skip the live read entirely; a rebuilt record that
        still compares equal reuses the cached object, so a no-op
        publication shares storage.
        """
        records = []
        cache = self._node_cache
        for node_id, node in nodes.items():
            key = _str(node_id)
            cached = cache.get(key)
            if cached is not None and key not in dirty:
                records.append(cached)
                continue
            fresh = build_node_record(
                key,
                node,
                generation=self._identity_generation,
                selected=key in selected,
                hovered=key in hover_ids,
                glyph_inputs=glyphs,
                live_time_code=live_time_code,
                default_renderer=default_renderer,
            )
            if cached is not None and cached == fresh:
                records.append(cached)
            else:
                records.append(fresh)
        return records

    def _build_links(
        self, links, dirty_nodes, dirty_links, dirty_indices, selected, hover
    ):
        """Link records in graph order, reusing clean cached objects.

        A slot is reused only when its index, key and endpoint
        membership all still match; anything incident to a dirty node
        is rebuilt, and index shifts (insert/remove ahead) rebuild the
        shifted tail since the pinned index changed. A rebuilt record
        that still compares equal reuses the cached object.
        """
        records = []
        cached = self._link_cache
        for index, link in enumerate(links):
            key = _key_tuple(link_id_for(link))
            endpoints = (
                _str(getattr(link, "sourceNodeId", "")),
                _str(getattr(link, "targetNodeId", "")),
            )
            old = cached[index] if index < len(cached) else None
            if (
                old is not None
                and old.index == index
                and _key_tuple(old.link_id) == key
                and key not in dirty_links
                and endpoints[0] not in dirty_nodes
                and endpoints[1] not in dirty_nodes
                and index not in dirty_indices
                and (key in selected) == old.selected
                and (index == hover) == old.hovered
                and bool(getattr(link, "highlighted", False)) == old.highlighted
            ):
                records.append(old)
                continue
            fresh = build_link_record(
                link,
                index,
                generation=self._identity_generation,
                selected=key in selected,
                hovered=index == hover,
            )
            if old is not None and old == fresh:
                records.append(old)
            else:
                records.append(fresh)
        return records

    def _caches_match(self, nodes, links):
        """Whether the caches already describe these collections."""
        if set(self._node_cache) != {_str(k) for k in nodes.keys()}:
            return False
        cached = self._link_cache
        if len(cached) != len(links):
            return False
        for index, link in enumerate(links):
            old = cached[index]
            if old.index != index:
                return False
            if _key_tuple(old.link_id) != _key_tuple(link_id_for(link)):
                return False
        return True

    def _build_candidates(self, node_records, link_records, transforms):
        """Hit candidates from records plus transient offsets."""
        node_candidates = []
        for record in node_records:
            dx, dy = transforms.offset_for(record.node_id)
            x, y = record.position
            w, h = record.size
            node_candidates.append(
                NodeHitCandidate(
                    node_id=record.node_id,
                    bounds=(x + dx, y + dy, x + dx + w, y + dy + h),
                    z_order=record.z_order,
                )
            )
        node_candidates.sort(key=lambda c: c.z_order, reverse=True)
        link_candidates = [
            LinkHitCandidate(
                index=record.index,
                link_id=record.link_id,
                bounds=record.bounds,
            )
            for record in link_records
        ]
        return HitCandidates(
            nodes=tuple(node_candidates), links=tuple(link_candidates)
        )

    def build(self, viewport, interaction_state, time=None, *, advance=True):
        """Pin one immutable :class:`Frame` and return it.

        Runs on the owner thread. Advances the canvas's animations
        first, then resolves time-derived outputs, then pins records:
        only affected node records and incident edges are rebuilt, and
        a stage switch (a new graph object) bumps the generation and
        rebuilds everything.
        """
        self._check_thread()
        if advance:
            self._canvas_call("advance_animations")
        now = time if time is not None else _now()
        try:
            now = float(now)
        except Exception:
            now = _now()
        if self._last_time is None:
            dt = 0.0
        else:
            dt = max(now - self._last_time, 0.0)
        self._last_time = now

        incoming_flash = interaction_state.overlay.flash
        active_flash = None
        if incoming_flash is not None and now < float(
            incoming_flash.end_time
        ):
            active_flash = incoming_flash
        overlay = interaction_state.overlay
        resolved_overlay = OverlayState(
            status_node_id=overlay.status_node_id,
            marquee_rect=overlay.marquee_rect,
            hotkey_popup=overlay.hotkey_popup,
            navigation_popup=overlay.navigation_popup,
            rename_node_id=overlay.rename_node_id,
            value_editor=overlay.value_editor,
            token_popup=overlay.token_popup,
            mung_visible=overlay.mung_visible,
            mung_rect=overlay.mung_rect,
            mung_target=overlay.mung_target,
            flash=active_flash,
        )
        pan_x, pan_y, pan_animating = advance_pan(
            interaction_state.pan, dt
        )

        nodes, links, token, state_revision = self._resolve_graph()
        live_ids = {_str(k) for k in nodes.keys()}
        if self._graph_token is None:
            self._graph_token = token
            switched = False
        elif token != self._graph_token:
            self._graph_token = token
            self._identity_generation += 1
            switched = True
        else:
            switched = False

        dirty_nodes, dirty_links, dirty_indices, value_dirty = (
            self._interaction_dirty(interaction_state)
        )
        if self._pending or self._pending_overflow:
            # Stale publications are harmless: records are rebuilt from
            # the live graph and dropped only when the live graph no
            # longer holds their id, so a replace record read against
            # the old graph rebuilds (and reuses) instead of wiping.
            model_nodes, model_links = self._changeset_dirty()
            dirty_nodes |= model_nodes
            dirty_links |= model_links
        verify_all = (
            switched
            or self._pending_overflow
            or self._latest is None
            or self._state is None
            or (
                self._state is not None
                and self._revision is not None
                and state_revision != self._revision
                and not dirty_nodes
                and not dirty_links
            )
        )
        self._pending_overflow = False
        if verify_all or value_dirty:
            dirty_nodes |= live_ids
        if verify_all:
            dirty_indices.update(range(len(links)))

        selected_nodes = frozenset(interaction_state.selected_nodes)
        selected_links = frozenset(
            _key_tuple(key) for key in interaction_state.selected_links
        )
        hover_ids = set()
        if interaction_state.node_under_cursor:
            hover_ids.add(interaction_state.node_under_cursor)
        if interaction_state.hovered_port:
            try:
                hover_ids.add(_str(interaction_state.hovered_port[0]))
            except Exception:
                pass
        if interaction_state.value_hover:
            try:
                hover_ids.add(_str(interaction_state.value_hover[0]))
            except Exception:
                pass
        glyphs = GlyphInputs(
            font_size=float(interaction_state.font_size),
            show_values=bool(interaction_state.show_values),
            min_pixel_height=float(
                interaction_state.value_min_pixel_height
            ),
        )
        live_time_code = self._canvas_call("time_code")
        default_renderer = self._canvas_call("default_renderer")

        if (
            self._state is not None
            and not dirty_nodes
            and not dirty_links
            and not dirty_indices
            and self._revision == state_revision
            and self._caches_match(nodes, links)
        ):
            node_tuple = self._node_tuple
            link_tuple = self._link_cache
            revision = state_revision
        else:
            for gone in [
                k for k in self._node_cache if k not in live_ids
            ]:
                del self._node_cache[gone]
            node_records = self._build_nodes(
                nodes,
                dirty_nodes,
                selected_nodes,
                hover_ids,
                glyphs,
                live_time_code,
                default_renderer,
            )
            self._node_cache = {
                record.node_id: record for record in node_records
            }
            link_records = self._build_links(
                links,
                dirty_nodes,
                dirty_links,
                dirty_indices,
                selected_links,
                interaction_state.link_under_cursor,
            )
            if len(node_records) == len(
                self._node_tuple
            ) and all(
                new is old
                for new, old in zip(node_records, self._node_tuple)
            ):
                node_tuple = self._node_tuple
            else:
                node_tuple = tuple(node_records)
                self._node_tuple = node_tuple
            if len(link_records) == len(
                self._link_cache
            ) and all(
                new is old
                for new, old in zip(link_records, self._link_cache)
            ):
                link_tuple = self._link_cache
            else:
                link_tuple = tuple(link_records)
                self._link_cache = link_tuple
            if self._state is not None:
                revision = state_revision
            elif (
                self._latest is not None
                and node_tuple == self._latest.nodes
                and link_tuple == self._latest.links
            ):
                revision = self._revision
            elif self._latest is None:
                revision = self._duck_revision
            else:
                self._duck_revision += 1
                revision = self._duck_revision
        self._revision = revision

        transforms = interaction_state.transform_inputs
        candidates_key = (node_tuple, link_tuple, transforms)
        if (
            self._candidates_cache is not None
            and self._candidates_key is not None
            and self._candidates_key[0] is node_tuple
            and self._candidates_key[1] is link_tuple
            and self._candidates_key[2] == transforms
        ):
            candidates = self._candidates_cache
        else:
            candidates = self._build_candidates(
                node_tuple, link_tuple, transforms
            )
            self._candidates_cache = candidates
            self._candidates_key = (node_tuple, link_tuple, transforms)

        if self._dangling_marker is link_tuple:
            dangling_tuple = self._dangling_tuple
        else:
            dangling_tuple = tuple(
                record for record in link_tuple if record.is_dangling
            )
            self._dangling_marker = link_tuple
            self._dangling_tuple = dangling_tuple

        frame = Frame(
            revision=int(revision),
            identity_generation=self._identity_generation,
            time=now,
            viewport=viewport,
            nodes=node_tuple,
            links=link_tuple,
            dangling_links=dangling_tuple,
            overlay=resolved_overlay,
            hotbox=interaction_state.hotbox,
            temporary_link=interaction_state.temporary_link,
            draw_links=interaction_state.draw_links,
            dangling_hover=interaction_state.dangling_hover,
            link_colors=interaction_state.link_colors,
            transform_inputs=transforms,
            hit_candidates=candidates,
            hit_params=HitParams(
                link_line_width=float(
                    interaction_state.link_line_width
                ),
                port_hit_radius=float(interaction_state.port_hit_radius),
                show_values=bool(interaction_state.show_values),
                value_min_pixel_height=float(
                    interaction_state.value_min_pixel_height
                ),
            ),
            animations=AnimationOutputs(
                advanced_time=now,
                pan_x=pan_x,
                pan_y=pan_y,
                pan_animating=pan_animating,
                flash=active_flash,
                link_dimming=float(interaction_state.link_dimming),
            ),
            content_changed=bool(interaction_state.content_changed),
            node_under_cursor=interaction_state.node_under_cursor,
            link_under_cursor=interaction_state.link_under_cursor,
            hovered_port=interaction_state.hovered_port,
            value_hover=interaction_state.value_hover,
            value_cells=interaction_state.value_cells,
            draw_nodes=bool(interaction_state.draw_nodes),
            draw_text=bool(interaction_state.draw_text),
            show_minimap=bool(interaction_state.show_minimap),
            value_font_size=float(interaction_state.font_size),
            stickers=interaction_state.stickers,
            port_highlights=interaction_state.port_highlights,
        )
        self._latest = frame
        return frame

    def hit(self, point):
        """Pick a screen-space ``point`` against the latest frame.

        Pure frame hits are thread-safe. With no frame built yet this
        raises; the view model builds on demand before it picks.
        """
        frame = self._latest
        if frame is None:
            raise RuntimeError("no frame built yet")
        return frame.hit(point)
