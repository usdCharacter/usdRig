#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""``GraphEditorViewModel``: the editor's interaction state, off the widget.

The view model owns the camera (``viewport``), the selection and the
marquee, the gesture state (``pointer``, ``hover``, ``link_drag``,
``reconnect``, ``edit``, ``navigation``), what is drawn (``display``),
the per-frame settings and the keymap, and it builds every ``Frame``.
It imports no toolkit: input arrives as ``InputEvent``s, output leaves
as frames (pull) and intents (returned from ``handle``; the model-writing
ones also go to the ``editor`` when one is given).

The ``EditorSession`` (``api/internal/session.py``) creates one and
keeps the old attribute names as forwarding properties onto it; the
canvas widget supplies a canvas port so frames see the live graph, the native
animator and the widget-only overlay state. Headless, with no canvas,
the view model builds frames from its own state and a document.
"""

from __future__ import annotations

import time

from UsdNoodles.model import KIND_RELATIONSHIP, LinkKey, intents

from .frame.builder import FrameBuilder
from .frame.records import (
    FlashRecord,
    InteractionState,
    OverlayState,
    PortHighlightRecord,
    TransformFrameInputs,
    TransformOffset,
    link_id_from_key,
    _key_tuple,
)
from .gestures.pointer import PointerGestures
from .gestures.state import (
    DisplayState,
    EditState,
    HoverState,
    LinkDragState,
    NavigationState,
    PointerState,
    ReconnectState,
)
from .input import EventKind, Keymap
from .metrics import FixedTextMetrics
from .selection import MarqueeState, Selection
from .settings import ViewSettings, link_colors
from .viewport import ViewportState

ZOOM_STEP = 1.15

# The intents an Editor carries out (model/internal/edit/editor.py); the
# rest are view intents the view model applies itself or hands back.
_MODEL_WRITES = (
    intents.Activate, intents.Create, intents.Rename, intents.RemoveVisual,
    intents.EditSticker, intents.SetValue, intents.Schema, intents.Delete,
    intents.SetPositions, intents.Connect, intents.Disconnect,
    intents.Replace, intents.Reconnect,
)

# Keymap actions that map straight onto one intent.
_ACTION_INTENTS = {
    "selectAll": intents.SelectAll,
    "clearSelection": intents.ClearSelection,
    "deleteSelection": intents.DeleteSelection,
    "autoLayout": intents.AutoLayout,
    "undo": intents.Undo,
    "redo": intents.Redo,
    "navigateBackward": lambda: intents.Navigate("backward"),
    "navigateForward": lambda: intents.Navigate("forward"),
}


class GraphEditorViewModel:
    """Interaction state, gestures and frame building for one graph editor.

    ``document`` is what the graph is read from: a model state (anything
    with ``subscribe``, ``graph`` and ``revision``, such as
    ``GraphModelState``) or a plain graph with ``nodes``/``links``.
    ``editor`` runs model-writing intents (``Editor.execute``);
    ``settings`` is a config with ``get(key, default)``; ``metrics`` a
    ``TextMetrics``. ``canvas`` is the widget-side port (see
    ``FrameBuilder``; it may also supply ``viewport()``,
    ``interaction_state()`` and ``graph_bounds()``) and ``animator`` the
    native animator the pan and dimming values animate on.
    """

    #: The config keys of the per-frame settings, in ``settings`` order.
    SETTING_KEYS = ViewSettings.__slots__

    def __init__(self, document=None, editor=None, settings=None, metrics=None,
                 *, canvas=None, animator=None):
        self.settings = ViewSettings(settings)
        # Created in the widget's old order: dimming, then pan x and y.
        self.display = DisplayState(animator)
        self.viewport = ViewportState(animator, self.settings.panAnimationSpeed)
        self.selection = Selection()
        self.marquee = MarqueeState()
        self.pointer = PointerState()
        self.hover = HoverState()
        self.link_drag = LinkDragState()
        self.reconnect = ReconnectState()
        self.edit = EditState()
        self.navigation = NavigationState()
        self.keymap = Keymap.from_settings(settings) if settings is not None else Keymap.defaults()
        self.metrics = metrics if metrics is not None else FixedTextMetrics()
        self.transform_offsets = {}
        self.transform_generation = 0
        self.content_changed = False
        # The running value-cell flash (a FlashRecord), or None.
        self.flash = None
        self.editor = editor
        self._canvas = canvas
        stateful = callable(getattr(document, "subscribe", None))
        self._document = document
        self._builder = FrameBuilder(
            document if stateful else None, canvas=canvas,
            graph=None if stateful else document,
        )
        self._gestures = PointerGestures(self)
        self._listeners = []
        self._closed = False

    def reload_settings(self, config):
        """Re-read the per-frame settings and the keymap from ``config``."""
        self.settings.reload(config)
        self.keymap = Keymap.from_settings(config)

    # Graph ----------------------------------------------------------------

    def graph(self):
        """The live graph frames read (canvas first, then the document)."""
        graph_fn = getattr(self._canvas, "graph", None)
        if callable(graph_fn):
            return graph_fn()
        return getattr(self._document, "graph", self._document)

    def live_links(self):
        links = getattr(self.graph(), "links", None)
        return links if isinstance(links, list) else []

    def _node_ids(self):
        nodes = getattr(self.graph(), "nodes", None)
        return list(nodes) if isinstance(nodes, dict) else []

    # Invalidation ---------------------------------------------------------

    def on_invalidate(self, callback):
        """Call ``callback()`` whenever a new frame is needed; returns an
        unsubscribe function."""
        self._listeners.append(callback)

        def unsubscribe():
            if callback in self._listeners:
                self._listeners.remove(callback)

        return unsubscribe

    def invalidate(self):
        for callback in list(self._listeners):
            callback()

    # Frames ---------------------------------------------------------------

    def interaction_state(self):
        """The frozen :class:`InteractionState` the next frame pins."""
        state_fn = getattr(self._canvas, "interaction_state", None)
        if callable(state_fn):
            return state_fn()
        settings = self.settings
        offsets = tuple(
            TransformOffset(node_id, self.transform_generation, dx, dy)
            for node_id, (dx, dy) in sorted(self.transform_offsets.items())
        )
        return InteractionState(
            selected_nodes=tuple(sorted(self.selection.node_ids)),
            selected_links=tuple(sorted(
                (link_id_from_key(k) for k in self.selection.link_keys),
                key=_key_tuple,
            )),
            node_under_cursor=self.hover.node_id,
            link_under_cursor=self.hover.link_index,
            hovered_port=self.hover.port,
            value_hover=self.hover.value,
            port_hit_radius=8.0 * float(settings.portHitRadiusMultiplier),
            link_line_width=float(settings.linkLineWidth),
            show_values=bool(settings.showAttributeValues),
            value_min_pixel_height=float(settings.valueMinPixelHeight),
            content_changed=self.content_changed,
            transform_inputs=TransformFrameInputs(
                generation=self.transform_generation, offsets=offsets),
            pan=self.viewport.pan_record(),
            link_dimming=float(self.display.link_dimming.current),
            draw_links=self.display.draw_links,
            link_colors=self.link_colors(),
            overlay=OverlayState(flash=self.flash),
            draw_nodes=self.display.draw_nodes,
            draw_text=self.display.draw_text,
            show_minimap=bool(settings.showMinimap),
            port_highlights=PortHighlightRecord(
                hovered_port=self.hover.port,
                dragging_link=bool(self.link_drag.active),
                source_node=str(self.link_drag.source_node or ""),
                source_port=str(self.link_drag.source_port or ""),
                source_is_output=bool(self.link_drag.source_is_output),
                ring_thickness=float(settings.portRingThickness),
                connected_fill=tuple(settings.portConnectedFillColor),
                connected_ring=tuple(settings.portConnectedRingColor),
                disconnected_fill=tuple(settings.portDisconnectedFillColor),
                disconnected_ring=tuple(settings.portDisconnectedRingColor),
                hover_color=tuple(settings.portHoverColor),
            ),
        )

    # Value-cell flash ------------------------------------------------------

    #: How long a flash shows, by kind (seconds); an error lingers.
    FLASH_SECONDS = {"commit": 0.12, "error": 0.6}

    def start_flash(self, node_id, property_name, kind="commit", now=None):
        """Start the short tint on the cell that just committed (or was
        rejected) and return its :class:`FlashRecord`. The canvas asks
        for a repaint; each frame carries the flash until it ends."""
        start = time.time() if now is None else float(now)
        duration = self.FLASH_SECONDS["commit" if kind == "commit" else "error"]
        self.flash = FlashRecord(
            node_id=str(node_id),
            property_name=str(property_name),
            end_time=start + duration,
            kind=kind,
            start_time=start,
        )
        return self.flash

    def clear_flash(self):
        """Drop the running flash (the graph it pointed into went away)."""
        self.flash = None

    def selected_node_ids(self):
        """The selected node ids (the selection's own set, not a copy)."""
        return self.selection.node_ids

    def selected_link_indices(self, links):
        """The indices into *links* whose keys are selected."""
        keys = self.selection.link_keys
        return {i for i, link in enumerate(links)
                if LinkKey.from_link(link) in keys} if keys else set()

    def link_colors(self):
        """The configured link colours a frame carries (``link_colors``)."""
        return link_colors(
            self.settings,
            InteractionState.__dataclass_fields__["link_colors"].default,
        )

    def viewport_record(self):
        viewport_fn = getattr(self._canvas, "viewport", None)
        if callable(viewport_fn):
            return viewport_fn()
        return self.viewport.record()

    def frame(self, time=None, *, advance=True):
        """Build and return the current :class:`Frame`."""
        return self._builder.build(
            self.viewport_record(), self.interaction_state(), time,
            advance=advance,
        )

    @property
    def latest(self):
        return self._builder.latest

    def hit(self, point):
        """Pick a screen point against the latest frame, building one first
        when none exists yet (input before the first paint)."""
        if self._builder.latest is None:
            self.frame()
        return self._builder.hit(point)

    def update_hover(self, point):
        """Hover what ``point`` picks: the node (or the port's node and
        the port) and the link under the cursor; nothing over empty space."""
        hit = self.hit(point)
        hover = self.hover
        kind = hit.kind if hit is not None else ""
        hover.node_id = hit.node_id if kind in ("node", "port") else ""
        hover.port = (hit.node_id, hit.pin, hit.is_output) if kind == "port" else None
        hover.link_index = hit.link_index if kind == "link" else -1

    # Input ----------------------------------------------------------------

    def handle(self, event):
        """Apply one :class:`InputEvent`; return the intents it produced."""
        if self._closed:
            return ()
        if event.kind == EventKind.RESIZE:
            self.viewport.resize(*event.delta)
            produced = ()
        elif event.kind in (EventKind.KEY_PRESS, EventKind.KEY_RELEASE):
            produced = self._key(event)
        else:
            produced = self._gestures.handle(event)
        self.invalidate()
        return produced

    def _key(self, event):
        if event.key == "Space":
            self.pointer.space_pressed = event.kind == EventKind.KEY_PRESS
            return ()
        if event.kind != EventKind.KEY_PRESS:
            return ()
        action = self.keymap.action_for(event.key, event.modifiers)
        if action is None:
            return ()
        make = _ACTION_INTENTS.get(action)
        if make is not None:
            intent = make()
            return (intent,) + self.apply(intent)
        if action == "toggleLinks":
            self.display.draw_links = not self.display.draw_links
        elif action == "toggleNodes":
            self.display.draw_nodes = not self.display.draw_nodes
        elif action == "toggleText":
            self.display.draw_text = not self.display.draw_text
        elif action == "toggleLinkDimming":
            self.display.set_link_dimming(not self.display.link_dimming_enabled)
        elif action == "frameAll":
            self.frame_all()
        elif action == "frameSelection":
            self.frame_selection()
        return ()

    # Intents --------------------------------------------------------------

    def apply(self, intent):
        """Carry out one intent; return any further intents it produced.

        View intents change view-model state here. Model writes go to the
        editor when there is one (and are returned either way); intents
        only a host can run (undo, auto-layout, navigation) are returned.
        """
        if isinstance(intent, _MODEL_WRITES):
            if self.editor is not None:
                self.editor.execute(intent)
            return ()
        kind = type(intent)
        if kind is intents.Pan:
            self.viewport.pan_by(intent.dx, intent.dy)
        elif kind is intents.Zoom:
            self.viewport.zoom_around(intent.zoom, intent.focus, self._graph_bounds())
        elif kind is intents.Select:
            self.selection.update(intent.mode, intent.node_ids, intent.link_keys)
        elif kind is intents.SelectAll:
            self.selection.update("union", self._node_ids(), ())
        elif kind is intents.ClearSelection:
            self.selection.update("replace", (), ())
        elif kind is intents.BeginMarquee:
            self.marquee.begin(self.selection, intent.origin, intent.mode)
        elif kind is intents.UpdateMarquee:
            self.marquee.current = (float(intent.current[0]), float(intent.current[1]))
            self._gestures.marquee_selection()
        elif kind is intents.FinishMarquee:
            self._gestures.marquee_selection()
            self.marquee.finish()
        elif kind is intents.BeginNodeDrag:
            self._gestures.begin_node_drag(intent.node_id, intent.toggle)
        elif kind is intents.UpdateNodeDrag:
            self._gestures.move_dragged_nodes(intent.dx, intent.dy)
        elif kind is intents.FinishNodeDrag:
            produced = self._gestures.finish_node_drag()
            for write in produced:
                self.apply(write)
            return produced
        elif kind is intents.DeleteSelection:
            delete = self.delete_selection()
            return (delete,) if delete is not None else ()
        return ()

    def connect(self, endpoints):
        """Connect two pins (an ``intents.LinkEndpoints``); returns the
        ``Connect`` intent, executed on the editor when there is one."""
        intent = intents.Connect(endpoints)
        self.apply(intent)
        return intent

    def delete_selection(self):
        """One ``Delete`` for the selected nodes and links, or None."""
        paths = tuple(sorted(self.selection.node_ids))
        links = tuple(
            intents.LinkRemoval(intents.LinkEndpoints(
                key.source_id, key.source_pin, key.target_id, key.target_pin,
                owner_property=key.owner_property,
                relationship=key.kind == KIND_RELATIONSHIP,
            ))
            for key in sorted(self.selection.link_keys, key=_key_tuple)
        )
        if not paths and not links:
            return None
        intent = intents.Delete(paths, links)
        self.apply(intent)
        return intent

    # Camera ---------------------------------------------------------------

    def _graph_bounds(self):
        bounds_fn = getattr(self._canvas, "graph_bounds", None)
        if callable(bounds_fn):
            return bounds_fn()
        return self._node_bounds(None)

    def _node_bounds(self, node_ids):
        frame = self._builder.latest or self.frame(advance=False)
        boxes = [
            (r.position[0], r.position[1],
             r.position[0] + r.size[0], r.position[1] + r.size[1])
            for r in frame.nodes if node_ids is None or r.node_id in node_ids
        ]
        if not boxes:
            return None
        return (min(b[0] for b in boxes), min(b[1] for b in boxes),
                max(b[2] for b in boxes), max(b[3] for b in boxes))

    def frame_all(self):
        """Fit every node into the canvas with a 10% margin."""
        bounds = self._node_bounds(None)
        return bounds is not None and self.viewport.frame_bounds(bounds, 1.1)

    def frame_selection(self):
        """Fit the selection (3x, as the widget's frameScene) or all."""
        if not self.selection.node_ids:
            return self.frame_all()
        bounds = self._node_bounds(self.selection.node_ids)
        return bounds is not None and self.viewport.frame_bounds(bounds, 3.0)

    # Lifetime -------------------------------------------------------------

    def close(self):
        """Drop the model subscription and listeners; frames stay usable."""
        if self._closed:
            return
        self._closed = True
        self._builder.close()
        self._listeners = []
