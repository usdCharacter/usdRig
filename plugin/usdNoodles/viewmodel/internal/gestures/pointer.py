#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The pointer gestures: pan, zoom, marquee and node drag, headless.

``PointerGestures`` turns ``InputEvent``s into view-model state changes
and intents with the widget's own rules (the press/move/release chain
of ``view/internal/events.py`` and the gesture handlers), minus
everything that needs a toolkit or the native renderer: links are
picked from the frame's sampled curves, and a node drag moves frame
transform offsets and ends in one ``SetPositions`` instead of writing the
live nodes.

- Wheel: zoom by ``1.15 ** (delta / 120)`` around the cursor.
- Middle drag, or left drag with space held: pan by the screen delta;
  with Ctrl held at the press, zoom by ``1 + dx / 120`` around the press.
- Left press on a node: select it (Ctrl toggles) and begin dragging the
  selection; release emits ``SetPositions`` for the moved nodes.
- Left press on empty space: clear the selection (unless Ctrl) and arm a
  marquee, "union" with Ctrl else "replace"; it selects once its larger
  side reaches 2 screen pixels.
"""

from __future__ import annotations

from UsdNoodles.model import LinkKey, intents

from ..frame.hit import _sample_curve
from ..input import Button, EventKind

ZOOM_STEP = 1.15
WHEEL_NOTCH = 120.0
MARQUEE_MIN_SCREEN_PX = 2.0


class PointerGestures:
    """Pointer gesture machine bound to one view model."""

    def __init__(self, view_model):
        self._vm = view_model

    def handle(self, event):
        """Apply one pointer event; return the intents it produced."""
        handler = {
            EventKind.PRESS: self._press,
            EventKind.MOVE: self._move,
            EventKind.RELEASE: self._release,
            EventKind.WHEEL: self._wheel,
        }.get(event.kind)
        return handler(event) if handler is not None else ()

    # Wheel ----------------------------------------------------------------

    def _wheel(self, event):
        vm = self._vm
        notches = event.delta[1] / WHEEL_NOTCH
        if not notches:
            return ()
        zoom = vm.viewport.zoom * (ZOOM_STEP ** notches)
        intent = intents.Zoom(event.position, zoom)
        vm.apply(intent)
        return (intent,)

    # Press ----------------------------------------------------------------

    def _press(self, event):
        vm = self._vm
        pointer = vm.pointer
        # One gesture at a time: a second press while a pan, zoom, node
        # drag or marquee is live is ignored, so its release cannot
        # strand the first gesture's state.
        if (pointer.panning or pointer.zooming or pointer.dragging_nodes
                or vm.marquee.active):
            return ()
        pointer.press_position = event.position
        pointer.last_position = event.position
        pointer.ctrl_on_press = event.ctrl
        if event.button == Button.MIDDLE or (
                event.button == Button.LEFT and pointer.space_pressed):
            pointer.panning = not event.ctrl
            pointer.zooming = event.ctrl
            pointer.press_zoom = vm.viewport.zoom
            return ()
        if event.button != Button.LEFT:
            return ()
        hit = vm.hit(event.position)
        # Ports, value cells and overlays start link drags, value drags
        # and popups in the widget; the headless machine leaves them be.
        if hit is not None and hit.kind != "node":
            return ()
        world = vm.viewport.screen_to_world(event.position)
        if hit is not None and hit.kind == "node" and hit.node_id:
            intent = intents.BeginNodeDrag(hit.node_id, event.ctrl)
            vm.apply(intent)
            return (intent,)
        produced = []
        if not event.ctrl:
            clear = intents.ClearSelection()
            vm.apply(clear)
            produced.append(clear)
        begin = intents.BeginMarquee(world, "union" if event.ctrl else "replace")
        vm.apply(begin)
        produced.append(begin)
        return tuple(produced)

    def begin_node_drag(self, node_id, toggle):
        vm = self._vm
        if toggle:
            vm.selection.update("toggle", (node_id,), ())
        elif node_id not in vm.selection.node_ids:
            vm.selection.update("replace", (node_id,), ())
        vm.pointer.dragging_nodes = True
        vm.pointer.drag_origin = vm.viewport.screen_to_world(vm.pointer.press_position)
        vm.pointer.drag_offset = (0.0, 0.0)
        vm.transform_generation += 1
        vm.transform_offsets = {}

    # Move -----------------------------------------------------------------

    def _move(self, event):
        vm = self._vm
        pointer = vm.pointer
        dx = event.position[0] - pointer.last_position[0]
        dy = event.position[1] - pointer.last_position[1]
        pointer.last_position = event.position
        if pointer.zooming:
            total = event.position[0] - pointer.press_position[0]
            intent = intents.Zoom(pointer.press_position,
                                  pointer.press_zoom * (1.0 + total / WHEEL_NOTCH))
            vm.apply(intent)
            return (intent,)
        if pointer.panning:
            intent = intents.Pan(dx, dy)
            vm.apply(intent)
            return (intent,)
        world = vm.viewport.screen_to_world(event.position)
        if pointer.dragging_nodes:
            origin = pointer.drag_origin or world
            total = (world[0] - origin[0], world[1] - origin[1])
            step = (total[0] - pointer.drag_offset[0], total[1] - pointer.drag_offset[1])
            intent = intents.UpdateNodeDrag(step[0], step[1])
            vm.apply(intent)
            return (intent,)
        if vm.marquee.active:
            intent = intents.UpdateMarquee(world)
            vm.apply(intent)
            return (intent,)
        vm.update_hover(event.position)
        return ()

    def move_dragged_nodes(self, dx, dy):
        vm = self._vm
        ox, oy = vm.pointer.drag_offset
        vm.pointer.drag_offset = (ox + dx, oy + dy)
        offset = vm.pointer.drag_offset
        vm.transform_offsets = {node_id: offset for node_id in vm.selection.node_ids}

    # Release --------------------------------------------------------------

    def _release(self, event):
        vm = self._vm
        pointer = vm.pointer
        if pointer.panning or pointer.zooming:
            pointer.panning = pointer.zooming = False
            return ()
        if pointer.dragging_nodes:
            finish = intents.FinishNodeDrag()
            return (finish,) + vm.apply(finish)
        if vm.marquee.active:
            finish = intents.FinishMarquee()
            vm.apply(finish)
            return (finish,)
        return ()

    def finish_node_drag(self):
        """End the drag: one ``SetPositions`` for what actually moved."""
        vm = self._vm
        vm.pointer.dragging_nodes = False
        offsets = vm.transform_offsets
        vm.transform_offsets = {}
        vm.transform_generation += 1
        frame = vm.frame(advance=False)
        start, positions = [], []
        for record in frame.nodes:
            dx, dy = offsets.get(record.node_id, (0.0, 0.0))
            if not (dx or dy):
                continue
            x, y = record.position
            start.append((record.node_id, (x, y)))
            positions.append((record.node_id, (x + dx, y + dy)))
        if not positions:
            return ()
        return (intents.SetPositions(tuple(positions), "Move Nodes",
                                     tuple(start), warn=True),)

    # Marquee --------------------------------------------------------------

    def marquee_selection(self):
        """Reselect from the marquee's base: nodes and links it touches."""
        vm = self._vm
        marquee = vm.marquee
        rect = marquee.rect()
        zoom = vm.viewport.zoom or 1.0
        nodes, links = set(), set()
        if max(rect[2] - rect[0], rect[3] - rect[1]) >= MARQUEE_MIN_SCREEN_PX / zoom:
            frame = vm.frame(advance=False)
            for record in frame.nodes:
                x, y = record.position
                w, h = record.size
                if x <= rect[2] and rect[0] <= x + w and y <= rect[3] and rect[1] <= y + h:
                    nodes.add(record.node_id)
            live = vm.live_links()
            for record in frame.links:
                if record.index >= len(live) or not _touches(record, rect):
                    continue
                links.add(LinkKey.from_link(live[record.index]))
        vm.selection.marquee(marquee.base, marquee.mode, nodes, links)


def _touches(record, rect):
    """Whether the link's sampled curve has a point inside ``rect``."""
    bounds = record.bounds
    if bounds and (bounds[2] < rect[0] or rect[2] < bounds[0]
                   or bounds[3] < rect[1] or rect[3] < bounds[1]):
        return False
    for x, y in _sample_curve(record.start, record.end, record.vertical_end_tangent):
        if rect[0] <= x <= rect[2] and rect[1] <= y <= rect[3]:
            return True
    return False
