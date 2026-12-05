#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The captured ``Frame`` and picking against it.

``Frame.hit(point)`` is pure: it uses only the frame's revision, hit
candidates, transforms and draw ordering, so a retained frame still picks
after the model moves on. Link curves are sampled with the native
``LinkGeometry`` adaptive sampler -- the same curve the draw path samples --
when ``native.core`` is importable, else a straight 16-segment fallback so
capture and picking still work headless.

Moved from ``graphview/frame.py`` (plan stage 5).
"""

from __future__ import annotations

from dataclasses import dataclass, field

from pxr import Gf

from .records import (
    AnimationOutputs,
    Hit,
    HitCandidates,
    HitParams,
    HotboxRecord,
    OverlayState,
    PortHighlightRecord,
    TemporaryLinkRecord,
    TransformFrameInputs,
    Viewport,
    _contains,
    _expanded,
    _key_tuple,
    _pair,
    _str,
)

try:
    from UsdNoodles.native.core import LinkGeometry
except ImportError:  # the extension is not built here: straight fallback
    LinkGeometry = None


# Link pick tolerance mirrors LinkRenderer.findLinkUnderCursor: the drawn
# ribbon half-width floored at 2 on-screen px.
_LINK_HALF_WIDTH_FRACTION = 0.5
_MIN_LINK_PICK_TOLERANCE_PX = 2.0
# Max chord deviation (world units) of the adaptive pick curve; mirrors
# linkRenderer._PICK_CURVE_FLATNESS, the value sampleLinkCurveAdaptive passes.
_PICK_CURVE_FLATNESS = 0.5


def _sample_curve(start, end, vertical_end_tangent):
    """World-space polyline for a link curve, as ``(x, y)`` tuples.

    Uses the native ``LinkGeometry`` adaptive sampling -- the same curve
    the draw path samples -- when the native module is importable, else
    a straight 16-segment fallback so capture still works headless.
    """
    try:
        points = LinkGeometry.sampleLinkCurveAdaptive(
            Gf.Vec2d(start[0], start[1]),
            Gf.Vec2d(end[0], end[1]),
            bool(vertical_end_tangent),
            _PICK_CURVE_FLATNESS,
        )
        return [(float(p[0]), float(p[1])) for p in points] or [
            (float(start[0]), float(start[1])),
            (float(end[0]), float(end[1])),
        ]
    except Exception:
        x0, y0 = float(start[0]), float(start[1])
        x1, y1 = float(end[0]), float(end[1])
        return [
            (x0 + (x1 - x0) * i / 16.0, y0 + (y1 - y0) * i / 16.0)
            for i in range(17)
        ]


def _curve_bounds(start, end, vertical_end_tangent):
    """Tight ``(min_x, min_y, max_x, max_y)`` box of the sampled curve."""
    points = _sample_curve(start, end, vertical_end_tangent)
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return (min(xs), min(ys), max(xs), max(ys))


def _point_segment_distance_sq(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq <= 0.0:
        return (px - ax) * (px - ax) + (py - ay) * (py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / length_sq
    t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    cx, cy = ax + t * dx, ay + t * dy
    return (px - cx) * (px - cx) + (py - cy) * (py - cy)


def _uses_vertical_curve(link):
    """Match the native LinkRenderManager instance tangent flag."""
    return (
        not bool(getattr(link, "isDangling", False))
        and bool(_str(getattr(link, "targetNodeId", "")))
        and not _str(getattr(link, "targetPort", ""))
    )


@dataclass(frozen=True, slots=True)
class Frame:
    """One immutable capture: revision, generation, viewport, node and
    link records (dangling links as explicit records sharing storage
    with ``links``), overlay/hotbox records, transform inputs, hit
    candidates and resolved animations. ``nv-render-*`` consume this."""

    revision: int = 0
    identity_generation: int = 0
    time: float = 0.0
    viewport: Viewport = field(default_factory=Viewport)
    nodes: tuple = ()
    links: tuple = ()
    dangling_links: tuple = ()
    overlay: OverlayState = field(default_factory=OverlayState)
    hotbox: HotboxRecord = field(default_factory=HotboxRecord)
    temporary_link: TemporaryLinkRecord | None = None
    draw_links: bool = True
    dangling_hover: int = -1
    link_colors: tuple = ((1.0, 1.0, 0.0, 1.0), (1.0, 1.0, 0.3, 1.0),
                          (0.31, 0.55, 0.86, 1.0), (0.78, 0.24, 0.24, 1.0),
                          (0.31, 0.78, 0.47, 1.0))
    transform_inputs: TransformFrameInputs = field(
        default_factory=TransformFrameInputs
    )
    hit_candidates: HitCandidates = field(default_factory=HitCandidates)
    hit_params: HitParams = field(default_factory=HitParams)
    animations: AnimationOutputs = field(default_factory=AnimationOutputs)
    content_changed: bool = False
    node_under_cursor: str = ""
    link_under_cursor: int = -1
    hovered_port: tuple | None = None
    value_hover: tuple | None = None
    value_cells: tuple = ()
    # What the canvas passes read besides the records above (plan stage
    # 6): the display toggles, the value-cell font size, the group
    # stickers and the port-highlight inputs.
    draw_nodes: bool = True
    draw_text: bool = True
    show_minimap: bool = True
    value_font_size: float = 12.0
    stickers: tuple = ()
    port_highlights: PortHighlightRecord = field(
        default_factory=PortHighlightRecord
    )

    def __post_init__(self):
        object.__setattr__(self, "nodes", tuple(self.nodes))
        object.__setattr__(self, "stickers", tuple(self.stickers))
        object.__setattr__(self, "links", tuple(self.links))
        object.__setattr__(
            self, "dangling_links", tuple(self.dangling_links)
        )
        object.__setattr__(self, "value_cells", tuple(self.value_cells))

    def hit(self, point):
        """Pick ``point`` (screen space) against this frame's candidates.

        Pure: uses only this frame's revision, candidates, transforms
        and draw ordering, so a retained frame hits after the model
        moves on. Returns a :class:`Hit` or None.
        """
        return hit_frame(self, point)


def find_node(frame, node_id):
    """The :class:`NodeRecord` for ``node_id``, or None (linear scan)."""
    for record in frame.nodes:
        if record.node_id == node_id:
            return record
    return None


def find_link(frame, link_id):
    """The :class:`LinkRecord` matching ``link_id``, or None."""
    wanted = _key_tuple(link_id)
    for record in frame.links:
        if _key_tuple(record.link_id) == wanted:
            return record
    return None


def _hit_overlay(frame, x, y):
    """Screen-space overlay/hotbox pick, or None.

    Order mirrors press dispatch: the hotbox and modal editors intercept
    before graph picks.
    """
    overlay = frame.overlay
    hotbox = frame.hotbox
    if hotbox.visible and hotbox.rect is not None and _contains(
        hotbox.rect, x, y
    ):
        return ("hotbox", "", "", False, -1, None, hotbox.item_at(x, y), "")
    editor = overlay.value_editor
    if (
        editor is not None
        and editor.rect is not None
        and _contains(editor.rect, x, y)
    ):
        return (
            "overlay",
            editor.node_id,
            editor.property_name,
            False,
            -1,
            None,
            editor.component,
            "value_editor",
        )
    for detail, popup in (
        ("hotkey_popup", overlay.hotkey_popup),
        ("navigation_popup", overlay.navigation_popup),
        ("token_popup", overlay.token_popup),
    ):
        if (
            popup.visible
            and popup.rect is not None
            and _contains(popup.rect, x, y)
        ):
            return ("overlay", "", "", False, -1, None, 0, detail)
    if (
        overlay.mung_visible
        and overlay.mung_rect is not None
        and _contains(overlay.mung_rect, x, y)
    ):
        return ("overlay", "", "", False, -1, None, 0, "mung_ladder")
    if overlay.rename_node_id and _hit_rename_rect(frame, x, y):
        return ("overlay", overlay.rename_node_id, "", False, -1, None, 0, "rename")
    return None


def _hit_rename_rect(frame, x, y):
    """Whether a screen point lands in the rename editor band.

    The rename editor rides the renamed node's title bar; the band is
    the top row-height of that node in screen space.
    """
    record = find_node(frame, frame.overlay.rename_node_id)
    if record is None:
        return False
    dx, dy = frame.transform_inputs.offset_for(record.node_id)
    x0, y0 = frame.viewport.world_to_screen(
        (record.position[0] + dx, record.position[1] + dy)
    )
    x1, y1 = frame.viewport.world_to_screen(
        (
            record.position[0] + dx + record.size[0],
            record.position[1]
            + dy
            + (record.port_line_height or record.size[1]),
        )
    )
    return _contains(
        (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)), x, y
    )


def _hit_value_cell(frame, world_x, world_y):
    """World-space value-cell pick over caller-measured candidates."""
    if not frame.hit_params.show_values:
        return None
    zoom = frame.viewport.zoom if frame.viewport.zoom else 1.0
    for cell in frame.value_cells:
        record = find_node(frame, cell.node_id)
        if record is None:
            continue
        if (
            float(record.port_line_height) * zoom
            < float(frame.hit_params.value_min_pixel_height)
        ):
            continue
        if _contains(cell.rect, world_x, world_y):
            return (
                "value_cell",
                cell.node_id,
                cell.pin_name,
                False,
                -1,
                None,
                cell.component,
                "",
            )
    return None


def _hit_port(frame, world_x, world_y):
    """World-space pin-row pick, topmost-first like the draw order.

    Each pin's band is its cached center +/- half the row height -- the
    same per-pin layout the renderer uses, so picks match what's drawn.
    """
    by_id = {}
    for record in frame.nodes:
        by_id[record.node_id] = record
    for candidate in frame.hit_candidates.nodes:
        record = by_id.get(candidate.node_id)
        if record is None or record.title_collapsed:
            continue
        dx, dy = frame.transform_inputs.offset_for(record.node_id)
        left = record.position[0] + dx
        right = left + record.size[0]
        if not (left <= world_x <= right):
            continue
        half = record.port_line_height * 0.5
        for pins, centers, is_output in (
            (record.input_pins, record.input_centers, False),
            (record.output_pins, record.output_centers, True),
        ):
            for i, pin in enumerate(pins):
                if i >= len(centers):
                    break
                center = record.position[1] + dy + centers[i]
                if center - half <= world_y <= center + half:
                    return (
                        "port",
                        record.node_id,
                        pin,
                        is_output,
                        -1,
                        None,
                        0,
                        "",
                    )
    return None


def _hit_node(frame, world_x, world_y):
    """World-space node-body pick over offset-applied bounds."""
    for candidate in frame.hit_candidates.nodes:
        if _contains(candidate.bounds, world_x, world_y):
            return ("node", candidate.node_id, "", False, -1, None, 0, "")
    return None


def _hit_link(frame, world_x, world_y):
    """World-space link pick: bounds broad-phase, curve narrow-phase."""
    zoom = frame.viewport.zoom if frame.viewport.zoom else 1.0
    tolerance = max(
        _LINK_HALF_WIDTH_FRACTION * frame.hit_params.link_line_width,
        _MIN_LINK_PICK_TOLERANCE_PX / zoom,
    )
    by_index = {}
    for record in frame.links:
        by_index.setdefault(record.index, record)
    for candidate in frame.hit_candidates.links:
        if not _contains(
            _expanded(candidate.bounds, tolerance), world_x, world_y
        ):
            continue
        record = by_index.get(candidate.index)
        if record is None or _key_tuple(
            record.link_id
        ) != _key_tuple(candidate.link_id):
            record = find_link(frame, candidate.link_id)
        if record is None:
            continue
        points = _sample_curve(
            record.start, record.end, record.vertical_end_tangent
        )
        tolerance_sq = tolerance * tolerance
        for (ax, ay), (bx, by) in zip(points, points[1:]):
            if (
                _point_segment_distance_sq(
                    world_x, world_y, ax, ay, bx, by
                )
                <= tolerance_sq
            ):
                return (
                    "link",
                    "",
                    "",
                    False,
                    record.index,
                    record.link_id,
                    0,
                    "dangling" if record.is_dangling else "",
                )
    return None


def hit_frame(frame, point):
    """Pick a screen-space ``point`` against ``frame``; a :class:`Hit` or
    None. Order: overlay/hotbox, value cells, ports, nodes, links."""
    screen = _pair(point)
    world = frame.viewport.screen_to_world(screen)
    found = _hit_overlay(frame, screen[0], screen[1])
    if found is None:
        found = _hit_value_cell(frame, world[0], world[1])
    if found is None:
        found = _hit_port(frame, world[0], world[1])
    if found is None:
        found = _hit_node(frame, world[0], world[1])
    if found is None:
        found = _hit_link(frame, world[0], world[1])
    if found is None:
        return None
    kind, node_id, pin, is_output, index, link_id, comp, detail = found
    return Hit(
        kind=kind,
        node_id=node_id,
        pin=pin,
        is_output=is_output,
        link_index=index,
        link_id=link_id,
        component=comp,
        detail=detail,
        screen=screen,
        world=world,
        revision=frame.revision,
        identity_generation=frame.identity_generation,
    )
