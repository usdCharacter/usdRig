#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Frozen frame records: what a captured ``Frame`` pins.

Records are frozen dataclasses and tuples: positions, sizes, colors and
endpoints are plain ``(x, y)`` / ``(r, g, b[, a])`` tuples, never live USD
handles, mutable native objects, closures over a widget, or dicts. The
builder (``builder.py``) detaches them from the live graph and the view
model's state; ``hit.py`` holds the ``Frame`` itself and picking.

Moved from ``graphview/frame.py`` (plan stage 5). Standard library only.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from ....pinNames import is_relationship_input_pin, is_relationship_pin


# Pan completion snap mirrors GraphView._updatePanAnimation.
_PAN_SNAP_WORLD = 0.5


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


def _contains(bounds, x, y):
    min_x, min_y, max_x, max_y = bounds
    return min_x <= x <= max_x and min_y <= y <= max_y


def _expanded(bounds, margin):
    min_x, min_y, max_x, max_y = bounds
    return (min_x - margin, min_y - margin, max_x + margin, max_y + margin)


@dataclass(frozen=True, slots=True)
class Viewport:
    """The pinned viewport half of a frame.

    ``(pan_x, pan_y)`` is the top-left world corner and ``zoom`` the
    screen-per-world scale, matching the projection helpers: world =
    screen / zoom + pan.
    """

    pan_x: float = 0.0
    pan_y: float = 0.0
    zoom: float = 1.0
    width: float = 0.0
    height: float = 0.0

    @property
    def world_bounds(self):
        """Visible ``(min_x, min_y, max_x, max_y)`` in world space."""
        zoom = self.zoom if self.zoom else 1.0
        return (
            self.pan_x,
            self.pan_y,
            self.pan_x + self.width / zoom,
            self.pan_y + self.height / zoom,
        )

    def screen_to_world(self, point):
        """World ``(x, y)`` for a screen-space point."""
        x, y = _pair(point)
        zoom = self.zoom if self.zoom else 1.0
        return (x / zoom + self.pan_x, y / zoom + self.pan_y)

    def world_to_screen(self, point):
        """Screen-space ``(x, y)`` for a world point."""
        x, y = _pair(point)
        zoom = self.zoom if self.zoom else 1.0
        return ((x - self.pan_x) * zoom, (y - self.pan_y) * zoom)


@dataclass(frozen=True, slots=True)
class LinkId:
    """Canonical identity of one link, spelled field-for-field like the
    model layer's key so ``_key_tuple`` equates them without an import.
    """

    kind: str = "attribute"
    owner_property: str = ""
    source_id: str = ""
    source_pin: str = ""
    target_id: str = ""
    target_pin: str = ""
    dangling_id: str = ""

    @property
    def sources_flip(self):
        """Whether the edge keeps an authored sources-to-sources direction.

        ``pinUtils.make_link_for_relationship`` keeps the authored
        direction when a relationship input pin targets another
        relationship input pin instead of treating the current prim as
        the output side; such an edge sources from an input pin by design.
        """
        return is_relationship_input_pin(self.owner_property) and \
            is_relationship_input_pin(self.source_pin)


def link_id_for(link):
    """Derive the canonical :class:`LinkId` for a link object."""
    relationship = bool(getattr(link, "is_relationship_link", False))
    dangling_id = ""
    if bool(getattr(link, "isDangling", False)):
        if _str(getattr(link, "danglingDirection", "")) == "output":
            dangling_id = _str(getattr(link, "targetNodeId", ""))
        else:
            dangling_id = _str(getattr(link, "sourceNodeId", ""))
    return LinkId(
        kind="relationship" if relationship else "attribute",
        owner_property=_str(getattr(link, "propertyName", "")),
        source_id=_str(getattr(link, "sourceNodeId", "")),
        source_pin=_str(getattr(link, "sourcePort", "")),
        target_id=_str(getattr(link, "targetNodeId", "")),
        target_pin=_str(getattr(link, "targetPort", "")),
        dangling_id=dangling_id,
    )


@dataclass(frozen=True, slots=True)
class PortRecord:
    """One pin's draw/hit facts: world center plus its visible row slot."""

    name: str = ""
    is_output: bool = False
    center: tuple = (0.0, 0.0)
    row_slot: int = 0
    row_kind: int = 0

    def __post_init__(self):
        object.__setattr__(self, "center", _pair(self.center))


@dataclass(frozen=True, slots=True)
class ValueInput:
    """The inputs one value cell renders from: row identity plus the raw
    components. Measured widths and fitted texts stay with the text
    managers; the frame pins only what they measure from.

    ``type_name`` selects the fitted display format, ``state`` (spelling
    ``noodlesValues.STATE_*``) and ``editable`` select the pill colors, so
    the text primitive resolves both from the record, never a live row.
    """

    pin_name: str = ""
    property_name: str = ""
    kind: str = ""
    count: int = 0
    components: tuple = ()
    has_swatch: bool = False
    type_name: str = ""
    state: str = "authored"
    editable: bool = True

    def __post_init__(self):
        object.__setattr__(self, "components", tuple(self.components))


@dataclass(frozen=True, slots=True)
class GlyphInputs:
    """The inputs glyph baking measures from: font size and show flags."""

    font_size: float = 12.0
    show_values: bool = True
    min_pixel_height: float = 0.0


@dataclass(frozen=True, slots=True)
class NodeRecord:
    """One node's detached draw/hit facts.

    ``position`` is the base position; transient drag offsets ride in
    :class:`TransformFrameInputs` and are applied by the renderer (and
    by the hit candidates) without rewriting this record. ``node_type``,
    the pin-type pairs and ``title_icon_path`` exist for the render-owned
    mirror, whose C++ readers fall back to ``node.type`` for colors and
    labels when display color and pin types are absent.
    """

    node_id: str = ""
    position: tuple = (0.0, 0.0)
    size: tuple = (0.0, 0.0)
    z_order: int = 0
    title: str = ""
    type_name: str = ""
    node_type: str = ""
    title_icon_path: str = ""
    title_collapsed: bool = False
    input_pins: tuple = ()
    output_pins: tuple = ()
    input_pin_types: tuple = ()
    output_pin_types: tuple = ()
    port_start_y: float = 0.0
    port_line_height: float = 0.0
    input_centers: tuple = ()
    output_centers: tuple = ()
    input_row_kinds: tuple = ()
    input_row_slots: tuple = ()
    output_row_kinds: tuple = ()
    output_row_slots: tuple = ()
    ports: tuple = ()
    value_inputs: tuple = ()
    glyph_inputs: GlyphInputs = field(default_factory=GlyphInputs)
    value_cell_width: float = 0.0
    port_width: float = 0.0
    display_color: tuple | None = None
    selected: bool = False
    hovered: bool = False
    has_renderer: bool = False
    generation: int = 0

    @property
    def relationship_input_pins(self):
        """The input pins that are relationship pins, in order."""
        return tuple(pin for pin in self.input_pins if is_relationship_pin(pin))

    @property
    def relationship_output_pins(self):
        """The output pins that are relationship pins, in order."""
        return tuple(pin for pin in self.output_pins if is_relationship_pin(pin))

    def __post_init__(self):
        object.__setattr__(self, "position", _pair(self.position))
        object.__setattr__(self, "size", _pair(self.size))
        object.__setattr__(self, "input_pins", tuple(self.input_pins))
        object.__setattr__(self, "output_pins", tuple(self.output_pins))
        object.__setattr__(
            self,
            "input_pin_types",
            tuple(
                (str(pin), str(pin_type))
                for pin, pin_type in self.input_pin_types
            ),
        )
        object.__setattr__(
            self,
            "output_pin_types",
            tuple(
                (str(pin), str(pin_type))
                for pin, pin_type in self.output_pin_types
            ),
        )
        object.__setattr__(
            self, "input_centers", tuple(float(v) for v in self.input_centers)
        )
        object.__setattr__(
            self, "output_centers", tuple(float(v) for v in self.output_centers)
        )
        object.__setattr__(
            self, "input_row_kinds", tuple(int(v) for v in self.input_row_kinds)
        )
        object.__setattr__(
            self, "input_row_slots", tuple(int(v) for v in self.input_row_slots)
        )
        object.__setattr__(
            self, "output_row_kinds", tuple(int(v) for v in self.output_row_kinds)
        )
        object.__setattr__(
            self, "output_row_slots", tuple(int(v) for v in self.output_row_slots)
        )
        object.__setattr__(self, "ports", tuple(self.ports))
        object.__setattr__(self, "value_inputs", tuple(self.value_inputs))
        if self.display_color is not None:
            object.__setattr__(
                self,
                "display_color",
                tuple(float(v) for v in self.display_color),
            )

    @property
    def bounds(self):
        """Base ``(min_x, min_y, max_x, max_y)`` in world space."""
        x, y = self.position
        w, h = self.size
        return (x, y, x + w, y + h)


@dataclass(frozen=True, slots=True)
class LinkRecord:
    """One link's detached draw/hit facts.

    ``start``/``end`` are the curve inputs (the same pair the draw path
    samples); ``bounds`` is the sampled-curve box. Dangling links are
    explicit records: they draw and hit independently of adjacency.
    ``index`` is the link's position in the graph list at capture.
    """

    link_id: LinkId = field(default_factory=LinkId)
    index: int = -1
    start: tuple = (0.0, 0.0)
    end: tuple = (0.0, 0.0)
    vertical_end_tangent: bool = False
    bounds: tuple = (0.0, 0.0, 0.0, 0.0)
    is_dangling: bool = False
    dangling_direction: str = ""
    is_relationship: bool = False
    selected: bool = False
    hovered: bool = False
    generation: int = 0
    highlighted: bool = False
    target_property: str = ""

    def __post_init__(self):
        object.__setattr__(self, "start", _pair(self.start))
        object.__setattr__(self, "end", _pair(self.end))
        bounds = _rect(self.bounds)
        object.__setattr__(
            self, "bounds", bounds if bounds is not None else (0.0,) * 4
        )


@dataclass(frozen=True, slots=True)
class PopupRecord:
    """A screen-space popup: visibility, rect, and detached entry labels."""

    visible: bool = False
    rect: tuple | None = None
    entries: tuple = ()

    def __post_init__(self):
        object.__setattr__(self, "rect", _rect(self.rect))
        object.__setattr__(
            self, "entries", tuple(_str(e) for e in self.entries)
        )


@dataclass(frozen=True, slots=True)
class ValueEditorRecord:
    """The inline value editor: target, detached text, and screen rect."""

    node_id: str = ""
    property_name: str = ""
    component: int = 0
    text: str = ""
    rect: tuple | None = None
    has_error: bool = False

    def __post_init__(self):
        object.__setattr__(self, "rect", _rect(self.rect))


@dataclass(frozen=True, slots=True)
class FlashRecord:
    """A post-commit value flash: target plus its absolute start and end
    times (wall-clock seconds). The view model starts one
    (``GraphEditorViewModel.start_flash``); a frame carries it while
    ``time < end_time``, and the value-cell pass tints the cell and keeps
    asking for repaints until then."""

    node_id: str = ""
    property_name: str = ""
    component: int = 0
    end_time: float = 0.0
    kind: str = "commit"
    start_time: float = 0.0

    def running(self, now):
        """Whether the flash still shows at wall-clock ``now``."""
        return now < float(self.end_time)


@dataclass(frozen=True, slots=True)
class PortHighlightRecord:
    """What the port-highlight pass draws from.

    The hovered port and the link drag's source (the native producer
    compares these itself), whether the port geometry must be rebuilt
    this paint (``geometry_changed``: an in-place connection change, a
    content change, or a node or link drag in progress, all as of the
    frame's capture), and the port appearance from the settings.
    """

    hovered_port: tuple | None = None
    dragging_link: bool = False
    source_node: str = ""
    source_port: str = ""
    source_is_output: bool = False
    geometry_changed: bool = False
    ring_thickness: float = 2.0
    connected_fill: tuple = (0.7, 0.8, 0.0, 1.0)
    connected_ring: tuple = (1.0, 1.0, 1.0, 0.0)
    disconnected_fill: tuple = (0.235, 0.235, 0.235, 1.0)
    disconnected_ring: tuple = (0.7, 0.8, 0.0, 1.0)
    hover_color: tuple = (0.4, 0.7, 1.0, 1.0)

    def __post_init__(self):
        if self.hovered_port is not None:
            try:
                node_id, pin, is_output = tuple(self.hovered_port)
                hovered = (_str(node_id), _str(pin), bool(is_output))
            except Exception:
                hovered = None
            object.__setattr__(self, "hovered_port", hovered)
        for name in ("connected_fill", "connected_ring", "disconnected_fill",
                     "disconnected_ring", "hover_color"):
            object.__setattr__(self, name, tuple(getattr(self, name)))


@dataclass(frozen=True, slots=True)
class StickerRecord:
    """One group sticker (a backdrop behind nodes), detached."""

    name: str = ""
    position: tuple = (0.0, 0.0)
    size: tuple = (0.0, 0.0)
    color: tuple = (0.5, 0.5, 0.5)
    corner_radius: float = 0.0
    stroke_color: tuple = (0.0, 0.0, 0.0, 0.0)

    def __post_init__(self):
        object.__setattr__(self, "position", _pair(self.position))
        object.__setattr__(self, "size", _pair(self.size))
        object.__setattr__(self, "color", tuple(self.color))
        object.__setattr__(self, "stroke_color", tuple(self.stroke_color))


@dataclass(frozen=True, slots=True)
class OverlayState:
    """Overlay geometry, shared shape for capture input and output.

    Capture resolves the time-derived members (an expired flash becomes
    None) and pins the rest verbatim.
    """

    status_node_id: str = ""
    marquee_rect: tuple | None = None
    hotkey_popup: PopupRecord = field(default_factory=PopupRecord)
    navigation_popup: PopupRecord = field(default_factory=PopupRecord)
    rename_node_id: str = ""
    value_editor: ValueEditorRecord | None = None
    token_popup: PopupRecord = field(default_factory=PopupRecord)
    mung_visible: bool = False
    mung_rect: tuple | None = None
    mung_target: tuple | None = None
    flash: FlashRecord | None = None

    def __post_init__(self):
        object.__setattr__(self, "marquee_rect", _rect(self.marquee_rect))
        object.__setattr__(self, "mung_rect", _rect(self.mung_rect))
        if self.mung_target is not None:
            try:
                node_id, prop = tuple(self.mung_target)[:2]
                object.__setattr__(
                    self, "mung_target", (_str(node_id), _str(prop))
                )
            except Exception:
                object.__setattr__(self, "mung_target", None)


@dataclass(frozen=True, slots=True)
class TemporaryLinkRecord:
    link: LinkRecord
    free_at_end: bool = True
    snapped: bool = False
    color: tuple = (0.0, 0.8, 1.0)
    radius: float = 8.0
    stroke_width: float = 2.0


@dataclass(frozen=True, slots=True)
class HotboxRecord:
    """Node-creation hotbox: visibility, screen rect, entries, selection."""

    visible: bool = False
    rect: tuple | None = None
    entries: tuple = ()
    selected_index: int = -1
    rows: tuple = ()
    alpha: float = 1.0
    labels: tuple = ()
    input_rect: tuple | None = None
    input_label: tuple | None = None
    scrollbar: tuple | None = None
    list_clip: tuple | None = None
    cursor_rect: tuple | None = None

    def __post_init__(self):
        object.__setattr__(self, "rect", _rect(self.rect))
        object.__setattr__(
            self, "entries", tuple(_str(e) for e in self.entries)
        )
        object.__setattr__(self, "rows", tuple((int(i), _rect(r)) for i, r in self.rows))

    def contains(self, x, y):
        return self.rect is not None and _contains(self.rect, x, y)

    def item_at(self, x, y):
        if not self.contains(x, y) or (self.list_clip and not _contains(self.list_clip, x, y)):
            return -1
        if self.scrollbar:
            left, top, width, height = self.scrollbar[:4]
            if _contains((left, top, left + width, top + height), x, y):
                return -1
        for index, rect in self.rows:
            if rect[0] <= x <= rect[2] and rect[1] <= y < rect[3]:
                return index
        return -1


@dataclass(frozen=True, slots=True)
class TransformOffset:
    """One transient node offset, keyed by generation as well as id so a
    stale drag delta can never apply to a rebuilt node."""

    node_id: str = ""
    generation: int = 0
    dx: float = 0.0
    dy: float = 0.0


@dataclass(frozen=True, slots=True)
class TransformFrameInputs:
    """The ``NodeTransformFrame`` inputs: one offset map per capture."""

    generation: int = 0
    offsets: tuple = ()

    def __post_init__(self):
        object.__setattr__(self, "offsets", tuple(self.offsets))

    def offset_for(self, node_id):
        """``(dx, dy)`` for a live-generation node, else ``(0.0, 0.0)``."""
        for offset in self.offsets:
            if (
                offset.node_id == node_id
                and offset.generation == self.generation
            ):
                return (offset.dx, offset.dy)
        return (0.0, 0.0)


@dataclass(frozen=True, slots=True)
class PanAnim:
    """Pan animation inputs: current/target corners, speed, and whether the
    animation is still running."""

    current_x: float = 0.0
    current_y: float = 0.0
    target_x: float = 0.0
    target_y: float = 0.0
    speed: float = 18.0
    animating: bool = False


@dataclass(frozen=True, slots=True)
class AnimationOutputs:
    """Time-resolved animation outputs pinned by one capture."""

    advanced_time: float = 0.0
    pan_x: float = 0.0
    pan_y: float = 0.0
    pan_animating: bool = False
    flash: FlashRecord | None = None
    link_dimming: float = 1.0


@dataclass(frozen=True, slots=True)
class NodeHitCandidate:
    """One node's hit facts: id, offset-applied bounds, draw order."""

    node_id: str = ""
    bounds: tuple = (0.0, 0.0, 0.0, 0.0)
    z_order: int = 0

    def __post_init__(self):
        bounds = _rect(self.bounds)
        object.__setattr__(
            self, "bounds", bounds if bounds is not None else (0.0,) * 4
        )


@dataclass(frozen=True, slots=True)
class LinkHitCandidate:
    """One link's hit facts: graph index, id, and curve bounds."""

    index: int = -1
    link_id: LinkId = field(default_factory=LinkId)
    bounds: tuple = (0.0, 0.0, 0.0, 0.0)

    def __post_init__(self):
        bounds = _rect(self.bounds)
        object.__setattr__(
            self, "bounds", bounds if bounds is not None else (0.0,) * 4
        )


@dataclass(frozen=True, slots=True)
class HitCandidates:
    """The frame's hit data: node candidates topmost-first, links in draw
    order. Shared across captures while the graph records are unchanged."""

    nodes: tuple = ()
    links: tuple = ()

    def __post_init__(self):
        object.__setattr__(self, "nodes", tuple(self.nodes))
        object.__setattr__(self, "links", tuple(self.links))


@dataclass(frozen=True, slots=True)
class HitParams:
    """Pick constants pinned with the frame so hit and draw agree."""

    link_line_width: float = 12.0
    port_hit_radius: float = 8.0
    show_values: bool = True
    value_min_pixel_height: float = 0.0


@dataclass(frozen=True, slots=True)
class ValueCellCandidate:
    """One caller-measured value cell: the frame pins it, never measures."""

    node_id: str = ""
    pin_name: str = ""
    component: int = 0
    rect: tuple = (0.0, 0.0, 0.0, 0.0)

    def __post_init__(self):
        bounds = _rect(self.rect)
        object.__setattr__(
            self, "rect", bounds if bounds is not None else (0.0,) * 4
        )


@dataclass(frozen=True, slots=True)
class InteractionState:
    """Frozen capture inputs from the interaction layer.

    Selection, hover, drag offsets, overlay/hotbox geometry, pick
    constants, value/glyph inputs and animation state -- everything the
    frame resolves or pins that is not the graph itself.
    """

    selected_nodes: tuple = ()
    selected_links: tuple = ()
    node_under_cursor: str = ""
    link_under_cursor: int = -1
    hovered_port: tuple | None = None
    value_hover: tuple | None = None
    port_hit_radius: float = 8.0
    link_line_width: float = 12.0
    show_values: bool = True
    value_min_pixel_height: float = 0.0
    content_changed: bool = False
    font_size: float = 12.0
    time_code: float | None = None
    transform_inputs: TransformFrameInputs = field(
        default_factory=TransformFrameInputs
    )
    pan: PanAnim = field(default_factory=PanAnim)
    link_dimming: float = 1.0
    overlay: OverlayState = field(default_factory=OverlayState)
    hotbox: HotboxRecord = field(default_factory=HotboxRecord)
    temporary_link: TemporaryLinkRecord | None = None
    draw_links: bool = True
    dangling_hover: int = -1
    link_colors: tuple = ((1.0, 1.0, 0.0, 1.0), (1.0, 1.0, 0.3, 1.0),
                          (0.31, 0.55, 0.86, 1.0), (0.78, 0.24, 0.24, 1.0),
                          (0.31, 0.78, 0.47, 1.0))
    value_cells: tuple = ()
    # The canvas passes' display toggles and inputs (plan stage 6).
    draw_nodes: bool = True
    draw_text: bool = True
    show_minimap: bool = True
    stickers: tuple = ()
    port_highlights: PortHighlightRecord = field(
        default_factory=PortHighlightRecord
    )

    def __post_init__(self):
        object.__setattr__(
            self, "selected_nodes", tuple(_str(n) for n in self.selected_nodes)
        )
        object.__setattr__(self, "stickers", tuple(self.stickers))
        object.__setattr__(
            self, "selected_links", tuple(self.selected_links)
        )
        object.__setattr__(self, "value_cells", tuple(self.value_cells))


@dataclass(frozen=True, slots=True)
class Hit:
    """One pick result, in screen space and in the frame's world space."""

    kind: str = ""
    node_id: str = ""
    pin: str = ""
    is_output: bool = False
    link_index: int = -1
    link_id: LinkId | None = None
    component: int = 0
    detail: str = ""
    screen: tuple = (0.0, 0.0)
    world: tuple = (0.0, 0.0)
    revision: int = -1
    identity_generation: int = -1

    def __post_init__(self):
        object.__setattr__(self, "screen", _pair(self.screen))
        object.__setattr__(self, "world", _pair(self.world))


def advance_pan(pan, dt):
    """One exponential ease-out step toward the pan target.

    Mirrors the native animator's ease plus the view's snap rule: within
    half a world unit the pan lands exactly and stops animating.
    """
    if not pan.animating:
        return (pan.current_x, pan.current_y, False)
    try:
        rate = 1.0 - math.exp(-float(pan.speed) * max(float(dt), 0.0))
    except Exception:
        rate = 1.0
    x = pan.current_x + (pan.target_x - pan.current_x) * rate
    y = pan.current_y + (pan.target_y - pan.current_y) * rate
    if (
        abs(x - pan.target_x) < _PAN_SNAP_WORLD
        and abs(y - pan.target_y) < _PAN_SNAP_WORLD
    ):
        return (pan.target_x, pan.target_y, False)
    return (x, y, True)


def link_id_from_key(key):
    """A :class:`LinkId` from a selection/model-layer key, duck-typed."""
    fields = _key_tuple(key)
    return LinkId(
        kind=fields[0],
        owner_property=fields[1],
        source_id=fields[2],
        source_pin=fields[3],
        target_id=fields[4],
        target_pin=fields[5],
        dangling_id=fields[6],
    )
