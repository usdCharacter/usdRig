#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Intents: the payloads every graph command travels as, and their dispatch.

An intent names a change in path strings and detached values; the handler
registered for its exact type resolves live state when it runs. The
``Editor`` (``editor.py``) handles the intents that author USD; the view
registers the rest (selection, marquee, viewport, drag gestures) on the
same ``CommandRegistry``. Imported as ``UsdNoodles.model.intents``.
"""

from dataclasses import dataclass, field
from typing import Literal

from ..keys import LinkKey


# Payloads carry path strings and detached values. Handlers resolve live state.
@dataclass(frozen=True)
class Select:
    mode: Literal["replace", "union", "toggle"]
    node_ids: tuple[str, ...] = ()
    link_keys: tuple[LinkKey, ...] = ()


@dataclass(frozen=True)
class SelectAll:
    pass


@dataclass(frozen=True)
class ClearSelection:
    pass


@dataclass(frozen=True)
class BeginMarquee:
    origin: tuple[float, float]
    mode: Literal["replace", "union"]


@dataclass(frozen=True)
class UpdateMarquee:
    current: tuple[float, float]


@dataclass(frozen=True)
class FinishMarquee:
    pass


@dataclass(frozen=True)
class Navigate:
    direction: Literal["backward", "forward"]


@dataclass(frozen=True)
class Pan:
    dx: float
    dy: float


@dataclass(frozen=True)
class Zoom:
    focus: tuple[float, float]
    zoom: float


@dataclass(frozen=True)
class BeginNodeDrag:
    node_id: str
    toggle: bool


@dataclass(frozen=True)
class UpdateNodeDrag:
    dx: float
    dy: float


@dataclass(frozen=True)
class FinishNodeDrag:
    pass


@dataclass(frozen=True)
class AutoLayout:
    pass


@dataclass(frozen=True)
class SaveStage:
    pass


@dataclass(frozen=True)
class Undo:
    pass


@dataclass(frozen=True)
class Redo:
    pass


@dataclass(frozen=True)
class Create:
    parent: str
    type: str
    position: tuple[float, float]


@dataclass(frozen=True)
class NodeAttribute:
    """One attribute a new node prim carries: name, Sdf value type, default."""

    name: str
    type_name: str
    value: object


@dataclass(frozen=True)
class NodeSpec:
    """The prim a node library's hotbox entry creates; the ``Create`` handler
    authors it.

    A ``def`` of *type_name*, named *base_name* plus the next free number
    under the parent, with *attributes* and its position. *api_schemas*
    are prepended at the new spec when neither *defined_schemas* (the ones
    the type's definition already applies) nor the spec carries them.
    *created* is the status reported (``{path}`` is the new prim) and
    *failure* the warning prefix when authoring raises.
    """

    type_name: str
    base_name: str
    attributes: tuple[NodeAttribute, ...] = ()
    api_schemas: tuple[str, ...] = ()
    defined_schemas: tuple[str, ...] = ()
    created: str = "Created {path}"
    failure: str = "Error creating node"


@dataclass(frozen=True)
class Activate:
    paths: tuple[str, ...]
    state: bool


@dataclass(frozen=True)
class RemoveVisual:
    node_ids: tuple[str, ...]
    link_keys: tuple[LinkKey, ...] = ()


@dataclass(frozen=True)
class DeleteSelection:
    pass


@dataclass(frozen=True)
class Rename:
    parent: str
    old: str
    new: str


# What a ``Rename`` answers, as ``(status, new path or None, message)``.
RENAMED = "renamed"
UNCHANGED = "unchanged"  # the new name equals the old one; nothing authored
INVALID_NAME = "invalidName"
NAME_TAKEN = "nameTaken"
REFUSED = "refused"  # USD declined; the message is its own whyNot


@dataclass(frozen=True)
class SetValue:
    property: str
    components: tuple[float | int | bool | str, ...]
    mode: Literal["auto", "default", "animation"]
    time: float | None = None
    value: float | int | bool | str | None = None


@dataclass(frozen=True)
class Schema:
    path: str | tuple[str, ...]
    api: str
    action: Literal["apply", "remove"]


@dataclass(frozen=True)
class LinkEndpoints:
    source_id: str
    source_port: str
    target_id: str
    target_port: str
    source_property_name: str = ""
    target_property_name: str = ""
    owner_property: str = ""
    relationship: bool = False


@dataclass(frozen=True)
class Connect:
    endpoints: LinkEndpoints


@dataclass(frozen=True)
class Disconnect:
    endpoints: LinkEndpoints
    description: str = "Delete Connection"
    prior_order: tuple[LinkKey, ...] = ()


@dataclass(frozen=True)
class Replace:
    old: LinkEndpoints
    new: LinkEndpoints


@dataclass(frozen=True)
class Reconnect:
    old: LinkEndpoints
    new: LinkEndpoints
    additional_old: tuple[LinkEndpoints, ...] = ()
    prior_order: tuple[LinkKey, ...] = ()


# Graph space is this many times the UsdUI space a backdrop is authored in.
BACKDROP_POSITION_SCALE = 1000.0


@dataclass(frozen=True)
class EditSticker:
    """Author a backdrop's label, position or size; ``None`` leaves a field.

    Position and size are graph-space values; the handler scales them to
    the UsdUI attribute space.
    """
    path: str
    name: str | None = None
    position: tuple[float, float] | None = None
    size: tuple[float, float] | None = None


@dataclass(frozen=True)
class LinkRemoval:
    """One link a ``Delete`` removes.

    ``layer`` names the layer that authored the link when its endpoints
    carry no owner property (older records); ``record`` is the six-field
    link record the graph drops once the opinion is gone.
    """
    endpoints: LinkEndpoints
    layer: str = ""
    record: tuple[str, ...] = ()


@dataclass(frozen=True)
class Delete:
    """Deactivate prims and remove links as one undoable step."""
    paths: tuple[str, ...]
    links: tuple[LinkRemoval, ...] = ()


@dataclass(frozen=True)
class SetPositions:
    """Author graph-space node positions at the edit target as one step.

    ``start`` overrides the displayed position a node returns to on undo
    (a drag starts from where the node was picked up). An empty
    ``description`` authors without a history entry. ``warn`` reports a
    non-persistent edit target once per authored node, as a drag does.
    """
    positions: tuple[tuple[str, tuple[float, float]], ...]
    description: str = "Move Nodes"
    start: tuple[tuple[str, tuple[float, float]], ...] = ()
    warn: bool = False


@dataclass(frozen=True)
class SetExpansion:
    """Author a node's ``ui:nodegraph:node:expansionState``, unrecorded.

    Folding a title is a UI gesture: the handler never raises, so a stage
    that refuses the edit costs the persisted state, never the click.
    """

    path: str
    collapsed: bool


@dataclass(frozen=True)
class SavePositions:
    """Author node positions into the layer about to be saved, unrecorded.

    Positions live in the session layer during interactive edits; a save
    flushes ``(prim path, graph-space position)`` pairs into *layer* (an
    identifier) so they survive a reload. A failed write restores the
    layer and raises.
    """

    layer: str
    positions: tuple[tuple[str, tuple[float, float]], ...]


@dataclass(frozen=True)
class PreviewValue:
    """Author one live value-drag step at the edit target, unrecorded.

    ``preview`` is the handle the previous step answered (None on the
    first); the handler answers ``(ok, reason, preview)``, and a handle
    of ``STALE_PREVIEW`` when the edit target or the previewed opinion
    moved under the drag, so the gesture has to be cancelled. On the first
    step ``started`` receives the new handle before the write, so a cancel
    that lands during the write can restore it.
    """

    property: str
    components: tuple[float | int | bool | str, ...]
    mode: Literal["auto", "default", "animation"]
    time: float | None = None
    preview: object = None
    started: object = field(default=None, compare=False)


# The ``PreviewValue`` answer for a drag whose opinion moved under it.
STALE_PREVIEW = "stale"


@dataclass(frozen=True)
class EndValuePreview:
    """Finish a value drag: commit its preview as one step, or restore it.

    A commit whose value ended where it started restores instead. *watch*
    follows the previewed property across renames (``.path`` and
    ``.replayDeclaration``), so the recorded step replays at its current
    site. Answers True when a step was recorded.
    """

    preview: object
    commit: bool
    watch: object = None


_INTENT_TYPES = frozenset((
    Select, SelectAll, ClearSelection, BeginMarquee, UpdateMarquee,
    FinishMarquee, Navigate, Pan, Zoom, BeginNodeDrag, UpdateNodeDrag,
    FinishNodeDrag, AutoLayout,
    SaveStage, Undo, Redo, Create, Activate, RemoveVisual,
    DeleteSelection,
    Rename, SetValue, Schema, Connect, Disconnect, Replace, Reconnect,
    EditSticker, Delete, SetPositions, SetExpansion, SavePositions,
    PreviewValue, EndValuePreview,
))


class CommandRegistry:
    """Dispatch an exact intent type to one owner-thread handler."""

    def __init__(self):
        self._handlers = {}

    def register(self, intent_type, handler):
        if intent_type not in _INTENT_TYPES:
            raise TypeError(f"Unknown intent type: {intent_type!r}")
        if intent_type in self._handlers:
            raise ValueError(f"Handler already registered for {intent_type.__name__}")
        if not callable(handler):
            raise TypeError("Intent handler must be callable")
        self._handlers[intent_type] = handler

    def dispatch(self, intent):
        handler = self._handlers[type(intent)]
        return handler(intent)
