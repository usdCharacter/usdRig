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

from dataclasses import dataclass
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


_INTENT_TYPES = frozenset((
    Select, SelectAll, ClearSelection, BeginMarquee, UpdateMarquee,
    FinishMarquee, Navigate, Pan, Zoom, BeginNodeDrag, UpdateNodeDrag,
    FinishNodeDrag, AutoLayout,
    SaveStage, Undo, Redo, Create, Activate, RemoveVisual,
    DeleteSelection,
    Rename, SetValue, Schema, Connect, Disconnect, Replace, Reconnect,
    EditSticker, Delete, SetPositions,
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
