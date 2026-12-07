#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The graph document: plain records for nodes, pins, links and groups.

A ``GraphDocument`` is the model's read side. Its records are frozen
dataclasses holding builtins, tuples and ``LinkKey`` only -- no USD handle,
no native struct, no Qt type -- so anything above the model can hold one
without reaching back into the graph it was read from.

``GraphModelState.document`` builds one per revision from the live graph
it wraps (``document_from_graph``); writes still go through
``GraphModelState.apply``. The builders read a live node or link
defensively, the way the frame builder does, so stub graphs in tests give
records too.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

from .keys import KIND_RELATIONSHIP, LinkKey, link_key_for


@dataclass(frozen=True, slots=True)
class PinRecord:
    """One pin row of a node.

    ``is_output`` names the side the row sits on. ``is_dual`` marks a row
    whose port is mirrored onto the opposite edge too (every attribute
    row is; relationship rows are single-sided). ``type_name`` is the
    pin's display type ("" when unknown).
    """

    name: str
    is_output: bool = False
    type_name: str = ""
    is_relationship: bool = False
    is_dual: bool = False


@dataclass(frozen=True, slots=True)
class NodeRecord:
    """One node: identity, title, placement and its displayed pins.

    ``node_id`` is the prim path for prim-backed nodes. ``name`` is the
    title, ``node_type`` the implementation type the node colors by and
    ``type_name`` the USD schema type. ``position`` and ``size`` are
    world-space ``(x, y)`` pairs; ``display_color`` is ``(r, g, b)`` or
    None.
    """

    node_id: str
    name: str = ""
    node_type: str = ""
    type_name: str = ""
    position: tuple = (0.0, 0.0)
    size: tuple = (0.0, 0.0)
    input_pins: tuple = ()
    output_pins: tuple = ()
    title_collapsed: bool = False
    icon_path: str = ""
    display_color: tuple | None = None
    z_order: int = 0

    def pin(self, name: str, is_output: bool) -> PinRecord | None:
        """The pin row ``name`` on the given side, or None."""
        for pin in self.output_pins if is_output else self.input_pins:
            if pin.name == name:
                return pin
        return None


@dataclass(frozen=True, slots=True)
class LinkRecord:
    """One link between two node pins (or a dangling one).

    ``key`` is the graph state's ``LinkKey`` for the link, the identity
    ``ChangeSet`` entries use. ``source_property`` / ``target_property``
    are the authored property names when they differ from the drawn pins.
    A dangling link has one unresolved end; ``dangling_direction`` says
    which ("input": the source is missing, "output": the target is).
    """

    key: LinkKey
    source_id: str
    source_pin: str
    target_id: str
    target_pin: str
    source_property: str = ""
    target_property: str = ""
    is_relationship: bool = False
    is_dangling: bool = False
    dangling_direction: str = ""

    def touches(self, node_id: str) -> bool:
        """Whether either end of the link is ``node_id``."""
        return self.source_id == node_id or self.target_id == node_id


@dataclass(frozen=True, slots=True)
class GroupRecord:
    """One group (backdrop) drawn behind nodes.

    ``group_id`` is the backdrop prim's path when it has one, else its
    label. ``color`` is ``(r, g, b, a)``.
    """

    group_id: str
    label: str = ""
    position: tuple = (0.0, 0.0)
    size: tuple = (0.0, 0.0)
    color: tuple = (0.0, 0.0, 0.0, 0.0)


def _no_subscription(fn):
    """``subscribe`` for a document no state publishes to: a no-op."""
    if not callable(fn):
        raise TypeError("subscribe needs a callable")

    def unsubscribe():
        pass

    return unsubscribe


class GraphDocument:
    """An immutable snapshot of the graph at one revision.

    Read with ``node``, ``nodes``, ``links``, ``links_of`` and ``groups``;
    hear later revisions with ``subscribe`` (a ``ChangeSet`` per commit,
    from the graph state that made the document).
    """

    __slots__ = (
        "_revision",
        "_topology_revision",
        "_nodes",
        "_links",
        "_groups",
        "_subscribe",
    )

    def __init__(
        self,
        revision: int = 0,
        nodes=(),
        links=(),
        groups=(),
        *,
        topology_revision: int = 0,
        subscribe: Callable | None = None,
    ):
        by_id = {}
        for record in nodes:
            if record.node_id in by_id:
                raise ValueError(
                    "duplicate node id %r in a graph document" % record.node_id
                )
            by_id[record.node_id] = record
        self._revision = int(revision)
        self._topology_revision = int(topology_revision)
        self._nodes = by_id
        self._links = tuple(links)
        self._groups = tuple(groups)
        self._subscribe = subscribe or _no_subscription

    @property
    def revision(self) -> int:
        return self._revision

    @property
    def topology_revision(self) -> int:
        return self._topology_revision

    def node(self, node_id: str) -> NodeRecord:
        """The record of ``node_id``; ``KeyError`` when it is not in the graph."""
        return self._nodes[node_id]

    def get(self, node_id: str) -> NodeRecord | None:
        """The record of ``node_id``, or None."""
        return self._nodes.get(node_id)

    def node_ids(self) -> tuple:
        """Node ids in graph (draw) order."""
        return tuple(self._nodes)

    def nodes(self) -> tuple:
        """Node records in graph (draw) order."""
        return tuple(self._nodes.values())

    def links(self) -> tuple:
        """Link records in graph order."""
        return self._links

    def links_of(self, node_id: str) -> tuple:
        """The links with an end on ``node_id``, in graph order."""
        return tuple(link for link in self._links if link.touches(node_id))

    def groups(self) -> tuple:
        """Group records in graph order."""
        return self._groups

    def subscribe(self, fn: Callable) -> Callable[[], None]:
        """Run ``fn(change_set)`` after each later commit; returns unsubscribe."""
        return self._subscribe(fn)

    def __contains__(self, node_id) -> bool:
        return node_id in self._nodes

    def __len__(self) -> int:
        return len(self._nodes)

    def __repr__(self) -> str:
        return "GraphDocument(revision=%d, nodes=%d, links=%d, groups=%d)" % (
            self._revision,
            len(self._nodes),
            len(self._links),
            len(self._groups),
        )


# -- building records from a live graph ---------------------------------------


def _str(value) -> str:
    return "" if value is None else str(value)


def _pair(value) -> tuple:
    try:
        return (float(value[0]), float(value[1]))
    except Exception:
        return (0.0, 0.0)


def _names(value) -> tuple:
    try:
        return tuple(_str(name) for name in (value or ()))
    except Exception:
        return ()


def _type_map(value) -> dict:
    if value is None:
        return {}
    try:
        if hasattr(value, "items"):
            return {_str(k): _str(v) for k, v in value.items()}
        return {_str(k): _str(value[k]) for k in list(value)}
    except Exception:
        return {}


def _name_set(value) -> frozenset:
    try:
        return frozenset(_str(name) for name in (value or ()))
    except Exception:
        return frozenset()


def _is_relationship_pin(node, name, is_output, fallback) -> bool:
    check = getattr(node, "is_relationship_pin", None)
    if callable(check):
        try:
            return bool(check(name, is_output))
        except Exception:
            pass
    return name in fallback


def _pins(node, is_output) -> tuple:
    side = "outputPins" if is_output else "inputPins"
    try:
        names = _names(getattr(node, side, ()))
    except Exception:
        names = ()
    types = _type_map(
        getattr(node, "outputPinTypes" if is_output else "inputPinTypes", None)
    )
    relationship = _name_set(
        getattr(
            node,
            "relationshipOutputPins" if is_output else "relationshipInputPins",
            (),
        )
    )
    # Input rows mirror onto the right edge (NodeModel._dual_pin_names),
    # output rows onto the left (_output_dual_pin_names).
    dual = _name_set(
        getattr(
            node, "_output_dual_pin_names" if is_output else "_dual_pin_names", ()
        )
    )
    records = []
    for name in names:
        is_relationship = _is_relationship_pin(node, name, is_output, relationship)
        records.append(
            PinRecord(
                name=name,
                is_output=is_output,
                type_name=types.get(name, ""),
                is_relationship=is_relationship,
                is_dual=name in dual and not is_relationship,
            )
        )
    return tuple(records)


def _display_color(node):
    color = getattr(node, "_display_color", None)
    if color is None:
        return None
    try:
        return (float(color[0]), float(color[1]), float(color[2]))
    except Exception:
        return None


def node_record(node_id, node) -> NodeRecord:
    """Detach one live node into a :class:`NodeRecord` (no reference kept)."""
    collapsed = bool(
        getattr(node, "is_title_collapsed", False)
        or getattr(node, "_title_collapsed", False)
    )
    try:
        z_order = int(getattr(node, "zOrder", 0) or 0)
    except Exception:
        z_order = 0
    return NodeRecord(
        node_id=_str(node_id),
        name=_str(getattr(node, "name", "")),
        node_type=_str(getattr(node, "type", "")),
        type_name=_str(getattr(node, "schemaTypeName", "")),
        position=_pair(getattr(node, "position", (0.0, 0.0))),
        size=_pair(getattr(node, "size", (0.0, 0.0))),
        input_pins=_pins(node, is_output=False),
        output_pins=_pins(node, is_output=True),
        title_collapsed=collapsed,
        icon_path=_str(getattr(node, "titleIconPath", "") or ""),
        display_color=_display_color(node),
        z_order=z_order,
    )


def link_record(link) -> LinkRecord:
    """Detach one live link into a :class:`LinkRecord`."""
    key = link_key_for(link)
    return LinkRecord(
        key=key,
        source_id=key.source_id,
        source_pin=key.source_pin,
        target_id=key.target_id,
        target_pin=key.target_pin,
        source_property=_str(getattr(link, "sourcePropertyName", "") or ""),
        target_property=_str(getattr(link, "targetPropertyName", "") or ""),
        is_relationship=key.kind == KIND_RELATIONSHIP,
        is_dangling=bool(getattr(link, "isDangling", False)),
        dangling_direction=_str(getattr(link, "danglingDirection", "") or ""),
    )


def group_record(group) -> GroupRecord:
    """Detach one live group sticker into a :class:`GroupRecord`."""
    label = _str(getattr(group, "name", "") or "")
    prim = getattr(group, "_prim", None)
    group_id = ""
    if prim is not None:
        try:
            group_id = _str(prim.GetPath())
        except Exception:
            group_id = ""
    color = getattr(group, "color", None)
    try:
        rgba = (float(color[0]), float(color[1]), float(color[2]))
        alpha = getattr(group, "alpha", None)
        rgba += (float(alpha if alpha is not None else color[3]),)
    except Exception:
        rgba = (0.0, 0.0, 0.0, 0.0)
    return GroupRecord(
        group_id=group_id or label,
        label=label,
        position=_pair(getattr(group, "position", (0.0, 0.0))),
        size=_pair(getattr(group, "size", (0.0, 0.0))),
        color=rgba,
    )


def document_from_graph(
    graph,
    revision: int = 0,
    *,
    topology_revision: int = 0,
    subscribe: Callable | None = None,
) -> GraphDocument:
    """A :class:`GraphDocument` of ``graph``'s nodes, links and groups now.

    ``graph`` is anything with a ``nodes`` mapping and a ``links``
    sequence (``NodeGraph``); ``stickers`` are its groups when present.
    """
    nodes = getattr(graph, "nodes", None) or {}
    links = getattr(graph, "links", None) or ()
    groups = getattr(graph, "stickers", None) or ()
    return GraphDocument(
        revision=revision,
        nodes=[node_record(node_id, node) for node_id, node in nodes.items()],
        links=[link_record(link) for link in links],
        groups=[group_record(group) for group in groups],
        topology_revision=topology_revision,
        subscribe=subscribe,
    )
