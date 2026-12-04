#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Graph state, deltas and change subscription: the model owns the graph.

``GraphModelState`` wraps one live ``NodeGraph`` and its ``SpatialIndex``
and is the only writer later layers use: every mutation enters through
``apply(delta)``, which validates references and the base revision before
touching anything, journals the touched entries, refreshes the native
mirrors, the connection cache and the spatial index together at the outer
commit, and publishes exactly one immutable ``ChangeSet`` to ``subscribe``
callbacks. A failed apply rolls the collections back, leaves both
revisions untouched, and publishes nothing; an empty delta is a no-op
with no publication and no revision bump. The state keeps no second
writable nodes/links lookup: it mutates the wrapped collections in place
and the journal exists only for the open transaction.

Revisions: ``revision`` advances on every committed non-empty delta;
``topology_revision`` advances only for membership, replacement, or link
endpoint-identity changes (insert / remove / move / replace, never a
plain update). Applies nest: inside ``transaction()`` (or an outer
``apply``) inner deltas accumulate into the outer commit, which publishes
once. An error anywhere in a transaction aborts the whole transaction.
``Replace`` retires the state -- old subscribers get the final replace
record, then are disconnected -- and the replacement graph gets a fresh
state; a subscription installed on the replaced graph sees the new graph
only. The state is confined to the thread that created it.

The read side is ``document``: a ``GraphDocument`` of plain records
(``document.py``) for the state's current revision.

Link identity is ``LinkKey`` from ``keys.py``, derived here with
``link_key_for``: canonical endpoint ids/pins plus the property identity
(``propertyName``, "" for plain attribute links) and, for unresolved ends,
the explicit dangling id. Selection, intents and editing use the same
class; nothing redefines it.

``MoveNodes`` re-keys simultaneously (namespace-move chains stay correct)
and carries incident link endpoints with the nodes; ``RemoveNode``
cascades to incident links. Both differ from the legacy deferred paths,
which left links stale until the next USD re-derive, only in the
transient between the mutation and that re-derive: the committed state
agrees everywhere (collections, per-node link lists, native adjacency,
spatial index) immediately.

Moved from ``graphview/model.py`` (plan stage 3); that module re-exports
these names from ``UsdNoodles.model``.
"""

import threading
from contextlib import contextmanager
from dataclasses import dataclass

from pxr import Sdf

from . import native_core
from .document import document_from_graph
from .geometry import LINK_BOUNDS_MARGIN, link_curve_bounds, node_bounds
from .keys import LinkKey, link_key_for

_MISSING = object()


class GraphDeltaError(ValueError):
    """A delta was rejected and nothing was mutated.

    Covers unknown op types, base-revision mismatches, dangling
    references (unknown node, occupied target, unmatched link key),
    malformed replace requests, and use of a retired state or an
    aborted transaction.
    """


@dataclass(frozen=True, slots=True)
class InsertNode:
    """Add ``node`` under ``node_id``. Topology."""

    node_id: str
    node: object


@dataclass(frozen=True, slots=True)
class RemoveNode:
    """Drop ``node_id`` and its incident links. Topology."""

    node_id: str


@dataclass(frozen=True, slots=True)
class MoveNodes:
    """Re-key ``pairs`` (``(old_id, new_id)``) simultaneously. Topology.

    Simultaneous, so namespace-move chains (a->b while b->c) and the
    draw order both survive; incident link endpoints move with the
    nodes. A bulk op because sequential single re-keys cannot express
    either property.
    """

    pairs: tuple

    def __post_init__(self):
        object.__setattr__(self, "pairs", tuple(self.pairs))


@dataclass(frozen=True, slots=True)
class InsertLink:
    """Append ``link``; both endpoint nodes must exist. Topology."""

    link: object


@dataclass(frozen=True, slots=True)
class RemoveLink:
    """Drop the first link matching ``link_key``. Topology.

    ``source_property`` / ``target_property`` refine the match when
    several links share the key's endpoints; empty matches anything.
    """

    link_key: LinkKey
    source_property: str = ""
    target_property: str = ""


@dataclass(frozen=True, slots=True)
class UpdateNode:
    """The caller mutated ``node_id`` in place; refresh and report it."""

    node_id: str


@dataclass(frozen=True, slots=True)
class UpdateLink:
    """The caller mutated the matching link in place; refresh it."""

    link_key: LinkKey
    source_property: str = ""
    target_property: str = ""


@dataclass(frozen=True, slots=True)
class Replace:
    """Swap the wrapped graph; retires the state. Topology.

    Must be the only op of its delta and cannot join an open
    transaction. ``spatial_index=None`` keeps the current index, which
    is what a stage reload does (the view owns one index for life).
    """

    node_graph: object
    spatial_index: object = None


_DELTA_OPS = (
    InsertNode,
    RemoveNode,
    MoveNodes,
    InsertLink,
    RemoveLink,
    UpdateNode,
    UpdateLink,
    Replace,
)


@dataclass(frozen=True, slots=True)
class GraphDelta:
    """One ordered batch of ops, optionally guarded by a base revision."""

    ops: tuple = ()
    base_revision: object = None

    def __post_init__(self):
        object.__setattr__(self, "ops", tuple(self.ops))


@dataclass(frozen=True, slots=True)
class ChangeSet:
    """The immutable publication of one outer commit."""

    revision: int
    topology_revision: int
    changed_nodes: tuple = ()
    removed_nodes: tuple = ()
    changed_links: tuple = ()
    removed_links: tuple = ()
    remaps: tuple = ()

    def __post_init__(self):
        object.__setattr__(self, "changed_nodes", tuple(self.changed_nodes))
        object.__setattr__(self, "removed_nodes", tuple(self.removed_nodes))
        object.__setattr__(self, "changed_links", tuple(self.changed_links))
        object.__setattr__(self, "removed_links", tuple(self.removed_links))
        object.__setattr__(self, "remaps", tuple(self.remaps))


def _resolves_graph_pair(node_graph, spatial_index):
    """Whether the pair is a real graph worth wrapping in a state.

    The spatial index must be the real native object, not merely
    method-shaped: stub views pair real graphs with mock indexes and
    keep the direct mutation path.
    """
    try:
        nodes = getattr(node_graph, "nodes", None)
        links = getattr(node_graph, "links", None)
        if not isinstance(nodes, dict) or not isinstance(links, list):
            return False
        spatial_type = native_core.SpatialIndex
        return spatial_type is not None and isinstance(spatial_index, spatial_type)
    except Exception:
        return False


def _node_bounds(node):
    return node_bounds(node)


def _link_bounds(link):
    return link_curve_bounds(link, margin=LINK_BOUNDS_MARGIN)


class GraphModelState:
    """The transaction boundary over one node graph and spatial index.

    Wraps the existing ``NodeGraph`` collections (``nodes`` / ``links``),
    the native adjacency, and the ``SpatialIndex``; every mutation flows
    through :meth:`apply` so the four agree at each outer commit. There
    is no second writable lookup: ops mutate the wrapped collections in
    place and the journal lives only for the open transaction.
    """

    def __init__(self, node_graph, spatial_index):
        if not _resolves_graph_pair(node_graph, spatial_index):
            raise TypeError(
                "GraphModelState needs a graph with dict nodes / list "
                "links and a spatial index; got %r / %r"
                % (type(node_graph).__name__, type(spatial_index).__name__)
            )
        self._graph = node_graph
        self._spatial = spatial_index
        self._owner_thread = threading.get_ident()
        self._revision = 0
        self._topology_revision = 0
        self._subscribers = []
        self._depth = 0
        self._journal = []
        self._aborted = False
        self._acc_changed_nodes = []
        self._acc_removed_nodes = []
        self._acc_changed_links = []
        self._acc_removed_links = []
        self._acc_remaps = []
        self._acc_topology = False
        self._retired = False
        self._document = None

    @staticmethod
    def can_wrap(node_graph, spatial_index):
        """Whether the pair is a real graph a state can wrap.

        The graph needs dict ``nodes`` and list ``links``, and the spatial
        index must be the real native object, not merely method-shaped:
        stub views pair real graphs with mock indexes and keep the direct
        mutation path.
        """
        return _resolves_graph_pair(node_graph, spatial_index)

    @property
    def graph(self):
        return self._graph

    @property
    def document(self):
        """The read side: a ``GraphDocument`` of plain records.

        Built from the wrapped collections the first time it is asked for
        at a revision and kept until the next commit, so readers at one
        revision share one snapshot and the records never alias a live
        node or link. An open transaction is read uncached. Its
        ``subscribe`` is this state's.
        """
        self._check_thread()
        cached = self._document
        if (
            self._depth == 0
            and cached is not None
            and cached.revision == self._revision
        ):
            return cached
        document = document_from_graph(
            self._graph,
            revision=self._revision,
            topology_revision=self._topology_revision,
            subscribe=self.subscribe,
        )
        if self._depth == 0:
            self._document = document
        return document

    @property
    def spatial_index(self):
        return self._spatial

    @property
    def revision(self):
        return self._revision

    @property
    def topology_revision(self):
        return self._topology_revision

    @property
    def retired(self):
        return self._retired

    def _check_thread(self):
        if threading.get_ident() != self._owner_thread:
            raise RuntimeError(
                "GraphModelState is confined to its owner thread"
            )

    def subscribe(self, callback):
        """Run ``callback(change_set)`` after each outer commit.

        Returns an idempotent ``unsubscribe`` callable. Delivery order
        is subscription order; every subscriber runs even when an
        earlier one raises, and the first exception then propagates
        (the commit itself is not rolled back).
        """
        self._check_thread()
        if self._retired:
            raise GraphDeltaError("subscribe on a retired GraphModelState")
        if not callable(callback):
            raise TypeError("subscribe needs a callable")
        self._subscribers.append(callback)

        def unsubscribe():
            try:
                self._subscribers.remove(callback)
            except ValueError:
                pass

        return unsubscribe

    @contextmanager
    def transaction(self):
        """Batch applies into one outer commit with one publication.

        Inner ``apply`` calls accumulate; an error anywhere aborts the
        whole transaction (collections roll back, revisions untouched,
        nothing published), even when the body catches the error.
        """
        self._check_thread()
        if self._retired:
            raise GraphDeltaError("transaction on a retired GraphModelState")
        if self._depth == 0:
            self._begin_txn()
        self._depth += 1
        try:
            yield self
        except Exception:
            self._rollback()
            self._reset_txn()
            raise
        if self._aborted:
            self._rollback()
            self._reset_txn()
            return
        self._depth -= 1
        if self._depth == 0:
            self._commit()

    def apply(self, delta):
        """Validate and run ``delta``; the outer commit publishes once.

        Returns the :class:`ChangeSet` at the outer commit, ``None``
        for a nested call (it joins the outer commit), and an empty
        un-published record for an empty delta. Raises
        :class:`GraphDeltaError` (after rolling back) for a bad base
        revision, a dangling reference, or any other rejection.
        """
        self._check_thread()
        if self._retired:
            raise GraphDeltaError("apply on a retired GraphModelState")
        if self._aborted:
            raise GraphDeltaError(
                "the open transaction already failed; it rolls back on exit"
            )
        if not isinstance(delta, GraphDelta):
            raise TypeError(
                "apply needs a GraphDelta, got %r"
                % type(delta).__name__
            )
        if (
            delta.base_revision is not None
            and delta.base_revision != self._revision
        ):
            raise GraphDeltaError(
                "delta base revision %r does not match %r"
                % (delta.base_revision, self._revision)
            )
        for op in delta.ops:
            if not isinstance(op, _DELTA_OPS):
                raise GraphDeltaError(
                    "unknown delta op %r" % type(op).__name__
                )
        replaces = [op for op in delta.ops if isinstance(op, Replace)]
        if replaces:
            if len(delta.ops) != 1:
                raise GraphDeltaError(
                    "Replace must be the only op of its delta"
                )
            if self._depth != 0:
                raise GraphDeltaError(
                    "Replace cannot join an open transaction"
                )
            return self.replace(
                replaces[0].node_graph, replaces[0].spatial_index
            )
        if not delta.ops:
            return ChangeSet(self._revision, self._topology_revision)
        implicit = self._depth == 0
        if implicit:
            self._begin_txn()
        self._depth += 1
        try:
            for op in delta.ops:
                self._apply_op(op)
        except Exception:
            if implicit:
                self._rollback()
                self._reset_txn()
            else:
                self._aborted = True
            raise
        self._depth -= 1
        if implicit:
            return self._commit()
        return None

    def replace(self, node_graph, spatial_index=None):
        """Publish the swap to ``node_graph`` and retire this state.

        Old subscribers receive the one replace record (old ids
        removed, new ids changed), then are disconnected; the new
        graph gets a fresh state with its own subscriptions. Returns
        the replace :class:`ChangeSet`. A replace onto the identical
        pair is a no-op: no publication, no retirement.
        """
        self._check_thread()
        if self._retired:
            raise GraphDeltaError("replace on a retired GraphModelState")
        if self._depth != 0:
            raise GraphDeltaError(
                "replace cannot join an open transaction"
            )
        spatial = self._spatial if spatial_index is None else spatial_index
        if node_graph is self._graph and spatial is self._spatial:
            return ChangeSet(self._revision, self._topology_revision)
        if not _resolves_graph_pair(node_graph, spatial):
            raise GraphDeltaError(
                "the replacement graph does not resolve to wrappable "
                "collections"
            )
        removed_nodes = tuple(self._graph.nodes.keys())
        removed_links = tuple(
            link_key_for(link) for link in self._graph.links
        )
        changed_nodes = tuple(node_graph.nodes.keys())
        changed_links = tuple(
            link_key_for(link) for link in node_graph.links
        )
        self._revision += 1
        self._topology_revision += 1
        changeset = ChangeSet(
            revision=self._revision,
            topology_revision=self._topology_revision,
            changed_nodes=changed_nodes,
            removed_nodes=removed_nodes,
            changed_links=changed_links,
            removed_links=removed_links,
        )
        snapshot = list(self._subscribers)
        self._retire()
        self._publish_to(changeset, snapshot)
        return changeset

    def _retire(self):
        self._subscribers = []
        self._retired = True

    def _publish_to(self, changeset, subscribers):
        failure = None
        for callback in subscribers:
            try:
                callback(changeset)
            except Exception as error:
                if failure is None:
                    failure = error
        if failure is not None:
            raise failure

    def _begin_txn(self):
        self._journal = []
        self._aborted = False
        self._acc_changed_nodes = []
        self._acc_removed_nodes = []
        self._acc_changed_links = []
        self._acc_removed_links = []
        self._acc_remaps = []
        self._acc_topology = False

    def _reset_txn(self):
        self._depth = 0
        self._begin_txn()

    def _commit(self):
        if (
            not self._journal
            and not self._acc_changed_nodes
            and not self._acc_removed_nodes
            and not self._acc_changed_links
            and not self._acc_removed_links
            and not self._acc_remaps
        ):
            self._reset_txn()
            return ChangeSet(self._revision, self._topology_revision)
        try:
            self._refresh_derived()
        except Exception:
            self._rollback()
            self._reset_txn()
            raise
        self._revision += 1
        if self._acc_topology:
            self._topology_revision += 1
        changeset = ChangeSet(
            revision=self._revision,
            topology_revision=self._topology_revision,
            changed_nodes=tuple(self._acc_changed_nodes),
            removed_nodes=tuple(self._acc_removed_nodes),
            changed_links=tuple(self._acc_changed_links),
            removed_links=tuple(self._acc_removed_links),
            remaps=tuple(self._acc_remaps),
        )
        subscribers = list(self._subscribers)
        self._reset_txn()
        self._publish_to(changeset, subscribers)
        return changeset

    def _refresh_derived(self):
        graph = self._graph
        spatial = self._spatial
        spatial.clear()
        for node_id, node in graph.nodes.items():
            spatial.insertNode(node_id, _node_bounds(node))
        for index, link in enumerate(graph.links):
            spatial.insertLink(index, _link_bounds(link))
        sync_nodes = getattr(graph, "syncNodesFromModels", None)
        if callable(sync_nodes):
            sync_nodes(graph.nodes)
        sync_links = getattr(graph, "syncLinksFromModels", None)
        if callable(sync_links):
            sync_links(graph.links)
        build_cache = getattr(graph, "buildConnectionCache", None)
        if callable(build_cache):
            build_cache()

    def _apply_op(self, op):
        if isinstance(op, InsertNode):
            self._op_insert_node(op)
        elif isinstance(op, RemoveNode):
            self._op_remove_node(op)
        elif isinstance(op, MoveNodes):
            self._op_move_nodes(op)
        elif isinstance(op, InsertLink):
            self._op_insert_link(op)
        elif isinstance(op, RemoveLink):
            self._op_remove_link(op)
        elif isinstance(op, UpdateNode):
            self._op_update_node(op)
        elif isinstance(op, UpdateLink):
            self._op_update_link(op)
        else:
            raise GraphDeltaError(
                "unknown delta op %r" % type(op).__name__
            )

    def _op_insert_node(self, op):
        nodes = self._graph.nodes
        if op.node_id in nodes:
            raise GraphDeltaError(
                "insert: node %r is already in the graph" % op.node_id
            )
        if op.node is None:
            raise GraphDeltaError("insert: node is None")
        nodes[op.node_id] = op.node
        self._journal.append(("remove_node", op.node_id))
        self._acc_changed_nodes.append(op.node_id)
        self._acc_topology = True

    def _op_remove_node(self, op):
        nodes = self._graph.nodes
        links = self._graph.links
        node_id = op.node_id
        if node_id not in nodes:
            raise GraphDeltaError(
                "remove: unknown node %r" % node_id
            )
        order = list(nodes.keys()).index(node_id)
        node = nodes.pop(node_id)
        incident = [
            (index, link)
            for index, link in enumerate(links)
            if link.sourceNodeId == node_id
            or link.targetNodeId == node_id
        ]
        detached = []
        for index, link in reversed(incident):
            links.pop(index)
            for end_id in (link.sourceNodeId, link.targetNodeId):
                endpoint = nodes.get(end_id)
                if endpoint is None:
                    continue
                for side in ("inputLinks", "outputLinks"):
                    owned = getattr(endpoint, side, None)
                    if owned is None:
                        continue
                    for owned_index, owned_link in enumerate(owned):
                        if owned_link is link:
                            owned.pop(owned_index)
                            detached.append(
                                (end_id, side, owned_index, link)
                            )
                            break
        self._journal.append(
            ("restore_node", node_id, order, node, incident, detached)
        )
        self._acc_removed_nodes.append(node_id)
        self._acc_removed_links.extend(
            link_key_for(link) for _, link in incident
        )
        self._acc_topology = True

    def _op_move_nodes(self, op):
        pairs = tuple(op.pairs)
        if not pairs:
            raise GraphDeltaError("move: no pairs")
        nodes = self._graph.nodes
        olds = [old for old, _ in pairs]
        news = [new for _, new in pairs]
        for old, new in pairs:
            if old not in nodes:
                raise GraphDeltaError("move: unknown node %r" % old)
            if old == new:
                raise GraphDeltaError("move: identity pair %r" % old)
        if len(set(news)) != len(news):
            raise GraphDeltaError("move: duplicate target id")
        clobbered = sorted(set(news) - set(olds) & set(nodes))
        if clobbered:
            raise GraphDeltaError(
                "move: target already in use: %s" % ", ".join(clobbered)
            )
        forward = dict(pairs)
        get_stage = getattr(self._graph, "getStage", None)
        stage = get_stage() if callable(get_stage) else None
        node_olds = []
        for old, new in pairs:
            node = nodes[old]
            prim_backed = "#" not in new
            if prim_backed:
                node_olds.append(
                    (
                        node,
                        old,
                        True,
                        node._primPath,
                        node._prim,
                        node.name,
                    )
                )
                node.id = new
                node._primPath = Sdf.Path(new)
                if stage is not None:
                    node._prim = stage.GetPrimAtPath(new)
                node.name = Sdf.Path(new).name
            else:
                node_olds.append((node, old, False, None, None, None))
                node.id = new
        link_olds = []
        for link in self._graph.links:
            old_src = link.sourceNodeId
            old_tgt = link.targetNodeId
            new_src = forward.get(old_src, old_src)
            new_tgt = forward.get(old_tgt, old_tgt)
            if new_src == old_src and new_tgt == old_tgt:
                continue
            old_data_src = getattr(link, "data_sourceNodeId", _MISSING)
            old_data_tgt = getattr(link, "data_targetNodeId", _MISSING)
            old_owner = getattr(link, "propertyOwnerNodeId", _MISSING)
            link_olds.append(
                (link, old_src, old_tgt, old_data_src, old_data_tgt,
                 old_owner)
            )
            if (
                old_data_src is not _MISSING
                and old_data_src == old_src
                and new_src != old_src
            ):
                link.data_sourceNodeId = new_src
            if (
                old_data_tgt is not _MISSING
                and old_data_tgt == old_tgt
                and new_tgt != old_tgt
            ):
                link.data_targetNodeId = new_tgt
            if old_owner is not _MISSING and old_owner in forward:
                link.propertyOwnerNodeId = forward[old_owner]
            link.sourceNodeId = new_src
            link.targetNodeId = new_tgt
        old_dict = nodes
        self._graph.nodes = {
            forward.get(node_id, node_id): node
            for node_id, node in nodes.items()
        }
        self._journal.append(
            ("unmove_nodes", pairs, node_olds, link_olds, old_dict)
        )
        self._acc_remaps.extend(pairs)
        self._acc_changed_nodes.extend(news)
        self._acc_topology = True

    def _op_insert_link(self, op):
        link = op.link
        if link is None:
            raise GraphDeltaError("insert_link: link is None")
        for attr in (
            "sourceNodeId",
            "sourcePort",
            "targetNodeId",
            "targetPort",
        ):
            if not hasattr(link, attr):
                raise GraphDeltaError(
                    "insert_link: link lacks %r" % attr
                )
        nodes = self._graph.nodes
        if link.sourceNodeId not in nodes:
            raise GraphDeltaError(
                "insert_link: unknown source %r" % link.sourceNodeId
            )
        if link.targetNodeId not in nodes:
            raise GraphDeltaError(
                "insert_link: unknown target %r" % link.targetNodeId
            )
        self._graph.links.append(link)
        nodes[link.sourceNodeId].outputLinks.append(link)
        nodes[link.targetNodeId].inputLinks.append(link)
        self._journal.append(
            (
                "remove_inserted_link",
                link,
                link.sourceNodeId,
                link.targetNodeId,
            )
        )
        self._acc_changed_links.append(link_key_for(link))
        self._acc_topology = True

    def _find_link(self, key, source_property, target_property):
        for index, link in enumerate(self._graph.links):
            if link_key_for(link) != key:
                continue
            if source_property and str(
                getattr(link, "sourcePropertyName", "") or ""
            ) != source_property:
                continue
            if target_property and str(
                getattr(link, "targetPropertyName", "") or ""
            ) != target_property:
                continue
            return index, link
        return None, None

    def _op_remove_link(self, op):
        index, link = self._find_link(
            op.link_key, op.source_property, op.target_property
        )
        if link is None:
            raise GraphDeltaError(
                "remove_link: no link matches %r" % (op.link_key,)
            )
        nodes = self._graph.nodes
        self._graph.links.pop(index)
        detached = []
        for end_id, side in (
            (link.sourceNodeId, "outputLinks"),
            (link.targetNodeId, "inputLinks"),
        ):
            endpoint = nodes.get(end_id)
            if endpoint is None:
                continue
            owned = getattr(endpoint, side, None)
            if owned is None:
                continue
            for owned_index, owned_link in enumerate(owned):
                if owned_link is link:
                    owned.pop(owned_index)
                    detached.append((end_id, side, owned_index, link))
                    break
        self._journal.append(("restore_link", index, link, detached))
        self._acc_removed_links.append(op.link_key)
        self._acc_topology = True

    def _op_update_node(self, op):
        if op.node_id not in self._graph.nodes:
            raise GraphDeltaError(
                "update: unknown node %r" % op.node_id
            )
        self._acc_changed_nodes.append(op.node_id)

    def _op_update_link(self, op):
        _, link = self._find_link(
            op.link_key, op.source_property, op.target_property
        )
        if link is None:
            raise GraphDeltaError(
                "update_link: no link matches %r" % (op.link_key,)
            )
        self._acc_changed_links.append(op.link_key)

    def _rollback(self):
        for entry in reversed(self._journal):
            tag = entry[0]
            if tag == "remove_node":
                self._graph.nodes.pop(entry[1], None)
            elif tag == "restore_node":
                self._rollback_restore_node(entry)
            elif tag == "unmove_nodes":
                self._rollback_unmove_nodes(entry)
            elif tag == "remove_inserted_link":
                self._rollback_remove_inserted_link(entry)
            elif tag == "restore_link":
                self._rollback_restore_link(entry)

    def _rollback_restore_node(self, entry):
        _, node_id, order, node, incident, detached = entry
        nodes = self._graph.nodes
        items = list(nodes.items())
        items.insert(min(order, len(items)), (node_id, node))
        nodes.clear()
        nodes.update(items)
        links = self._graph.links
        for index, link in incident:
            links.insert(min(index, len(links)), link)
        for end_id, side, owned_index, link in reversed(detached):
            owned = getattr(nodes[end_id], side)
            owned.insert(min(owned_index, len(owned)), link)

    def _rollback_unmove_nodes(self, entry):
        _, _, node_olds, link_olds, old_dict = entry
        self._graph.nodes = old_dict
        for node, old_id, prim_backed, old_path, old_prim, old_name in (
            node_olds
        ):
            node.id = old_id
            if prim_backed:
                node._primPath = old_path
                node._prim = old_prim
                node.name = old_name
        for record in link_olds:
            (
                link,
                old_src,
                old_tgt,
                old_data_src,
                old_data_tgt,
                old_owner,
            ) = record
            link.sourceNodeId = old_src
            link.targetNodeId = old_tgt
            if old_data_src is not _MISSING:
                link.data_sourceNodeId = old_data_src
            if old_data_tgt is not _MISSING:
                link.data_targetNodeId = old_data_tgt
            if old_owner is not _MISSING:
                link.propertyOwnerNodeId = old_owner

    def _rollback_remove_inserted_link(self, entry):
        _, link, src_id, tgt_id = entry
        links = self._graph.links
        for index, candidate in enumerate(links):
            if candidate is link:
                links.pop(index)
                break
        nodes = self._graph.nodes
        for end_id, side in (
            (src_id, "outputLinks"),
            (tgt_id, "inputLinks"),
        ):
            owned = getattr(nodes[end_id], side)
            for index, candidate in enumerate(owned):
                if candidate is link:
                    owned.pop(index)
                    break

    def _rollback_restore_link(self, entry):
        _, index, link, detached = entry
        links = self._graph.links
        links.insert(min(index, len(links)), link)
        nodes = self._graph.nodes
        for end_id, side, owned_index, owned_link in reversed(detached):
            owned = getattr(nodes[end_id], side)
            owned.insert(min(owned_index, len(owned)), owned_link)

