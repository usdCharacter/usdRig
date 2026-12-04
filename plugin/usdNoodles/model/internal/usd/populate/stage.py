#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Population: the nodes a whole-stage load shows, as graph deltas.

The scan ``NodeGraphStage.load`` used to run in place, moved here so it
returns ``InsertNode`` ops instead of writing ``graph.nodes``: the stage's
active root children first, then every prim whose schema declares it a
graph node at any depth, with the prims those target (``schemaGraphHints``).

The caller supplies how a node is made (``make_node``: the node factory,
or the loader's Shader fallback) and sized (``size_node``: the C++ layout
producer), so this module imports no node class, renderer or widget. Each
node's links are collected onto its own ``inputLinks``/``outputLinks`` as
before; ``graph.links`` is rebuilt from them later.
"""

from UsdNoodles.pinUtils import collect_links_for_prim
from UsdNoodles.schemaGraphHints import declared_graph_prims

from ... import native_core
from ...state import GraphDelta, InsertNode


def append_collected_links(node, prim):
    """Append ``prim``'s connections and relationship targets to ``node``.

    Each becomes a native ``LinkData`` on the node's ``inputLinks`` or
    ``outputLinks``, carrying the link's property identity.
    """
    link_type = native_core.LinkData
    if link_type is None:
        raise RuntimeError(
            "collecting links needs UsdNoodles.native.core, which is not built"
        )
    for link_data in collect_links_for_prim(prim):
        link = link_type()
        link.sourceNodeId = link_data["sourceNodeId"]
        link.sourcePort = link_data["sourcePinName"]
        link.targetNodeId = link_data["targetNodeId"]
        link.targetPort = link_data["targetPinName"]
        link.is_input_link = bool(link_data["is_input_link"])
        link.propertyOwnerNodeId = str(link_data.get("propertyOwnerNodeId", ""))
        link.propertyName = str(link_data.get("propertyName", ""))
        link.is_relationship_link = bool(link_data.get("is_relationship_link", False))
        link.sourcePropertyName = str(link_data.get("sourcePropertyName", ""))
        link.targetPropertyName = str(link_data.get("targetPropertyName", ""))
        if link.is_input_link:
            node.inputLinks.append(link)
        else:
            node.outputLinks.append(link)


def _insert_for_prim(prim, stage, make_node, size_node, shown):
    """The ``InsertNode`` for ``prim``, or None when it is shown or unhandled.

    ``shown`` holds the node ids already in the graph or planned; the new
    id joins it.
    """
    if str(prim.GetPath()) in shown:
        return None
    node = make_node(prim, stage)
    if not node:
        return None

    # Read every lazily loaded field once, so the node is complete (and
    # its display pins laid out) before it is sized.
    _ = node.name
    _ = node.type
    _ = node.schemaTypeName
    _ = node.position
    _ = node.inputPins
    _ = node.outputPins
    _ = node.inputPinTypes
    _ = node.outputPinTypes

    append_collected_links(node, prim)

    size_node(node)
    shown.add(node.id)
    return InsertNode(node.id, node)


def populate_stage(stage, make_node, size_node, shown=()):
    """The deltas that show ``stage`` whole: ``[root_children, declared]``.

    ``make_node(prim, stage)`` returns a node for a prim it handles and a
    falsy value otherwise; ``size_node(node)`` lays the node out. A prim
    whose path is in ``shown`` (ids already in the graph) is skipped, as
    is a second prim mapping to an id planned earlier. Inactive root
    children are skipped; declared prims come from ``declared_graph_prims``.

    The first delta holds the root children's ``InsertNode`` ops and the
    second the schema-declared ones, each in scan order, so the caller can
    report how many nodes the schema rules added.
    """
    planned = set(shown)
    roots = []
    for child in stage.GetPseudoRoot().GetChildren():
        if not child.IsActive():
            continue
        op = _insert_for_prim(child, stage, make_node, size_node, planned)
        if op is not None:
            roots.append(op)
    declared = []
    for prim in declared_graph_prims(stage):
        op = _insert_for_prim(prim, stage, make_node, size_node, planned)
        if op is not None:
            declared.append(op)
    return [GraphDelta(ops=roots), GraphDelta(ops=declared)]
