#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Reconciliation: what a graph must drop to agree with its stage again.

Returns deltas; the view model's stage handlers apply them, together with
the selection and spatial-index bookkeeping only the session has.
"""

from ...state import GraphDelta, RemoveNode


def _prim_is_live(node):
    try:
        prim = node.getUsdPrim()
    except Exception:
        prim = None
    return bool(prim and prim.IsValid() and prim.IsActive())


def stale_nodes_delta(nodes):
    """``RemoveNode`` ops for every node whose prim is gone or inactive.

    ``nodes`` maps node id to node, in graph order. A rename is a delete
    plus an add as far as USD notices go, so the old path's node stays
    behind with nothing on the stage; deactivated prims count as gone
    because the loaders skip inactive children. Ids holding ``#`` are
    synthesized, not prim-backed, and always stay. The node's own prim
    handle (``getUsdPrim``) decides, not a fresh lookup by path, as the
    view's validation pass always did.
    """
    return GraphDelta(
        ops=tuple(
            RemoveNode(node_id)
            for node_id, node in list(nodes.items())
            if "#" not in node_id and not _prim_is_live(node)
        )
    )
