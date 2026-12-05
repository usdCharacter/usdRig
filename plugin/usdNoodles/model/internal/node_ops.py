#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The model's in-place node operations.

Every change the editor makes to a live graph node object (``NodeModel``
from ``models.py``, or a test's stand-in with the same attributes) is
spelled here, so the view model asks the model to change a node instead
of assigning its fields: the layer checker counts the node attribute
assignments left under ``viewmodel/`` and the count may only fall.

Each function does exactly what the assignment it replaces did, in the
same order; none reads or writes USD (``rekey`` and ``rebind_prim`` only
look a prim up on a stage the caller passes).
"""

from pxr import Gf, Sdf


def rekey(node, new_id, stage=None):
    """Point *node* at *new_id* after a namespace move.

    A synthesized (``'#'``) id is not prim-backed: only the id moves. A
    prim-backed node also repoints its prim path, its prim (when *stage*
    is given: the ``Usd.Prim`` captured at construction expired with the
    namespace edit) and its name, which is the prim's name.
    """
    node.id = new_id
    if "#" in new_id:
        return
    node._primPath = Sdf.Path(new_id)
    if stage is not None:
        node._prim = stage.GetPrimAtPath(new_id)
    node.name = Sdf.Path(new_id).name


def rekey_nodes(node_graph, remap, stage=None, removed=None):
    """Re-key ``node_graph.nodes`` by *remap* (``{old_id: new_id}``).

    Each node is repointed with ``rekey``; *removed* (if given) is called
    with each old id right after its node moved. The dict is then rebuilt
    in one pass, preserving insertion order: it is the draw and iteration
    order, and a pop/re-insert would send every renamed node to the back.
    The incident links are not touched (``GraphModelState``'s ``MoveNodes``
    op is the path that also re-keys them).
    """
    nodes = node_graph.nodes
    for old_id, new_id in remap.items():
        rekey(nodes[old_id], new_id, stage)
        if removed is not None:
            removed(old_id)
    node_graph.nodes = {
        remap.get(node_id, node_id): node for node_id, node in node_graph.nodes.items()
    }


def rebind_prim(node, stage, node_id):
    """Repoint *node*'s prim at what *stage* composes at *node_id*."""
    node._prim = stage.GetPrimAtPath(node_id)


def place(node, x, y):
    """Set *node*'s graph position to ``(x, y)``."""
    node.position = Gf.Vec2d(x, y)


def translate(node, dx, dy):
    """Move *node*'s graph position by ``(dx, dy)``."""
    node.position = node.position + Gf.Vec2d(dx, dy)


def position_of(node):
    """A copy of *node*'s graph position (a ``Gf.Vec2d``)."""
    return Gf.Vec2d(node.position)


def drop_cached_position(node):
    """An authored position moved: forget the cached one."""
    node._position = None


def drop_cached_type(node):
    """The prim's type changed: forget the cached one."""
    node._cachedType = None


def set_title_collapsed(node, collapsed):
    """Fold or unfold *node*'s title. True when the state changed."""
    if node._title_collapsed == collapsed:
        return False
    node._title_collapsed = collapsed
    node.titleCollapsed = collapsed
    return True


def set_drag_state(node, dragging, drag_position):
    """Set *node*'s in-flight drag flag and drag position together."""
    node._dragging, node._dragPosition = dragging, drag_position


def set_z_order(node, z_order):
    """Set *node*'s draw order (higher draws in front)."""
    node.zOrder = z_order


def set_selected(node, selected):
    """Set *node*'s selected flag (the projection of the selection)."""
    node.selected = selected


def clear_links(node):
    """Drop *node*'s input and output link lists before a re-read."""
    node.inputLinks = []
    node.outputLinks = []


def cache_value_row_layout(node, layout):
    """Keep *layout* as *node*'s value-row geometry for its layout epoch."""
    node._value_row_layout = layout
