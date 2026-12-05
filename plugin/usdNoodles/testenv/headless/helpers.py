#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""
GraphTestHelper — high-level graph operations for headless tests.

Wraps GraphView methods into clean, assertion-friendly APIs for
creating nodes, moving them, connecting pins, and controlling
undo/redo.
"""

from pxr import Gf


class GraphTestHelper:
    """Provides clean test APIs for graph manipulation."""

    def __init__(self, harness):
        """
        Args:
            harness: NoodlesTestHarness instance with an initialized GraphView
        """
        self.harness = harness

    @property
    def gv(self):
        return self.harness.graph_view

    def add_node(self, stage, parent_path, node_type_id, position):
        """Create a node prim in the USD stage and register it in the GraphView.

        Creates a plain ``def Xform`` prim; the generic USD prim library
        turns any valid prim into a node. To create Shader prims, use
        ``PrimAuthor.create_node_prim`` directly.

        Args:
            stage: Usd.Stage
            parent_path: str path to the parent prim
            node_type_id: str logical node type; unused, kept for callers
            position: tuple or Gf.Vec2d (x, y) in display coordinates

        Returns:
            str: node ID (prim path string), or None on failure
        """
        from UsdNoodles.model import authoring

        pos = Gf.Vec2d(position[0], position[1])
        prim_path = authoring.PrimAuthor.create_node_prim(stage, parent_path, "Xform", pos)
        if prim_path is None:
            return None

        prim = stage.GetPrimAtPath(prim_path)
        if not prim or not prim.IsValid():
            return None

        node_id = self.gv.session._addNewNodeFast(prim, stage)
        if node_id is None:
            # A registered notice handler adopts authored prims on its
            # own; _addNewNodeFast skips prims already in the graph.
            candidate = str(prim_path)
            if candidate in self.gv.session.nodes:
                return candidate
        return node_id

    def move_node(self, node_id, new_position, with_undo=True):
        """Move a node to a new position.

        Args:
            node_id: str node ID (prim path)
            new_position: tuple or Gf.Vec2d (x, y) in display coordinates
            with_undo: if True, push an undo command for the move
        """
        node = self.gv.session.nodes.get(node_id)
        if node is None:
            raise KeyError(f"Node not found: {node_id}")

        old_pos = Gf.Vec2d(node.position)
        new_pos = Gf.Vec2d(new_position[0], new_position[1])

        if with_undo:
            from UsdNoodles.undoHistory import history_for_stage

            # Write position to USD session layer
            if not hasattr(self.gv.session, "nodeGraph") or self.gv.session.nodeGraph is None:
                raise RuntimeError(
                    "GraphView has no loaded graph — call load_stage first"
                )
            stage = self.gv.session.nodeGraph.getStage()
            prim = stage.GetPrimAtPath(node_id)

            def do_move(_view):
                node.position = new_pos
                if prim and prim.IsValid():
                    pos_attr = prim.GetAttribute("ui:nodegraph:node:pos")
                    if pos_attr:
                        scaled = Gf.Vec2f(new_pos[0] / 1000.0, new_pos[1] / 1000.0)
                        pos_attr.Set(scaled)

            def undo_move(_view):
                node.position = old_pos
                if prim and prim.IsValid():
                    pos_attr = prim.GetAttribute("ui:nodegraph:node:pos")
                    if pos_attr:
                        scaled = Gf.Vec2f(old_pos[0] / 1000.0, old_pos[1] / 1000.0)
                        pos_attr.Set(scaled)

            do_move(self.gv)
            # What the graph handlers' _push_undo_command does: record the
            # applied move in the stage's history once the session tracks it.
            if self.gv.session._undoHistory is not None:
                history_for_stage(stage).push(
                    "Move node", do_move, undo_move, view=self.gv.session)
        else:
            # Setting a node's position only moves its display; the USD
            # write goes through the model's authoring code.
            from UsdNoodles.model import authoring

            node.position = new_pos
            graph = getattr(self.gv.session, "nodeGraph", None)
            stage = graph.getStage() if graph is not None else None
            if stage is not None:
                authoring.write_node_position(stage.GetPrimAtPath(node_id), new_pos)

    def get_node_position(self, node_id):
        """Get a node's current position.

        Returns:
            Gf.Vec2d: node position in display coordinates
        """
        node = self.gv.session.nodes.get(node_id)
        if node is None:
            raise KeyError(f"Node not found: {node_id}")
        return Gf.Vec2d(node.position)

    def get_node_count(self):
        """Return the number of nodes in the graph."""
        return len(self.gv.session.nodes)

    def get_node_ids(self):
        """Return a list of all node IDs."""
        return list(self.gv.session.nodes.keys())

    def select_node(self, node_id):
        """Select a single node."""
        node = self.gv.session.nodes.get(node_id)
        if node is None:
            raise KeyError(f"Node not found: {node_id}")
        node.selected = True
        self.gv.session._selectedNodes.add(node_id)

    def clear_selection(self):
        """Clear all node selections."""
        for node in self.gv.session.nodes.values():
            node.selected = False
        self.gv.session._selectedNodes.clear()

    def undo(self):
        """Execute undo in the graph's stage history."""
        self.gv.session._performUndo()

    def redo(self):
        """Execute redo in the graph's stage history."""
        self.gv.session._performRedo()

    def can_undo(self):
        """Check if undo is available."""
        return self.gv.session._undoHistory.canUndo()

    def can_redo(self):
        """Check if redo is available."""
        return self.gv.session._undoHistory.canRedo()

    def clear_undo_stack(self):
        """Clear the undo/redo stacks."""
        self.gv.session._undoHistory.clear()
