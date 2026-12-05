#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The model's in-place node operations (``node_ops``) and the path, stage
and time helpers ``stage_source`` answers for the view model.

The view model asks these instead of assigning node fields or importing
Usd/Sdf; each must do exactly what the assignment it replaced did.
Runs without Qt, OpenGL or the native extension.
"""

import unittest
from types import SimpleNamespace

from pxr import Gf, Sdf, Usd

from UsdNoodles.model import node_ops, stage_source


def _node(node_id, prim=None):
    return SimpleNamespace(id=node_id, _primPath=Sdf.Path(node_id.split("#")[0]),
                           _prim=prim, name=node_id.rsplit("/", 1)[-1],
                           position=Gf.Vec2d(1, 2))


class NodeOpsTest(unittest.TestCase):
    def test_rekey_repoints_a_prim_backed_node(self):
        stage = Usd.Stage.CreateInMemory()
        stage.DefinePrim("/B")
        node = _node("/A")
        node_ops.rekey(node, "/B", stage)
        self.assertEqual(node.id, "/B")
        self.assertEqual(node._primPath, Sdf.Path("/B"))
        self.assertEqual(node._prim.GetPath(), Sdf.Path("/B"))
        self.assertEqual(node.name, "B")

    def test_rekey_moves_only_the_id_of_a_synthesized_node(self):
        node = _node("/A#pin")
        node_ops.rekey(node, "/B#pin", None)
        self.assertEqual(node.id, "/B#pin")
        self.assertEqual(node._primPath, Sdf.Path("/A"))
        self.assertEqual(node.name, "A#pin")

    def test_rekey_without_a_stage_keeps_the_prim(self):
        prim = object()
        node = _node("/A", prim)
        node_ops.rekey(node, "/C", None)
        self.assertIs(node._prim, prim)
        self.assertEqual(node.name, "C")

    def test_rekey_nodes_preserves_the_draw_order(self):
        graph = SimpleNamespace(nodes={"/A": _node("/A"), "/B": _node("/B"),
                                       "/C": _node("/C")})
        removed = []
        node_ops.rekey_nodes(graph, {"/A": "/Z"}, None, removed.append)
        self.assertEqual(list(graph.nodes), ["/Z", "/B", "/C"])
        self.assertEqual(graph.nodes["/Z"].id, "/Z")
        self.assertEqual(removed, ["/A"])

    def test_position_and_state_setters(self):
        node = _node("/A")
        node_ops.translate(node, 3, 4)
        self.assertEqual(node.position, Gf.Vec2d(4, 6))
        node_ops.place(node, 10, 20)
        self.assertEqual(node.position, Gf.Vec2d(10, 20))
        node_ops.set_z_order(node, 7)
        node_ops.set_selected(node, True)
        node_ops.set_drag_state(node, True, (1, 1))
        node_ops.clear_links(node)
        node_ops.drop_cached_position(node)
        node_ops.drop_cached_type(node)
        node_ops.cache_value_row_layout(node, ("layout",))
        self.assertEqual((node.zOrder, node.selected, node._dragging, node._dragPosition),
                         (7, True, True, (1, 1)))
        self.assertEqual((node.inputLinks, node.outputLinks), ([], []))
        self.assertIsNone(node._position)
        self.assertIsNone(node._cachedType)
        self.assertEqual(node._value_row_layout, ("layout",))

    def test_set_title_collapsed_reports_a_change(self):
        node = SimpleNamespace(_title_collapsed=False, titleCollapsed=False)
        self.assertFalse(node_ops.set_title_collapsed(node, False))
        self.assertTrue(node_ops.set_title_collapsed(node, True))
        self.assertEqual((node._title_collapsed, node.titleCollapsed), (True, True))


class StageSourcePathsTest(unittest.TestCase):
    def test_paths(self):
        self.assertEqual(stage_source.parent_path("/A/B"), "/A")
        self.assertEqual(stage_source.child_path("/A", "C"), "/A/C")
        self.assertEqual(stage_source.property_path("/A", "inputs:x"), "/A.inputs:x")
        self.assertEqual(stage_source.root_path(), Sdf.Path.absoluteRootPath)

    def test_is_stage(self):
        self.assertTrue(stage_source.is_stage(Usd.Stage.CreateInMemory()))
        self.assertFalse(stage_source.is_stage(SimpleNamespace()))
        self.assertFalse(stage_source.is_stage(None))

    def test_time_code_of(self):
        code = Usd.TimeCode(3.0)
        self.assertIs(stage_source.time_code_of(code), code)
        self.assertEqual(stage_source.time_code_of(4), Usd.TimeCode(4.0))
        self.assertTrue(stage_source.time_code_of("x").IsDefault())
        self.assertTrue(stage_source.time_code_of(None).IsDefault())

    def test_moved_destination(self):
        moves = {"/A": "/B", "/A/C": "/D"}
        self.assertEqual(stage_source.moved_destination("/A/X", moves), "/B/X")
        self.assertEqual(stage_source.moved_destination("/A/C/Y", moves), "/D/Y")
        self.assertIsNone(stage_source.moved_destination("/Q", moves))
        self.assertEqual(stage_source.moved_destination("/A", [{"/A": "/B"}, {"/B": "/E"}]),
                         "/E")


if __name__ == "__main__":
    unittest.main()
