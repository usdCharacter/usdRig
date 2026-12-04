#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#


"""Deleting a connection: the ``Disconnect`` edit through the relationship
target and attribute connection paths ``UsdTypedPrimLibraryBase`` resolves
(``prepare_connection_removal``)."""

from __future__ import annotations

import unittest

try:
    from pxr import Sdf, Usd
    from UsdNoodles.nodeLibs.usdPrimLibrary import UsdPrimLibrary
    from _connectionEditing import disconnect

    _has_libs = True
except ImportError:
    _has_libs = False


@unittest.skipUnless(_has_libs, "node library modules not available")
class DeleteConnectionTest(unittest.TestCase):
    """Exercise ``Disconnect`` with a ``UsdPrimLibrary`` resolving the
    relationship-target and attribute-connection paths."""

    def setUp(self):
        self.lib = UsdPrimLibrary()
        self.stage = Usd.Stage.CreateInMemory()

    def _attr(self, path):
        prim_path, name = path.split(".")
        prim = self.stage.GetPrimAtPath(prim_path) or self.stage.DefinePrim(prim_path)
        return prim.CreateAttribute(name, Sdf.ValueTypeNames.Float)

    def _rel(self, path, targets=()):
        prim_path, name = path.split(".")
        prim = self.stage.GetPrimAtPath(prim_path) or self.stage.DefinePrim(prim_path)
        rel = prim.CreateRelationship(name)
        rel.SetTargets([Sdf.Path(target) for target in targets])
        return rel

    def _disconnect(self, *args, **kwargs):
        return disconnect(self.stage, self.lib, *args, **kwargs)

    # --- relationship input pin ---

    def test_delete_relationship_input_removes_target(self):
        self._attr("/Source.outputs:value")
        rel = self._rel("/Target.sources", ["/Source.outputs:value", "/Other"])

        self.assertTrue(self._disconnect("/Source", "value", "/Target", "sources"))

        self.assertEqual(rel.GetTargets(), [Sdf.Path("/Other")])

    def test_delete_relationship_input_refuses_when_target_missing(self):
        self._attr("/Source.outputs:value")
        rel = self._rel("/Target.sources", ["/Unrelated"])
        before = self.stage.GetRootLayer().ExportToString()

        with self.assertRaisesRegex(RuntimeError, "not found"):
            self._disconnect("/Source", "value", "/Target", "sources")

        self.assertEqual(rel.GetTargets(), [Sdf.Path("/Unrelated")])
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), before)

    # --- relationship output pin ---

    def test_delete_relationship_output_removes_target(self):
        self._attr("/Target.inputs:color")
        rel = self._rel("/Source.affects", ["/Target.inputs:color"])

        self.assertTrue(self._disconnect("/Source", "affects", "/Target", "color"))

        self.assertEqual(rel.GetTargets(), [])

    # --- attribute connection ---

    def test_delete_attribute_connection_removes_both_sides(self):
        src_attr = self._attr("/Source.outputs:value")
        tgt_attr = self._attr("/Target.inputs:color")
        tgt_attr.AddConnection(src_attr.GetPath())
        src_attr.AddConnection(tgt_attr.GetPath())

        self.assertTrue(self._disconnect("/Source", "value", "/Target", "color"))

        self.assertEqual(tgt_attr.GetConnections(), [])
        self.assertEqual(src_attr.GetConnections(), [])

    def test_delete_attribute_connection_refuses_when_no_match(self):
        self.stage.DefinePrim("/Source")
        tgt_attr = self._attr("/Target.inputs:color")
        before = self.stage.GetRootLayer().ExportToString()

        with self.assertRaisesRegex(RuntimeError, "not found"):
            self._disconnect("/Source", "value", "/Target", "color")

        self.assertEqual(tgt_attr.GetConnections(), [])
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), before)


if __name__ == "__main__":
    unittest.main()
