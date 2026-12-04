#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

#
# pyre-strict
"""Tests for T272405910: generic relationship connections authored in USD layer.

Connections are authored as ``Connect`` / ``Disconnect`` edits on the
model's ``Editor``; the library resolves which relationship or attribute
holds the link.
"""

import unittest
from unittest.mock import MagicMock

from pxr import Sdf, Usd

from _connectionEditing import connect, disconnect


class TestGenericRelationshipFix(unittest.TestCase):
    """Verify that relationships not named 'sources'/'affects' are authored."""

    def setUp(self):
        from UsdNoodles.nodeLibs.usdTypedPrimBase import UsdTypedPrimLibraryBase

        class _Lib(UsdTypedPrimLibraryBase):
            def get_name(self):
                return "test"

            def get_families(self):
                return []

            def get_node_types(self, family):
                return []

            def can_handle_prim(self, prim):
                return True

        self.lib = _Lib()
        self.stage = Usd.Stage.CreateInMemory()

    def _prim(self, path):
        return self.stage.GetPrimAtPath(path) or self.stage.DefinePrim(path)

    def _rel(self, path, targets=()):
        prim_path, name = path.split(".")
        rel = self._prim(prim_path).CreateRelationship(name)
        if targets:
            rel.SetTargets([Sdf.Path(target) for target in targets])
        return rel

    def _connect(self, *args, **kwargs):
        return connect(self.stage, self.lib, *args, **kwargs)

    def _disconnect(self, *args, **kwargs):
        return disconnect(self.stage, self.lib, *args, **kwargs)

    # create_connection                                                    #

    def test_create_connection_authors_generic_input_relationship(self):
        """A relationship pin with any name (not 'sources') is authored on target."""
        self._prim("/Driver")
        # Target prim has a relationship named "targets" (not in old frozenset)
        rel = self._rel("/Driven.targets")

        self.assertTrue(self._connect("/Driver", "", "/Driven", "targets"))

        self.assertEqual(rel.GetTargets(), [Sdf.Path("/Driver")])
        # Must not fall through to the attribute path.
        self.assertEqual(self._prim("/Driven").GetAuthoredAttributes(), [])

    def test_create_connection_authors_generic_output_relationship(self):
        """A relationship output pin with any name (not 'affects') is authored on source."""
        rel = self._rel("/ConstraintA.bindMaterial")
        # Target prim has no relationship (so the source-side path is taken)
        self._prim("/Material")

        self.assertTrue(self._connect("/ConstraintA", "bindMaterial", "/Material", ""))

        self.assertEqual(rel.GetTargets(), [Sdf.Path("/Material")])

    def test_create_connection_generic_relationship_appends_to_existing_targets(self):
        """Generic relationship authoring preserves existing targets."""
        self._prim("/NewDriver")
        rel = self._rel("/Driven.targets", ["/ExistingDriver"])

        self.assertTrue(self._connect("/NewDriver", "", "/Driven", "targets"))

        self.assertCountEqual(
            rel.GetTargets(), [Sdf.Path("/ExistingDriver"), Sdf.Path("/NewDriver")]
        )

    def test_create_connection_invalid_relationship_falls_through_to_attribute(self):
        """Prims with no relationship and no attribute on the given name refuse."""
        self._prim("/Source")
        self._prim("/Target")
        before = self.stage.GetRootLayer().ExportToString()

        with self.assertRaises(RuntimeError):
            self._connect("/Source", "nonexistent", "/Target", "nonexistent")

        self.assertEqual(self.stage.GetRootLayer().ExportToString(), before)

    # delete_connection                                                    #

    def test_delete_connection_removes_generic_input_relationship_target(self):
        """Disconnect removes a target from a generic input relationship."""
        self._prim("/Driver")
        rel = self._rel("/Driven.targets", ["/Driver"])

        self.assertTrue(self._disconnect("/Driver", "", "/Driven", "targets"))

        self.assertEqual(rel.GetTargets(), [])

    # can_connect                                                          #

    def test_can_connect_returns_true_for_generic_relationship_pin(self):
        """can_connect allows connecting to any valid USD relationship."""
        source_prim = MagicMock()
        target_prim = MagicMock()

        valid_rel = MagicMock()
        valid_rel.IsValid.return_value = True
        invalid_rel = MagicMock()
        invalid_rel.IsValid.return_value = False

        # target has a "targets" relationship; source does not
        target_prim.GetRelationship.return_value = valid_rel
        source_prim.GetRelationship.return_value = invalid_rel

        result = self.lib.can_connect(
            source_prim, "out", True, target_prim, "targets", False
        )

        self.assertTrue(result)

    def test_can_connect_returns_false_when_neither_side_is_relationship_or_attr(self):
        """can_connect rejects when both sides have no valid relationship or attribute."""
        source_prim = MagicMock()
        target_prim = MagicMock()

        invalid_rel = MagicMock()
        invalid_rel.IsValid.return_value = False
        invalid_attr = MagicMock()
        invalid_attr.IsValid.return_value = False

        source_prim.GetRelationship.return_value = invalid_rel
        source_prim.GetAttribute.return_value = invalid_attr
        target_prim.GetRelationship.return_value = invalid_rel
        target_prim.GetAttribute.return_value = invalid_attr

        result = self.lib.can_connect(source_prim, "x", True, target_prim, "y", False)

        self.assertFalse(result)

    def test_can_connect_returns_false_for_output_to_output_attribute_pins(self):
        """can_connect rejects output→output when neither side is a relationship."""
        source_prim = MagicMock()
        target_prim = MagicMock()

        invalid_rel = MagicMock()
        invalid_rel.IsValid.return_value = False

        valid_attr = MagicMock()
        valid_attr.IsValid.return_value = True

        source_prim.GetRelationship.return_value = invalid_rel
        source_prim.GetAttribute.return_value = valid_attr
        target_prim.GetRelationship.return_value = invalid_rel
        target_prim.GetAttribute.return_value = valid_attr

        # Both are outputs — direction mismatch → False
        result = self.lib.can_connect(
            source_prim, "out", True, target_prim, "out", True
        )

        self.assertFalse(result)

    # create_connection — edge cases                                     #

    def test_create_connection_falls_through_to_attribute_when_no_relationship(self):
        """Connect uses the attribute path when neither side has a relationship."""
        source = self._prim("/Source").CreateAttribute(
            "outputs:value", Sdf.ValueTypeNames.Float)
        target = self._prim("/Target").CreateAttribute(
            "inputs:value", Sdf.ValueTypeNames.Float)

        self.assertTrue(self._connect("/Source", "value", "/Target", "value"))

        self.assertEqual(target.GetConnections(), [source.GetPath()])

    # delete_connection — source-side relationship                        #

    def test_delete_connection_removes_source_side_relationship_target(self):
        """Disconnect removes a target from a source-side output relationship."""
        rel = self._rel("/Driver.affects", ["/Driven"])
        self._prim("/Driven")

        self.assertTrue(self._disconnect("/Driver", "affects", "/Driven", ""))

        self.assertEqual(rel.GetTargets(), [])


if __name__ == "__main__":
    unittest.main()
