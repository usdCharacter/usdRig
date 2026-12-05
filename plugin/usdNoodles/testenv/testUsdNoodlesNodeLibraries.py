#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#


"""
Tests for the generic UsdPrimLibrary node library.

Covers connection resolution (inherited from UsdTypedPrimLibraryBase) as the
``Editor`` authors and removes connections with it, and link collection. The per-schema libraries (AssetData, GraphComposition,
were removed in favor of this single generic catch-all, so all prim
types are now handled by UsdPrimLibrary.
"""

import unittest
from unittest.mock import MagicMock, patch

try:
    from pxr import Sdf, Usd
    from UsdNoodles.nodeLibs.usdPrimLibrary import UsdPrimLibrary
    from _connectionEditing import connect, disconnect

    _has_libs = True
except ImportError:
    _has_libs = False


def _mock_prim(type_name: str) -> MagicMock:
    """Create a mock Usd.Prim with the given type name."""
    prim = MagicMock()
    prim.GetTypeName.return_value = type_name
    prim.IsValid.return_value = True
    return prim


@unittest.skipUnless(_has_libs, "node library modules not available")
class UsdPrimLibraryConnectionTest(unittest.TestCase):
    """Connection authoring/deletion behavior.

    The library (UsdTypedPrimLibraryBase, which the generic UsdPrimLibrary
    inherits) resolves the endpoints; the model's ``Editor`` authors them as
    ``Connect`` / ``Disconnect`` edits, here on a real stage.
    """

    def setUp(self) -> None:
        self.lib = UsdPrimLibrary()
        self.stage = Usd.Stage.CreateInMemory()

    def _prim(self, path):
        return self.stage.GetPrimAtPath(path) or self.stage.DefinePrim(path)

    def _rel(self, path, targets=()):
        prim_path, name = path.split(".")
        rel = self._prim(prim_path).CreateRelationship(name)
        if targets:
            rel.SetTargets([Sdf.Path(target) for target in targets])
        return rel

    def _attr(self, path):
        prim_path, name = path.split(".")
        return self._prim(prim_path).CreateAttribute(name, Sdf.ValueTypeNames.Float)

    def _connect(self, *args, **kwargs):
        return connect(self.stage, self.lib, *args, **kwargs)

    def _disconnect(self, *args, **kwargs):
        return disconnect(self.stage, self.lib, *args, **kwargs)

    def _paths(self, *paths):
        return [Sdf.Path(path) for path in paths]

    def test_create_connection_authors_sources_relationship(self) -> None:
        self._prim("/Driver")
        rel = self._rel("/Constraint.sources")

        self.assertTrue(self._connect("/Driver", "", "/Constraint", "sources"))

        self.assertEqual(rel.GetTargets(), self._paths("/Driver"))
        self.assertEqual(self._prim("/Driver").GetAuthoredProperties(), [])

    def test_create_connection_authors_affects_relationship(self) -> None:
        rel = self._rel("/Constraint.affects")
        self._prim("/Driven")

        self.assertTrue(self._connect("/Constraint", "affects", "/Driven", ""))

        self.assertEqual(rel.GetTargets(), self._paths("/Driven"))
        self.assertEqual(self._prim("/Driven").GetAuthoredProperties(), [])

    def test_create_connection_authors_sources_relationship_from_source_pin(
        self,
    ) -> None:
        rel = self._rel("/Constraint.sources")
        self._prim("/Driver")

        self.assertTrue(self._connect(
            "/Constraint", "sources", "/Driver", "",
            source_property_name="sources",
        ))

        self.assertEqual(rel.GetTargets(), self._paths("/Driver"))

    def test_create_connection_authors_relationship_to_property(self) -> None:
        rel = self._rel("/Constraint.affects")
        self._attr("/Driven.inputs:translate")

        self.assertTrue(self._connect(
            "/Constraint", "affects", "/Driven", "translate",
            target_property_name="inputs:translate",
        ))

        self.assertEqual(rel.GetTargets(), self._paths("/Driven.inputs:translate"))

    def test_create_connection_authors_affects_relationship_to_prim(self) -> None:
        rel = self._rel("/Constraint.affects")
        self._prim("/Driven")

        self.assertTrue(self._connect(
            "/Constraint", "affects", "/Driven", "",
            source_property_name="affects",
        ))

        self.assertEqual(rel.GetTargets(), self._paths("/Driven"))

    def test_create_connection_authors_relationship_to_relationship(self) -> None:
        rel = self._rel("/ConstraintA.sources")
        self._rel("/ConstraintB.affects")

        self.assertTrue(self._connect(
            "/ConstraintA", "sources", "/ConstraintB", "affects",
            source_property_name="sources",
            target_property_name="affects",
        ))

        self.assertEqual(rel.GetTargets(), self._paths("/ConstraintB.affects"))

    def test_create_connection_accumulates_attribute_connections(self) -> None:
        self._attr("/NodeA.outputs:result")
        self._attr("/NodeC.outputs:result")
        target = self._attr("/NodeB.inputs:x")
        target.AddConnection(Sdf.Path("/NodeC.outputs:result"))

        self.assertTrue(self._connect("/NodeA", "result", "/NodeB", "x"))

        self.assertCountEqual(
            target.GetConnections(),
            self._paths("/NodeC.outputs:result", "/NodeA.outputs:result"),
        )

    def test_create_connection_appends_to_existing_sources_targets(self) -> None:
        self._prim("/NewDriver")
        rel = self._rel("/Constraint.sources", ["/ExistingDriver"])

        self.assertTrue(self._connect("/NewDriver", "", "/Constraint", "sources"))

        self.assertCountEqual(
            rel.GetTargets(), self._paths("/ExistingDriver", "/NewDriver"))

    def test_create_connection_appends_to_existing_affects_targets(self) -> None:
        rel = self._rel("/Constraint.affects", ["/ExistingDriven"])
        self._prim("/NewDriven")

        self.assertTrue(self._connect("/Constraint", "affects", "/NewDriven", ""))

        self.assertCountEqual(
            rel.GetTargets(), self._paths("/ExistingDriven", "/NewDriven"))

    def test_delete_connection_removes_relationship_target(self) -> None:
        self._prim("/Driver")
        rel = self._rel("/Constraint.sources", ["/Driver"])

        self.assertTrue(self._disconnect("/Driver", "", "/Constraint", "sources"))

        self.assertEqual(rel.GetTargets(), [])
        self.assertEqual(self._prim("/Driver").GetAuthoredProperties(), [])

    def test_delete_connection_removes_relationship_property_target(self) -> None:
        rel = self._rel("/Constraint.affects", ["/Driven.inputs:translate"])
        self._attr("/Driven.inputs:translate")

        self.assertTrue(self._disconnect(
            "/Constraint", "affects", "/Driven", "translate",
            target_property_name="inputs:translate",
        ))

        self.assertEqual(rel.GetTargets(), [])

    def test_delete_connection_removes_sources_relationship_target_from_source_pin(
        self,
    ) -> None:
        rel = self._rel("/Constraint.sources", ["/Driver"])
        self._prim("/Driver")

        self.assertTrue(self._disconnect(
            "/Constraint", "sources", "/Driver", "",
            source_property_name="sources",
        ))

        self.assertEqual(rel.GetTargets(), [])

    def test_delete_connection_removes_attribute_connection(self) -> None:
        """Attribute-connection deletion matches a connection that used an
        ``out:`` direction-hint spelling on the source attribute, and only
        that one."""
        self._prim("/NodeA")
        target = self._attr("/NodeB.inputs:x")
        # A connection pointing at a different prim entirely, one on the
        # right prim but an unrelated property name, and the match.
        target.SetConnections(self._paths(
            "/Other.out:result", "/NodeA.outputs:other", "/NodeA.out:result"))

        self.assertTrue(self._disconnect("/NodeA", "result", "/NodeB", "x"))

        self.assertEqual(
            target.GetConnections(),
            self._paths("/Other.out:result", "/NodeA.outputs:other"),
        )

    def test_resolve_endpoint_path_returns_prim_path_for_empty_endpoint(self) -> None:
        prim = MagicMock()
        prim.GetPath.return_value = "/Driven"

        result = self.lib._resolve_endpoint_path(
            prim,
            "",
            "",
            is_input=True,
        )

        self.assertEqual(result, "/Driven")
        prim.GetAttribute.assert_not_called()
        prim.GetRelationship.assert_not_called()

    def test_relationship_connections_allow_any_property_pin(self) -> None:
        self.assertTrue(
            self.lib.can_connect(
                MagicMock(),
                "affects",
                True,
                MagicMock(),
                "weight",
                False,
            )
        )


@unittest.skipUnless(_has_libs, "node library modules not available")
class LinkCollectionLibraryTest(unittest.TestCase):
    def test_get_links_for_prim_delegates_to_collect_links(self) -> None:
        prim = _mock_prim("Mesh")
        links = [
            {"is_relationship_link": False, "propertyName": "outputs:result"},
            {"is_relationship_link": True, "propertyName": "sources"},
        ]
        library = UsdPrimLibrary()

        with patch(
            "UsdNoodles.nodeLibs.usdPrimLibrary.collect_links_for_prim",
            return_value=links,
        ):
            result = library.get_links_for_prim(prim)

        self.assertEqual(result, links)

    def test_get_links_for_prim_returns_empty_for_invalid_prim(self) -> None:
        prim = MagicMock()
        prim.IsValid.return_value = False
        library = UsdPrimLibrary()

        self.assertEqual(library.get_links_for_prim(prim), [])


if __name__ == "__main__":
    unittest.main()
