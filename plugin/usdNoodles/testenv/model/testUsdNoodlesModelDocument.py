#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The graph document, its records and the population deltas, headless.

Runs with neither Qt, OpenGL nor the native extension: the records and the
document are plain Python, the graph state wraps duck-typed graphs, and
the two native.core names the state and population need (the spatial
index type and LinkData) are replaced by small fakes where a test needs
them. What the native types themselves do is the rest of the suite's job.
"""

import dataclasses
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from pxr import Gf, Sdf, Usd

from UsdNoodles import model
from UsdNoodles.model.internal import document as document_module
from UsdNoodles.model.internal import native_core


class _FakeSpatialIndex:
    """Records what the state indexes; stands in for native SpatialIndex."""

    def __init__(self):
        self.nodes = {}
        self.links = {}

    def clear(self):
        self.nodes.clear()
        self.links.clear()

    def insertNode(self, node_id, bounds):
        self.nodes[node_id] = bounds

    def insertLink(self, index, bounds):
        self.links[index] = bounds


class _FakeLinkGeometry:
    @staticmethod
    def computeLinkCurveBounds(start, end, num_samples, vertical):
        return Gf.Range2d(start, end)


class _FakeLinkData:
    """Stands in for native LinkData: a plain attribute bag."""


def _node(name, x=0.0, y=0.0, inputs=(), outputs=(), **extra):
    fields = dict(
        name=name,
        type="Scope",
        schemaTypeName="Scope",
        position=Gf.Vec2d(x, y),
        size=Gf.Vec2d(100.0, 40.0),
        inputPins=list(inputs),
        outputPins=list(outputs),
        inputPinTypes={pin: "float" for pin in inputs},
        outputPinTypes={pin: "float" for pin in outputs},
        inputLinks=[],
        outputLinks=[],
        zOrder=0,
        titleIconPath="",
    )
    fields.update(extra)
    return SimpleNamespace(**fields)


def _link(source, source_pin, target, target_pin, **extra):
    fields = dict(
        sourceNodeId=source,
        sourcePort=source_pin,
        targetNodeId=target,
        targetPort=target_pin,
        start=Gf.Vec2d(0.0, 0.0),
        end=Gf.Vec2d(10.0, 0.0),
    )
    fields.update(extra)
    return SimpleNamespace(**fields)


class RecordTest(unittest.TestCase):
    def test_records_are_frozen(self):
        pin = model.PinRecord("x")
        with self.assertRaises(dataclasses.FrozenInstanceError):
            pin.name = "y"
        node = model.NodeRecord("/A")
        with self.assertRaises(dataclasses.FrozenInstanceError):
            node.position = (1.0, 1.0)

    def test_node_record_finds_a_pin_on_its_side(self):
        node = model.NodeRecord(
            "/A",
            input_pins=(model.PinRecord("x"),),
            output_pins=(model.PinRecord("x", is_output=True),),
        )
        self.assertFalse(node.pin("x", is_output=False).is_output)
        self.assertTrue(node.pin("x", is_output=True).is_output)
        self.assertIsNone(node.pin("missing", is_output=False))

    def test_link_record_touches_its_ends(self):
        key = model.LinkKey("attribute", "", "/A", "y", "/B", "x")
        link = model.LinkRecord(key, "/A", "y", "/B", "x")
        self.assertTrue(link.touches("/A"))
        self.assertTrue(link.touches("/B"))
        self.assertFalse(link.touches("/C"))


class GraphDocumentTest(unittest.TestCase):
    def setUp(self):
        key = model.LinkKey("attribute", "", "/A", "y", "/B", "x")
        self.link = model.LinkRecord(key, "/A", "y", "/B", "x")
        self.document = model.GraphDocument(
            revision=3,
            nodes=(model.NodeRecord("/B"), model.NodeRecord("/A"), model.NodeRecord("/C")),
            links=(self.link,),
            topology_revision=2,
        )

    def test_reads(self):
        document = self.document
        self.assertEqual(document.revision, 3)
        self.assertEqual(document.topology_revision, 2)
        self.assertEqual(document.node("/A").node_id, "/A")
        with self.assertRaises(KeyError):
            document.node("/missing")
        self.assertIsNone(document.get("/missing"))
        self.assertEqual(document.node_ids(), ("/B", "/A", "/C"))
        self.assertEqual(len(document), 3)
        self.assertIn("/C", document)
        self.assertEqual(document.links_of("/A"), (self.link,))
        self.assertEqual(document.links_of("/C"), ())

    def test_duplicate_node_ids_are_refused(self):
        with self.assertRaises(ValueError):
            model.GraphDocument(nodes=(model.NodeRecord("/A"), model.NodeRecord("/A")))

    def test_a_detached_document_subscribes_to_nothing(self):
        unsubscribe = self.document.subscribe(lambda change_set: None)
        unsubscribe()
        with self.assertRaises(TypeError):
            self.document.subscribe("not callable")


class DocumentFromGraphTest(unittest.TestCase):
    def test_nodes_pins_links_and_groups(self):
        node_a = _node("A", 10.0, 20.0, inputs=("x", "sources"), outputs=("y",))
        node_a._dual_pin_names = {"x"}
        node_a._output_dual_pin_names = {"y"}
        node_a.is_relationship_pin = lambda name, is_output: name == "sources"
        node_a._display_color = (0.5, 0.25, 1.0)
        node_b = _node("B", inputs=("x",))
        link = _link("/A", "y", "/B", "x", targetPropertyName="inputs:x")
        sticker = SimpleNamespace(
            name="Group",
            position=Gf.Vec2d(1.0, 2.0),
            size=Gf.Vec2d(3.0, 4.0),
            color=Gf.Vec4f(0.1, 0.2, 0.3, 1.0),
            alpha=0.5,
            _prim=None,
        )
        graph = SimpleNamespace(
            nodes={"/A": node_a, "/B": node_b}, links=[link], stickers=[sticker]
        )

        document = document_module.document_from_graph(graph, revision=7)

        self.assertEqual(document.revision, 7)
        record = document.node("/A")
        self.assertEqual(record.name, "A")
        self.assertEqual(record.position, (10.0, 20.0))
        self.assertEqual(record.size, (100.0, 40.0))
        self.assertEqual(record.display_color, (0.5, 0.25, 1.0))
        self.assertEqual(
            [pin.name for pin in record.input_pins], ["x", "sources"]
        )
        self.assertTrue(record.pin("x", is_output=False).is_dual)
        self.assertEqual(record.pin("x", is_output=False).type_name, "float")
        sources = record.pin("sources", is_output=False)
        self.assertTrue(sources.is_relationship)
        self.assertFalse(sources.is_dual)
        self.assertTrue(record.pin("y", is_output=True).is_dual)

        (link_record,) = document.links_of("/B")
        self.assertEqual(link_record.key, model.link_key_for(link))
        self.assertEqual(
            (link_record.source_id, link_record.source_pin), ("/A", "y")
        )
        self.assertEqual(link_record.target_property, "inputs:x")
        self.assertFalse(link_record.is_relationship)

        (group,) = document.groups()
        self.assertEqual(group.group_id, "Group")
        self.assertEqual(group.size, (3.0, 4.0))
        self.assertAlmostEqual(group.color[3], 0.5)

    def test_records_keep_no_reference_to_the_live_node(self):
        node = _node("A", inputs=("x",))
        graph = SimpleNamespace(nodes={"/A": node}, links=[])
        document = document_module.document_from_graph(graph)
        node.inputPins.append("late")
        node.position = Gf.Vec2d(99.0, 99.0)
        record = document.node("/A")
        self.assertEqual([pin.name for pin in record.input_pins], ["x"])
        self.assertEqual(record.position, (0.0, 0.0))


@patch.object(native_core, "LinkGeometry", _FakeLinkGeometry)
@patch.object(native_core, "SpatialIndex", _FakeSpatialIndex)
class GraphModelStateDocumentTest(unittest.TestCase):
    def _state(self):
        graph = SimpleNamespace(nodes={}, links=[], stickers=[])
        return model.GraphModelState(graph, _FakeSpatialIndex()), graph

    def test_only_a_real_index_is_wrapped(self):
        graph = SimpleNamespace(nodes={}, links=[])
        self.assertTrue(model.GraphModelState.can_wrap(graph, _FakeSpatialIndex()))
        self.assertFalse(model.GraphModelState.can_wrap(graph, object()))
        self.assertFalse(
            model.GraphModelState.can_wrap(SimpleNamespace(nodes=[], links=[]),
                                           _FakeSpatialIndex())
        )

    def test_document_follows_commits_and_is_shared_within_one(self):
        state, graph = self._state()
        empty = state.document
        self.assertEqual((empty.revision, len(empty)), (0, 0))
        self.assertIs(state.document, empty)

        node_a = _node("A", outputs=("y",))
        node_b = _node("B", 200.0, 0.0, inputs=("x",))
        state.apply(
            model.GraphDelta(
                ops=(
                    model.InsertNode("/A", node_a),
                    model.InsertNode("/B", node_b),
                    model.InsertLink(_link("/A", "y", "/B", "x")),
                )
            )
        )
        document = state.document
        self.assertEqual(document.revision, 1)
        self.assertEqual(document.node_ids(), ("/A", "/B"))
        self.assertEqual(len(document.links_of("/A")), 1)
        self.assertIs(state.document, document)
        self.assertEqual(set(state.spatial_index.nodes), {"/A", "/B"})

        state.apply(model.GraphDelta(ops=(model.RemoveNode("/B"),)))
        after = state.document
        self.assertEqual(after.revision, 2)
        self.assertEqual(after.node_ids(), ("/A",))
        self.assertEqual(after.links(), ())
        # The earlier snapshot is untouched.
        self.assertEqual(document.node_ids(), ("/A", "/B"))

    def test_document_subscribe_hears_the_states_change_sets(self):
        state, _ = self._state()
        heard = []
        unsubscribe = state.document.subscribe(heard.append)
        state.apply(model.GraphDelta(ops=(model.InsertNode("/A", _node("A")),)))
        unsubscribe()
        state.apply(model.GraphDelta(ops=(model.InsertNode("/B", _node("B")),)))
        self.assertEqual(len(heard), 1)
        self.assertIsInstance(heard[0], model.ChangeSet)
        self.assertEqual(heard[0].changed_nodes, ("/A",))

    def test_a_failed_apply_leaves_the_document_alone(self):
        state, _ = self._state()
        state.apply(model.GraphDelta(ops=(model.InsertNode("/A", _node("A")),)))
        before = state.document
        with self.assertRaises(model.GraphDeltaError):
            state.apply(
                model.GraphDelta(
                    ops=(
                        model.InsertNode("/B", _node("B")),
                        model.RemoveNode("/missing"),
                    )
                )
            )
        self.assertIs(state.document, before)
        self.assertEqual(state.document.node_ids(), ("/A",))

    def test_inside_a_transaction_the_document_is_read_uncached(self):
        state, _ = self._state()
        with state.transaction():
            state.apply(model.GraphDelta(ops=(model.InsertNode("/A", _node("A")),)))
            inside = state.document
            self.assertEqual(inside.node_ids(), ("/A",))
            self.assertEqual(inside.revision, 0)
        self.assertEqual(state.document.revision, 1)


class _Prim:
    def __init__(self, valid=True, active=True):
        self._valid = valid
        self._active = active

    def IsValid(self):
        return self._valid

    def IsActive(self):
        return self._active

    def __bool__(self):
        return self._valid


class StaleNodesDeltaTest(unittest.TestCase):
    def test_gone_inactive_and_unreadable_prims_are_dropped(self):
        def node(prim):
            return SimpleNamespace(getUsdPrim=lambda: prim)

        def broken():
            raise RuntimeError("expired")

        nodes = {
            "/Live": node(_Prim()),
            "/Gone": node(_Prim(valid=False)),
            "/Off": node(_Prim(active=False)),
            "/None": node(None),
            "/Broken": SimpleNamespace(getUsdPrim=broken),
            "/Live#out": node(None),
        }
        delta = model.stale_nodes_delta(nodes)
        self.assertIsInstance(delta, model.GraphDelta)
        self.assertEqual(
            [op.node_id for op in delta.ops], ["/Gone", "/Off", "/None", "/Broken"]
        )
        self.assertTrue(all(isinstance(op, model.RemoveNode) for op in delta.ops))
        self.assertEqual(len(nodes), 6)  # nothing was mutated


@patch.object(native_core, "LinkData", _FakeLinkData)
class PopulateStageTest(unittest.TestCase):
    def setUp(self):
        stage = Usd.Stage.CreateInMemory()
        a = stage.DefinePrim("/A", "Scope")
        stage.DefinePrim("/Skip", "Xform")
        stage.DefinePrim("/Off", "Scope").SetActive(False)
        c = stage.DefinePrim("/C", "Scope")
        a.CreateAttribute("outputs:y", Sdf.ValueTypeNames.Float)
        c.CreateAttribute("inputs:x", Sdf.ValueTypeNames.Float).AddConnection(
            "/A.outputs:y"
        )
        self.stage = stage
        self.sized = []

    def _make(self, prim, stage):
        if prim.GetTypeName() != "Scope":
            return None
        node = _node(prim.GetName())
        node.id = str(prim.GetPath())
        return node

    def test_root_children_become_inserts_in_scan_order(self):
        roots, declared = model.populate_stage(
            self.stage, self._make, self.sized.append
        )
        self.assertIsInstance(roots, model.GraphDelta)
        self.assertEqual([op.node_id for op in roots.ops], ["/A", "/C"])
        self.assertTrue(all(isinstance(op, model.InsertNode) for op in roots.ops))
        self.assertEqual(declared.ops, ())
        self.assertEqual([node.id for node in self.sized], ["/A", "/C"])

        node_c = roots.ops[1].node
        (link,) = node_c.inputLinks
        self.assertIsInstance(link, _FakeLinkData)
        self.assertEqual(
            (link.sourceNodeId, link.sourcePort, link.targetNodeId, link.targetPort),
            ("/A", "y", "/C", "x"),
        )
        self.assertEqual(link.propertyName, "inputs:x")
        self.assertEqual(node_c.outputLinks, [])

    def test_shown_ids_are_not_planned_again(self):
        roots, _ = model.populate_stage(
            self.stage, self._make, self.sized.append, shown={"/A"}
        )
        self.assertEqual([op.node_id for op in roots.ops], ["/C"])

    def test_population_does_not_touch_a_graph(self):
        graph = SimpleNamespace(nodes={}, links=[])
        model.populate_stage(self.stage, self._make, self.sized.append,
                             shown=graph.nodes.keys())
        self.assertEqual(graph.nodes, {})


if __name__ == "__main__":
    unittest.main()
