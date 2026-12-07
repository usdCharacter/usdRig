#!/pxrpythonsubst
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#
# Schema-declared graph rules: a type's plugInfo says whether its prims are
# nodes at any depth (nodeGraphNode), whether selecting one means its members
# (nodeGraphGroup), and whether the create menu offers it
# (nodeGraphCreatable). The editor names no schema; these tests use the
# RigExec touch region types because they are the shipped schema that
# declares all three, built in memory so the suite has no asset dependency.
#
# The end-to-end version runs in usdview over the shipped biped
# (tests/testUsdviewNoodlesTouch.py).
#
import unittest

try:
    from pxr import Gf, Sdf, Usd

    from UsdNoodles import schemaGraphHints as hints

    _has_pxr = True
except ImportError:
    _has_pxr = False


REGIONS = ("head", "hand_l", "hand_r")
GROUP = "/Char/Rig/TouchPose"
MESH = "/Char/Geom/body"


def _has_touch_schema():
    if not _has_pxr:
        return False
    tf_type = Usd.SchemaRegistry.GetTypeFromSchemaTypeName("RigExecTouchRegion")
    return not tf_type.isUnknown


def _make_stage(over_root=False):
    """A character with a rig, a mesh, and a touch region group two deep.

    ``over_root`` writes the character as an ``over``, which is how a
    regions-only layer is authored; everything under it is undefined.
    """
    stage = Usd.Stage.CreateInMemory()
    stage.DefinePrim("/Char", "Scope")
    stage.DefinePrim("/Char/Rig", "Scope")
    stage.DefinePrim(MESH, "Mesh")

    group = stage.DefinePrim(GROUP, "RigExecTouchRegions")
    group.CreateRelationship("rigExec:touch:mesh").SetTargets([Sdf.Path(MESH)])

    for row, name in enumerate(REGIONS):
        control = stage.DefinePrim("/Char/Rig/%s_ctl" % name, "Xform")
        control.CreateAttribute(
            "ui:nodegraph:node:pos", Sdf.ValueTypeNames.Float2
        ).Set(Gf.Vec2f(0.0, row * 0.9))
        region = stage.DefinePrim("%s/%s" % (GROUP, name), "RigExecTouchRegion")
        region.CreateAttribute(
            "rigExec:touch:faces", Sdf.ValueTypeNames.IntArray
        ).Set(list(range(64)))
        region.CreateRelationship("rigExec:touch:control").SetTargets(
            [control.GetPath()]
        )
        region.CreateAttribute(
            "ui:nodegraph:node:pos", Sdf.ValueTypeNames.Float2
        ).Set(Gf.Vec2f(-1.6, row * 0.9))

    if over_root:
        # DefinePrim defines its ancestors on the way down, so the root has
        # to be put back to ``over`` afterwards.
        stage.GetRootLayer().GetPrimAtPath("/Char").specifier = Sdf.SpecifierOver
    return stage


def _paths(prims):
    return [str(p.GetPath()) for p in prims]


@unittest.skipUnless(_has_touch_schema(), "rigExecSchema not on the plugin path")
class TestSchemaHints(unittest.TestCase):
    """What the touch region schemas declare, read through Plug."""

    def setUp(self):
        self.stage = _make_stage()

    def test_regions_and_their_group_are_nodes(self):
        self.assertTrue(hints.is_graph_node(self.stage.GetPrimAtPath(GROUP)))
        region = self.stage.GetPrimAtPath(GROUP + "/head")
        self.assertTrue(hints.is_graph_node(region))

    def test_only_the_group_is_a_group(self):
        self.assertTrue(hints.is_graph_group(self.stage.GetPrimAtPath(GROUP)))
        self.assertFalse(hints.is_graph_group(self.stage.GetPrimAtPath(GROUP + "/head")))

    def test_undeclared_types_are_neither(self):
        for path in ("/Char/Rig", "/Char/Rig/head_ctl", MESH):
            prim = self.stage.GetPrimAtPath(path)
            self.assertFalse(hints.is_graph_node(prim), path)
            self.assertFalse(hints.is_graph_group(prim), path)

    def test_untyped_and_invalid_prims_are_neither(self):
        untyped = self.stage.DefinePrim("/Char/Untyped")
        self.assertFalse(hints.is_graph_node(untyped))
        self.assertFalse(hints.is_graph_node(self.stage.GetPrimAtPath("/Nope")))
        self.assertEqual(hints.group_members(untyped), [])

    def test_creatable_defaults_to_true(self):
        self.assertTrue(hints.is_creatable("Xform"))
        self.assertTrue(hints.is_creatable("NotARegisteredType"))
        self.assertFalse(hints.is_creatable("RigExecTouchRegions"))
        self.assertFalse(hints.is_creatable("RigExecTouchRegion"))


@unittest.skipUnless(_has_touch_schema(), "rigExecSchema not on the plugin path")
class TestConcretePrimTypes(unittest.TestCase):
    """The Python stand-in for the old native prim registry."""

    def test_families_are_plugins_and_names_are_sorted(self):
        families = hints.concrete_prim_types()
        self.assertEqual(list(families), sorted(families))
        self.assertIn("Xform", families["usdGeom"])
        for names in families.values():
            self.assertEqual(list(names), sorted(names))

    def test_abstract_and_api_schemas_are_skipped(self):
        names = {n for v in hints.concrete_prim_types().values() for n in v}
        self.assertNotIn("Imageable", names)
        self.assertNotIn("Xformable", names)
        self.assertNotIn("MaterialBindingAPI", names)

    def test_codeless_schema_types_are_offered(self):
        families = hints.concrete_prim_types()
        self.assertIn("rigExecSchema", families)
        self.assertIn("RigExecRoot", families["rigExecSchema"])

    def test_non_creatable_types_are_not_offered(self):
        names = {n for v in hints.concrete_prim_types().values() for n in v}
        self.assertNotIn("RigExecTouchRegions", names)
        self.assertNotIn("RigExecTouchRegion", names)


@unittest.skipUnless(_has_touch_schema(), "rigExecSchema not on the plugin path")
class TestDeclaredGraphPrims(unittest.TestCase):
    """Nested declared nodes, and the prims they point at, one hop."""

    def test_declared_nodes_first_then_targets(self):
        paths = _paths(hints.declared_graph_prims(_make_stage()))
        declared = [GROUP] + ["%s/%s" % (GROUP, n) for n in REGIONS]
        targets = [MESH] + ["/Char/Rig/%s_ctl" % n for n in REGIONS]
        self.assertEqual(paths, declared + targets)

    def test_found_under_an_over_root(self):
        stage = _make_stage(over_root=True)
        self.assertEqual(list(stage.Traverse()), [])
        paths = _paths(hints.declared_graph_prims(stage))
        self.assertEqual(paths[0], GROUP)
        for name in REGIONS:
            self.assertIn("%s/%s" % (GROUP, name), paths)

    def test_inactive_prims_are_skipped(self):
        stage = _make_stage()
        stage.GetPrimAtPath(GROUP + "/head").SetActive(False)
        paths = _paths(hints.declared_graph_prims(stage))
        self.assertNotIn(GROUP + "/head", paths)
        self.assertNotIn("/Char/Rig/head_ctl", paths)

    def test_a_target_that_is_not_there_is_dropped(self):
        stage = _make_stage()
        region = stage.GetPrimAtPath(GROUP + "/head")
        region.GetRelationship("rigExec:touch:control").SetTargets(
            [Sdf.Path("/Char/Rig/missing")]
        )
        paths = _paths(hints.declared_graph_prims(stage))
        self.assertNotIn("/Char/Rig/missing", paths)

    def test_targets_are_one_hop_only(self):
        stage = _make_stage()
        control = stage.GetPrimAtPath("/Char/Rig/head_ctl")
        stage.DefinePrim("/Char/Rig/far", "Xform")
        control.CreateRelationship("next").SetTargets([Sdf.Path("/Char/Rig/far")])
        self.assertNotIn("/Char/Rig/far", _paths(hints.declared_graph_prims(stage)))

    def test_no_stage_is_empty(self):
        self.assertEqual(hints.declared_graph_prims(None), [])


@unittest.skipUnless(_has_touch_schema(), "rigExecSchema not on the plugin path")
class TestGroupMembers(unittest.TestCase):
    """Selecting a group means the group, its nodes, and their targets."""

    def test_group_then_members_then_targets(self):
        stage = _make_stage()
        paths = _paths(hints.group_members(stage.GetPrimAtPath(GROUP)))
        self.assertEqual(
            paths,
            [GROUP]
            + ["%s/%s" % (GROUP, n) for n in REGIONS]
            + ["/Char/Rig/%s_ctl" % n for n in REGIONS],
        )

    def test_a_member_is_not_a_group(self):
        stage = _make_stage()
        self.assertEqual(hints.group_members(stage.GetPrimAtPath(GROUP + "/head")), [])


try:
    from UsdNoodles.nodeFactory import NodeFactory
    from UsdNoodles.nodeGraphStage import NodeGraphStage
    from UsdNoodles.nodeLibs.usdPrimLibrary import UsdPrimLibrary

    _has_loader = True
except ImportError:
    _has_loader = False


class _Metrics(object):
    """assets/fonts/Poppins-Regular.json -- the atlas the editor loads."""

    ascender = 1.05
    descender = -0.35
    lineHeight = 1.5


def _text_width(text, font_size):
    """TextRenderer.calculateTextWidth's own no-atlas fallback."""
    return float(len(text)) * font_size * 0.5


def _load_graph(stage):
    graph = NodeGraphStage()
    graph.setStage(stage)
    graph.load(
        stage, _text_width, _Metrics(), nodeFactory=NodeFactory([UsdPrimLibrary()])
    )
    return graph


@unittest.skipUnless(
    _has_touch_schema() and _has_loader, "UsdNoodles loader not available"
)
class TestDeclaredPrimsInStageGraph(unittest.TestCase):
    """What NodeGraphStage.load builds from the declared rules."""

    def test_regions_group_and_controls_become_nodes(self):
        graph = _load_graph(_make_stage())
        self.assertIn(GROUP, graph.nodes)
        for name in REGIONS:
            self.assertIn("%s/%s" % (GROUP, name), graph.nodes)
            self.assertIn("/Char/Rig/%s_ctl" % name, graph.nodes)

    def test_control_relationship_is_a_link_onto_a_node(self):
        graph = _load_graph(_make_stage())
        for name in REGIONS:
            node = graph.nodes["%s/%s" % (GROUP, name)]
            links = [
                link
                for link in list(node.outputLinks)
                if link.sourcePort == "rigExec:touch:control"
            ]
            self.assertEqual(len(links), 1, "%s has %d control links" % (name, len(links)))
            self.assertTrue(links[0].is_relationship_link)
            self.assertEqual(links[0].targetNodeId, "/Char/Rig/%s_ctl" % name)
            self.assertIn(links[0].targetNodeId, graph.nodes)

    def test_placed_regions_do_not_overlap(self):
        graph = _load_graph(_make_stage())
        boxes = [
            (graph.nodes["%s/%s" % (GROUP, n)].position, graph.nodes["%s/%s" % (GROUP, n)].size)
            for n in REGIONS
        ]
        for i, (pos_a, size_a) in enumerate(boxes):
            for pos_b, size_b in boxes[i + 1:]:
                overlap = (
                    pos_a[0] < pos_b[0] + size_b[0]
                    and pos_b[0] < pos_a[0] + size_a[0]
                    and pos_a[1] < pos_b[1] + size_b[1]
                    and pos_b[1] < pos_a[1] + size_a[1]
                )
                self.assertFalse(overlap, "region nodes overlap at 0.9 pitch")


try:
    from UsdNoodles.api import EditorSession
    from UsdNoodles.host.usdview import UsdviewSelection

    _has_graph_view = True
except ImportError:
    _has_graph_view = False


def _fake_view(stage, prims):
    """The smallest namespace addNodesFromPrimTreeSelection will run on."""
    from types import SimpleNamespace
    from unittest.mock import MagicMock

    view = SimpleNamespace(
        _usdviewApi=SimpleNamespace(
            dataModel=SimpleNamespace(
                selection=SimpleNamespace(getPrims=lambda: list(prims))
            ),
            stage=stage,
        ),
        nodes={},
        _selectedNodes=set(),
        _lastPrimTreeSelection=[],
        linksChanged=False,
        textChanged=False,
        _nextZOrder=0,
        _clearRenderCache=MagicMock(),
        textRenderer=SimpleNamespace(resetPositionCaches=MagicMock()),
        _cppIconRenderer=SimpleNamespace(resetPositionCaches=MagicMock()),
        _nodeRenderManager=SimpleNamespace(resetNodeQuadCaches=MagicMock()),
        _nodeTransformFrame=SimpleNamespace(reset=MagicMock()),
        _gridPlaceNodes=MagicMock(return_value=[]),
        _viewportAnchor=MagicMock(return_value=(0.0, 0.0)),
        _isVisible=MagicMock(return_value=True),
        _frameNodeBounds=MagicMock(),
        nodeGraph=SimpleNamespace(syncSelectionToPrimTree=False),
        _showPopupMessage=MagicMock(),
        update=MagicMock(),
    )

    def _add(prim, stage_arg, added_node_ids):
        node_id = str(prim.GetPath())
        view.nodes[node_id] = SimpleNamespace(
            id=node_id, position=Gf.Vec2d(0, 0), size=Gf.Vec2d(1, 1), selected=False
        )
        added_node_ids.append(node_id)
        return True

    view._addPrimAsNode = _add
    # The prim tree reaches the editor through the SelectionSink port.
    view._selectionSink = UsdviewSelection(view._usdviewApi)
    return view


@unittest.skipUnless(
    _has_touch_schema() and _has_graph_view, "UsdNoodles graph view not available"
)
class TestGroupSelection(unittest.TestCase):
    """Selecting a declared group in the prim tree adds its members."""

    def test_selecting_the_group_adds_regions_and_controls(self):
        stage = _make_stage()
        view = _fake_view(stage, [stage.GetPrimAtPath(GROUP)])
        EditorSession.addNodesFromPrimTreeSelection(view)
        self.assertEqual(len(view.nodes), 1 + 2 * len(REGIONS))
        for name in REGIONS:
            self.assertIn("%s/%s" % (GROUP, name), view.nodes)
            self.assertIn("/Char/Rig/%s_ctl" % name, view.nodes)

    def test_selecting_one_region_adds_only_that_region(self):
        """Expansion is the group's meaning, not every node's."""
        stage = _make_stage()
        view = _fake_view(stage, [stage.GetPrimAtPath(GROUP + "/head")])
        EditorSession.addNodesFromPrimTreeSelection(view)
        self.assertEqual(list(view.nodes), [GROUP + "/head"])


if __name__ == "__main__":
    unittest.main()
