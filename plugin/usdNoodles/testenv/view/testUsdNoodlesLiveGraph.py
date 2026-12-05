#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#


"""
The two graph copies: the Python ``NodeGraph`` and the renderer's mirror.

``LiveGraph`` hands the live render passes the Python graph's nodes and
links with the renderer's mirror as its ``native`` graph, and copies laid-out
nodes into that mirror through ``Renderer.sync_layout``. The renderer then
fills each rebuilt candidate from record copies until the first layout sync,
afterwards from the live nodes when a commit moved the revision or the
identity generation, and otherwise from the previous mirror.
``NodeGraph.getConnectedNodeIds`` answers the native connection cache's
adjacency rule from the Python links.
"""

from __future__ import annotations

import unittest
from types import SimpleNamespace

try:
    from UsdNoodles.view.internal.render import live_graph as live_graph_module
    from UsdNoodles.view.internal.render.live_graph import LiveGraph, live_graph_for

    _has_live_graph = True
except ImportError as error:  # pragma: no cover - needs the graphview package
    print("live-graph imports failed: %s" % error)
    _has_live_graph = False

try:
    from UsdNoodles.nodeGraph import NodeGraph

    _has_node_graph = True
except ImportError as error:  # pragma: no cover - needs staged natives
    print("node-graph imports failed: %s" % error)
    _has_node_graph = False

try:
    from UsdNoodles.view.internal.render.renderer import Renderer

    _has_renderer = True
except ImportError as error:  # pragma: no cover - needs staged natives
    print("renderer imports failed: %s" % error)
    _has_renderer = False


class _RecordingGraph:
    """A native-graph stand-in that records what was copied into it."""

    def __init__(self, name="graph"):
        self.name = name
        self.node_syncs = []
        self.link_syncs = []
        self.copied_from = []

    def syncNodesFromModels(self, nodes):
        self.node_syncs.append(nodes)

    def syncLinksFromModels(self, links):
        self.link_syncs.append(links)

    def copyNodesFrom(self, other):
        self.copied_from.append(other)


class _LiveNodes:
    """A layout source: something whose ``nodes`` are the live nodes."""

    def __init__(self, nodes):
        self.nodes = nodes


class _FakeRenderer:
    def __init__(self, mirror):
        self.mirror = mirror
        self.layout_syncs = []

    def sync_layout(self, nodes, source=None):
        self.layout_syncs.append((nodes, source))


def _view(graph=None, renderer=None):
    resources = (
        SimpleNamespace(frame_renderer=renderer) if renderer is not None else None
    )
    stub = SimpleNamespace(nodeGraph=graph, _render_resources=resources)
    stub.session = stub
    return stub


@unittest.skipUnless(_has_live_graph, "graphview package not importable")
class LiveGraphTest(unittest.TestCase):
    def test_nodes_and_links_are_the_python_graphs(self):
        graph = SimpleNamespace(nodes={"A": object()}, links=[object()])
        live = LiveGraph(_view(graph))
        self.assertIs(live.nodes, graph.nodes)
        self.assertIs(live.links, graph.links)

    def test_no_graph_reads_empty(self):
        live = LiveGraph(_view())
        self.assertEqual(live.nodes, {})
        self.assertEqual(live.links, [])

    def test_native_is_the_renderers_mirror(self):
        mirror = _RecordingGraph("mirror")
        live = LiveGraph(_view(renderer=_FakeRenderer(mirror)))
        self.assertIs(live.native, mirror)

    def test_native_before_a_renderer_is_one_kept_standby_graph(self):
        original = live_graph_module.GraphModel
        live_graph_module.GraphModel = _RecordingGraph
        try:
            live = LiveGraph(_view())
            first = live.native
            self.assertIsInstance(first, _RecordingGraph)
            self.assertIs(live.native, first)
        finally:
            live_graph_module.GraphModel = original

    def test_node_sync_goes_through_the_renderer(self):
        mirror = _RecordingGraph("mirror")
        renderer = _FakeRenderer(mirror)
        live = LiveGraph(_view(renderer=renderer))
        nodes = {"A": object()}
        live.syncNodesFromModels(nodes)
        self.assertEqual(renderer.layout_syncs, [(nodes, live)])
        self.assertEqual(mirror.node_syncs, [])

    def test_node_sync_without_a_mirror_fills_the_standby_graph(self):
        original = live_graph_module.GraphModel
        live_graph_module.GraphModel = _RecordingGraph
        try:
            renderer = _FakeRenderer(None)
            live = LiveGraph(_view(renderer=renderer))
            nodes = {"A": object()}
            live.syncNodesFromModels(nodes)
            self.assertEqual(renderer.layout_syncs, [])
            self.assertEqual(live.native.node_syncs, [nodes])
        finally:
            live_graph_module.GraphModel = original

    def test_link_sync_fills_the_native_graph(self):
        mirror = _RecordingGraph("mirror")
        live = LiveGraph(_view(renderer=_FakeRenderer(mirror)))
        links = [object()]
        live.syncLinksFromModels(links)
        self.assertEqual(mirror.link_syncs, [links])

    def test_live_graph_for_creates_once(self):
        view = _view()
        first = live_graph_for(view)
        self.assertIsInstance(first, LiveGraph)
        self.assertIs(view.liveGraph, first)
        self.assertIs(live_graph_for(view), first)


def _link(source, target):
    return SimpleNamespace(sourceNodeId=source, targetNodeId=target)


@unittest.skipUnless(_has_node_graph, "node graph natives not available")
class ConnectedNodeIdsTest(unittest.TestCase):
    def _graph(self, node_ids, links):
        graph = NodeGraph()
        graph.nodes = {node_id: object() for node_id in node_ids}
        graph.links = links
        return graph

    def test_unknown_node_has_none(self):
        graph = self._graph(["A", "B"], [_link("A", "B")])
        self.assertEqual(graph.getConnectedNodeIds("C"), [])

    def test_both_directions_without_duplicates(self):
        graph = self._graph(
            ["A", "B", "C"],
            [_link("A", "B"), _link("A", "B"), _link("C", "A")],
        )
        self.assertEqual(sorted(graph.getConnectedNodeIds("A")), ["B", "C"])
        self.assertEqual(graph.getConnectedNodeIds("B"), ["A"])

    def test_self_link_names_the_node(self):
        graph = self._graph(["A"], [_link("A", "A")])
        self.assertEqual(graph.getConnectedNodeIds("A"), ["A"])

    def test_unlinked_node_has_none(self):
        graph = self._graph(["A", "B"], [])
        self.assertEqual(graph.getConnectedNodeIds("A"), [])


@unittest.skipUnless(_has_renderer, "render natives not available")
class RendererLayoutModeTest(unittest.TestCase):
    """Which nodes a rebuilt candidate starts from (fake native graphs)."""

    def _renderer(self, mirror, revision=3, generation=1):
        renderer = Renderer()
        renderer._mirror = mirror
        renderer._mirror_revision = revision
        renderer._mirror_generation = generation
        renderer._node_copies = {"A": "copy-of-A"}
        return renderer

    def _frame(self, revision=3, generation=1):
        return SimpleNamespace(revision=revision, identity_generation=generation)

    def test_sync_layout_before_a_mirror_does_nothing(self):
        renderer = Renderer()
        renderer.sync_layout({"A": object()}, source=_LiveNodes({}))
        self.assertIsNone(renderer._layout_source)

    def test_sync_layout_fills_the_mirror_in_place(self):
        mirror = _RecordingGraph("mirror")
        renderer = self._renderer(mirror)
        nodes = {"A": object()}
        source = _LiveNodes(nodes)
        renderer.sync_layout(nodes, source=source)
        self.assertEqual(mirror.node_syncs, [nodes])
        self.assertIs(renderer._layout_source(), source)

    def test_candidate_uses_record_copies_before_a_layout_sync(self):
        renderer = self._renderer(_RecordingGraph("mirror"))
        candidate = _RecordingGraph("candidate")
        renderer._fill_candidate_nodes(self._frame(), candidate)
        self.assertEqual(candidate.node_syncs, [{"A": "copy-of-A"}])
        self.assertEqual(candidate.copied_from, [])

    def test_candidate_copies_the_mirror_at_the_same_revision(self):
        mirror = _RecordingGraph("mirror")
        renderer = self._renderer(mirror)
        source = _LiveNodes({"A": object()})
        renderer.sync_layout(source.nodes, source=source)
        candidate = _RecordingGraph("candidate")
        renderer._fill_candidate_nodes(self._frame(), candidate)
        self.assertEqual(candidate.copied_from, [mirror])
        self.assertEqual(candidate.node_syncs, [])

    def test_candidate_resyncs_live_nodes_on_a_new_revision(self):
        renderer = self._renderer(_RecordingGraph("mirror"))
        source = _LiveNodes({"A": object()})
        renderer.sync_layout(source.nodes, source=source)
        candidate = _RecordingGraph("candidate")
        renderer._fill_candidate_nodes(self._frame(revision=4), candidate)
        self.assertEqual(candidate.node_syncs, [source.nodes])
        self.assertEqual(candidate.copied_from, [])

    def test_candidate_resyncs_live_nodes_on_a_new_generation(self):
        renderer = self._renderer(_RecordingGraph("mirror"))
        source = _LiveNodes({"A": object()})
        renderer.sync_layout(source.nodes, source=source)
        candidate = _RecordingGraph("candidate")
        renderer._fill_candidate_nodes(self._frame(generation=2), candidate)
        self.assertEqual(candidate.node_syncs, [source.nodes])


if __name__ == "__main__":
    unittest.main()
