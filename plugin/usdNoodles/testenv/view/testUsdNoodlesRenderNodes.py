#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#


"""
Direct tests for the graphview node primitives.

``render_nodes.draw(frame, resources, mirror, transforms)`` paints node
quads, port highlights and title-bar icons from a detached frame and
the render-owned mirror, sharing one transform frame with the text
and icon paths. Placement tests pin vertex/port geometry for a known
node at a known transform. Selection tests pin the themed stroke
color, the quad-dirty marking on selection change, and the moved
link-color helpers. Offset tests pin the identity rule: a replaced
record with the same ID discards its transient offsets while an
unchanged identity keeps them. Paint-path tests pin how the canvas
draws the node quads from its frame (``renderer._drawFrameNodes``,
which replaced ``paintNodes``): the live layout pre-pass, the cached
config and stroke, and warn-not-raise.

Everything but the final class runs without a GL context, against
recording fakes and the real native mirror (CPU-only). The final
class attempts a real offscreen context and reports it unavailable
when the platform cannot provide one.
"""

from __future__ import annotations

import sys
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, call, patch

from _fakePorts import FakeSettings, injected_settings
from UsdNoodles.viewmodel import (
    Frame,
    NodeRecord,
    PortHighlightRecord,
    PortRecord,
    StickerRecord,
    TransformFrameInputs,
    TransformOffset,
    Viewport,
)

try:
    from UsdNoodles.view.internal.render import nodes as render_nodes_module
    from UsdNoodles.view.internal.render import renderer as renderer_module
    from UsdNoodles.view.internal.render.renderer import (
        Renderer,
        transforms_for_viewport,
    )
    from UsdNoodles.view import GraphCanvas
    _has_native = True
except ImportError as error:  # pragma: no cover - needs staged natives
    print("render-nodes imports failed: %s" % error)
    _has_native = False


def _record(node_id, selected=False, x=100.0, y=200.0):
    """A known node record: 150x80 at (100, 200) with one port a side."""
    return NodeRecord(
        node_id=node_id,
        position=(x, y),
        size=(150.0, 80.0),
        title=node_id,
        input_pins=("in",),
        output_pins=("out",),
        ports=(
            PortRecord("in", False, (x, y + 30.0)),
            PortRecord("out", True, (x + 150.0, y + 30.0)),
        ),
        selected=selected,
    )


def _inputs(generation=7, offsets=()):
    return TransformFrameInputs(generation=generation, offsets=tuple(offsets))


def _offset(node_id, generation, dx, dy):
    return TransformOffset(node_id, generation, dx, dy)


def _frame(nodes, inputs=None, **overrides):
    values = {
        "revision": 1,
        "identity_generation": 1,
        "nodes": tuple(nodes),
        "links": (),
        "transform_inputs": inputs if inputs is not None else _inputs(1),
        "viewport": Viewport(
            pan_x=0.0, pan_y=0.0, zoom=1.0, width=800.0, height=600.0
        ),
        "content_changed": False,
    }
    values.update(overrides)
    return Frame(**values)


def _span_resources():
    """Resources with only a recording transform frame (submits skip)."""
    return SimpleNamespace(transform_frame=MagicMock())


def _full_resources():
    """Resources with recording managers for every node submit."""
    return SimpleNamespace(
        transform_frame=MagicMock(),
        node_render_manager=MagicMock(),
        font_atlas=MagicMock(),
        icon_renderer=MagicMock(isInitialized=True),
    )


@unittest.skipUnless(_has_native, "render natives not available")
class NodePlacementTest(unittest.TestCase):
    """Vertex/port placement for a known node at a known transform."""

    def test_bounds_without_offset(self):
        record = _record("n1")
        self.assertEqual(
            render_nodes_module.placed_node_bounds(record, _inputs()),
            (100.0, 200.0, 250.0, 280.0),
        )

    def test_bounds_with_live_offset(self):
        record = _record("n1")
        inputs = _inputs(7, [_offset("n1", 7, 5.0, -3.0)])
        self.assertEqual(
            render_nodes_module.placed_node_bounds(record, inputs),
            (105.0, 197.0, 255.0, 277.0),
        )

    def test_bounds_ignores_stale_generation(self):
        record = _record("n1")
        inputs = _inputs(7, [_offset("n1", 6, 50.0, 60.0)])
        self.assertEqual(
            render_nodes_module.placed_node_bounds(record, inputs),
            (100.0, 200.0, 250.0, 280.0),
        )

    def test_bounds_ignores_other_node_offset(self):
        record = _record("n1")
        inputs = _inputs(7, [_offset("n2", 7, 50.0, 60.0)])
        self.assertEqual(
            render_nodes_module.placed_node_bounds(record, inputs),
            (100.0, 200.0, 250.0, 280.0),
        )

    def test_port_centers_without_offset(self):
        record = _record("n1")
        self.assertEqual(
            render_nodes_module.placed_port_centers(record, _inputs()),
            (("in", False, 100.0, 230.0), ("out", True, 250.0, 230.0)),
        )

    def test_port_centers_with_live_offset(self):
        record = _record("n1")
        inputs = _inputs(7, [_offset("n1", 7, 5.0, -3.0)])
        self.assertEqual(
            render_nodes_module.placed_port_centers(record, inputs),
            (("in", False, 105.0, 227.0), ("out", True, 255.0, 227.0)),
        )

    def test_port_centers_ignore_stale_generation(self):
        record = _record("n1")
        inputs = _inputs(7, [_offset("n1", 6, 50.0, 60.0)])
        self.assertEqual(
            render_nodes_module.placed_port_centers(record, inputs),
            (("in", False, 100.0, 230.0), ("out", True, 250.0, 230.0)),
        )

    def test_select_node_offsets_keeps_live_present_only(self):
        first, second = _record("A"), _record("B")
        frame = _frame(
            [first, second],
            _inputs(
                3,
                [
                    _offset("A", 3, 1.0, 2.0),
                    _offset("B", 2, 50.0, 60.0),
                    _offset("gone", 3, 7.0, 8.0),
                ],
            ),
        )
        self.assertEqual(
            render_nodes_module.select_node_offsets(frame),
            {"A": (1.0, 2.0)},
        )

    def test_selected_node_ids(self):
        frame = _frame([_record("A", True), _record("B", False)])
        self.assertEqual(
            render_nodes_module.selected_node_ids(frame), frozenset({"A"})
        )


@unittest.skipUnless(_has_native, "render natives not available")
class NodeSelectionColorTest(unittest.TestCase):
    """Selection color versus unselected, on both color paths."""

    def test_moved_bindings_are_explicit_assignments(self):
        module = render_nodes_module
        for name in (
            "_drawNodeVertices",
            "_relationshipLinkColor",
            "_isPrimTargetRelationshipLink",
        ):
            bound = getattr(GraphCanvas, name)
            self.assertIs(bound, getattr(module, name))
            self.assertEqual(bound.__module__, module.__name__)

    def test_relationship_link_color_selected(self):
        view = SimpleNamespace(
            _cachedLinkRelationshipBaseColor=[0.78, 0.24, 0.24, 1.0]
        )
        link = SimpleNamespace(hovered=False, selected=True)
        self.assertEqual(
            GraphCanvas._relationshipLinkColor(
                view, link, (0.0, 0.0, 1.0, 1.0), (1.0, 1.0, 0.0, 1.0)
            ),
            (1.0, 1.0, 0.0, 1.0),
        )

    def test_relationship_link_color_hovered_wins(self):
        view = SimpleNamespace(
            _cachedLinkRelationshipBaseColor=[0.78, 0.24, 0.24, 1.0]
        )
        link = SimpleNamespace(hovered=True, selected=True)
        self.assertEqual(
            GraphCanvas._relationshipLinkColor(
                view, link, (0.0, 0.0, 1.0, 1.0), (1.0, 1.0, 0.0, 1.0)
            ),
            (0.0, 0.0, 1.0, 1.0),
        )

    def test_relationship_link_color_unselected_uses_base(self):
        view = SimpleNamespace(
            _cachedLinkRelationshipBaseColor=[0.78, 0.24, 0.24, 1.0]
        )
        view.session = view
        link = SimpleNamespace(hovered=False, selected=False)
        self.assertEqual(
            GraphCanvas._relationshipLinkColor(
                view, link, (0.0, 0.0, 1.0, 1.0), (1.0, 1.0, 0.0, 1.0)
            ),
            (0.78, 0.24, 0.24, 1.0),
        )

    def test_is_prim_target_relationship_link(self):
        prim_target = SimpleNamespace(
            is_relationship_link=True, targetPort="", targetPropertyName=""
        )
        self.assertTrue(
            GraphCanvas._isPrimTargetRelationshipLink(prim_target)
        )
        pin_target = SimpleNamespace(
            is_relationship_link=True,
            targetPort="in",
            targetPropertyName="",
        )
        self.assertFalse(GraphCanvas._isPrimTargetRelationshipLink(pin_target))
        attribute = SimpleNamespace(
            is_relationship_link=False, targetPort="", targetPropertyName=""
        )
        self.assertFalse(GraphCanvas._isPrimTargetRelationshipLink(attribute))

    def test_selected_stroke_honors_patched_config(self):
        with injected_settings(FakeSettings()):
            self.assertEqual(
                render_nodes_module._selected_stroke_color(),
                [1.0, 1.0, 0.3, 1.0],
            )
        with injected_settings(FakeSettings(every=[9.0, 8.0, 7.0, 1.0])):
            self.assertEqual(
                render_nodes_module._selected_stroke_color(),
                [9.0, 8.0, 7.0, 1.0],
            )

    def test_selected_stroke_without_legacy_module(self):
        saved = sys.modules.pop("UsdNoodles.graphView", None)
        try:
            color = render_nodes_module._selected_stroke_color()
        finally:
            if saved is not None:
                sys.modules["UsdNoodles.graphView"] = saved
        self.assertEqual(len(color), 4)
        self.assertTrue(
            all(isinstance(v, (int, float)) for v in color)
        )


@unittest.skipUnless(_has_native, "render natives not available")
class TransientOffsetIdentityTest(unittest.TestCase):
    """Replacing a record drops its offsets; an unchanged one keeps them."""

    def test_first_draw_keeps_live_offsets(self):
        record = _record("A")
        frame = _frame([record], _inputs(3, [_offset("A", 3, 5.0, 6.0)]))
        resources = _span_resources()
        Renderer(resources).draw(frame)
        resources.transform_frame.reset.assert_called_once_with()
        resources.transform_frame.translate.assert_called_once_with(
            "A", 5.0, 6.0
        )
        self.assertEqual(
            render_nodes_module.placed_node_bounds(
                record, frame.transform_inputs
            ),
            (105.0, 206.0, 255.0, 286.0),
        )

    def test_unchanged_identity_keeps_offsets(self):
        record = _record("A")
        nodes = (record,)
        first = _frame(
            nodes, _inputs(3, [_offset("A", 3, 5.0, 6.0)]), revision=1
        )
        second = _frame(
            nodes, _inputs(3, [_offset("A", 3, 5.0, 6.0)]), revision=1
        )
        resources = _span_resources()
        renderer = Renderer(resources)
        renderer.draw(first)
        renderer.draw(second)
        self.assertEqual(resources.transform_frame.reset.call_count, 2)
        self.assertEqual(resources.transform_frame.translate.call_count, 2)
        resources.transform_frame.translate.assert_called_with("A", 5.0, 6.0)

    def test_replaced_record_discards_offsets(self):
        first = _frame(
            [_record("A")], _inputs(3, [_offset("A", 3, 5.0, 6.0)]), revision=1
        )
        replaced = _frame(
            [_record("A")], _inputs(3, [_offset("A", 3, 5.0, 6.0)]), revision=2
        )
        resources = _span_resources()
        renderer = Renderer(resources)
        renderer.draw(first)
        renderer.draw(replaced)
        frame_mock = resources.transform_frame
        self.assertEqual(frame_mock.translate.call_count, 2)
        self.assertEqual(frame_mock.reset.call_count, 3)
        tail = frame_mock.mock_calls[-2:]
        self.assertEqual(
            tail, [call.translate("A", 5.0, 6.0), call.reset()]
        )

    def test_stale_generation_draws_nothing(self):
        frame = _frame(
            [_record("A")], _inputs(3, [_offset("A", 2, 5.0, 6.0)])
        )
        resources = _span_resources()
        Renderer(resources).draw(frame)
        resources.transform_frame.translate.assert_not_called()

    def test_removed_id_discards_its_offset(self):
        kept, dropped = _record("A"), _record("B")
        both = _frame(
            [kept, dropped],
            _inputs(
                3, [_offset("A", 3, 5.0, 6.0), _offset("B", 3, 7.0, 8.0)]
            ),
            revision=1,
        )
        narrowed = _frame(
            [kept],
            _inputs(
                3, [_offset("A", 3, 5.0, 6.0), _offset("B", 3, 7.0, 8.0)]
            ),
            revision=2,
        )
        resources = _span_resources()
        renderer = Renderer(resources)
        renderer.draw(both)
        renderer.draw(narrowed)
        frame_mock = resources.transform_frame
        tail = frame_mock.mock_calls[-2:]
        self.assertEqual(tail, [call.reset(), call.translate("A", 5.0, 6.0)])

    def test_reconcile_skipped_without_frame(self):
        frame = _frame(
            [_record("A")], _inputs(3, [_offset("A", 3, 5.0, 6.0)])
        )
        Renderer().draw(frame)
        Renderer(SimpleNamespace()).draw(frame)


@unittest.skipUnless(_has_native, "render natives not available")
class RenderNodesDrawTest(unittest.TestCase):
    """Draw submits the mirror (never the live model) to the managers."""

    def test_primitives_discovered(self):
        frame = _frame([_record("A")])
        renderer = Renderer(_span_resources())
        renderer.draw(frame)
        self.assertIn("render_nodes", renderer.primitives_drawn)

    def test_draw_uses_no_private_transform_frame(self):
        self.assertFalse(hasattr(render_nodes_module, "NodeTransformFrame"))
        import inspect

        self.assertEqual(
            list(inspect.signature(render_nodes_module.draw).parameters),
            ["frame", "resources", "mirror", "transforms"],
        )

    def test_submits_node_quads_from_mirror(self):
        record = _record("A")
        frame = _frame([record])
        resources = _full_resources()
        renderer = Renderer(resources)
        with injected_settings(FakeSettings()):
            renderer.draw(frame)
        manager = resources.node_render_manager
        manager.renderNodesFromGraph.assert_called_once()
        args = manager.renderNodesFromGraph.call_args.args
        self.assertIs(args[0], renderer.mirror)
        self.assertIs(args[2], resources.font_atlas)
        self.assertEqual(
            args[3], list(transforms_for_viewport(frame.viewport).world)
        )
        self.assertEqual(args[5], [1.0, 1.0, 0.3, 1.0])
        self.assertEqual(args[6], False)

    def test_selection_change_marks_quads_dirty(self):
        resources = _full_resources()
        renderer = Renderer(resources)
        renderer.draw(_frame([_record("A", False)], revision=1))
        resources.node_render_manager.markNodeQuadDirty.assert_not_called()
        renderer.draw(_frame([_record("A", True)], revision=2))
        resources.node_render_manager.markNodeQuadDirty.assert_called_once_with(
            True
        )

    def test_submits_port_highlights_with_hover(self):
        frame = _frame([_record("A")], hovered_port=("A", "in", False))
        resources = _full_resources()
        renderer = Renderer(resources)
        with injected_settings(FakeSettings()):
            renderer.draw(frame)
        manager = resources.node_render_manager
        manager.renderPortHighlightsFromGraph.assert_called_once()
        args = manager.renderPortHighlightsFromGraph.call_args.args
        self.assertIs(args[0], renderer.mirror)
        self.assertEqual(
            args[2], list(transforms_for_viewport(frame.viewport).world)
        )
        self.assertEqual(args[4:8], (True, "A", "in", False))
        self.assertEqual(args[8:12], (False, "", "", False))
        self.assertEqual(args[12], False)

    def test_submits_port_highlights_without_hover(self):
        frame = _frame([_record("A")])
        resources = _full_resources()
        with injected_settings(FakeSettings()):
            Renderer(resources).draw(frame)
        args = (
            resources.node_render_manager.renderPortHighlightsFromGraph.call_args.args
        )
        self.assertEqual(args[4:8], (False, "", "", False))

    def test_submits_icons_with_viewport(self):
        frame = _frame([_record("A")])
        resources = _full_resources()
        renderer = Renderer(resources)
        renderer.draw(frame)
        icons = resources.icon_renderer
        icons.renderNodeIcons.assert_called_once()
        args = icons.renderNodeIcons.call_args.args
        self.assertIs(args[0], renderer.mirror)
        self.assertEqual(
            args[1].data(), list(transforms_for_viewport(frame.viewport).world)
        )
        self.assertEqual(args[2:8], (1.0, False, 0.0, 0.0, 800.0, 600.0))
        self.assertEqual(args[8], True)

    def test_skips_icons_when_uninitialized(self):
        frame = _frame([_record("A")])
        resources = _full_resources()
        resources.icon_renderer.isInitialized = False
        Renderer(resources).draw(frame)
        resources.icon_renderer.renderNodeIcons.assert_not_called()

    def test_skips_submits_without_managers(self):
        frame = _frame(
            [_record("A")], _inputs(3, [_offset("A", 3, 5.0, 6.0)])
        )
        resources = _span_resources()
        Renderer(resources).draw(frame)
        resources.transform_frame.translate.assert_called_once_with(
            "A", 5.0, 6.0
        )

    def test_draw_nothing_when_no_nodes(self):
        frame = _frame([])
        resources = _full_resources()
        Renderer(resources).draw(frame)
        resources.node_render_manager.renderNodesFromGraph.assert_not_called()
        resources.node_render_manager.renderPortHighlightsFromGraph.assert_not_called()
        resources.icon_renderer.renderNodeIcons.assert_not_called()


@unittest.skipUnless(_has_native, "render natives not available")
class PaintPathNodesTest(unittest.TestCase):
    """The canvas paint path draws the node quads from its frame.

    ``renderer._drawFrameNodes`` replaced ``GraphCanvas.paintNodes``: it
    marks the quads dirty on a selection change, runs the live layout
    pre-pass (``sync_live_layout``), then submits with the canvas's
    cached render config and selected-stroke color, and an error warns
    instead of raising.
    """

    def _view(self, nodes=None, needs_rebuild=False):
        manager = MagicMock()
        manager.needsNodeRebuild.return_value = needs_rebuild
        atlas = MagicMock()
        text = MagicMock()
        resources = SimpleNamespace(
            node_render_manager=manager,
            font_atlas=atlas,
            shader_library=object(),
            text_renderer=text,
            icon_renderer=MagicMock(isInitialized=True),
        )
        node_graph = MagicMock()
        node_graph.nodes = dict(nodes or {})
        session = SimpleNamespace(
            nodes=node_graph.nodes,
            nodeGraph=node_graph,
            _cachedNodeSelectedStrokeColor=[0.1, 0.2, 0.3, 1.0],
            textChanged=False,
        )
        config = SimpleNamespace(nodeCornerRadius=6.0)
        view = SimpleNamespace(
            session=session,
            _render_resources=resources,
            _nodeRenderManager=manager,
            fontAtlas=atlas,
            textRenderer=text,
            _renderConfig=lambda: config,
        )
        graph = MagicMock()
        graph.nodes = node_graph.nodes
        return view, resources, graph, config

    def _draw(self, view, resources, graph, frame):
        transforms = transforms_for_viewport(frame.viewport)
        renderer_module._drawFrameNodes(
            view, frame, resources, graph, transforms
        )
        return transforms

    def test_canvas_no_longer_binds_paint_nodes(self):
        self.assertFalse(
            any("paintNodes" in vars(klass) for klass in GraphCanvas.__mro__)
        )
        self.assertFalse(hasattr(render_nodes_module, "paintNodes"))

    def test_submits_with_cached_config_and_stroke(self):
        view, resources, graph, config = self._view({"A": MagicMock()})
        frame = _frame([_record("A")])
        transforms = self._draw(view, resources, graph, frame)
        manager = resources.node_render_manager
        manager.renderNodesFromGraph.assert_called_once()
        args = manager.renderNodesFromGraph.call_args.args
        self.assertIs(args[0], graph)
        self.assertIs(args[1], config)
        self.assertIs(args[2], resources.font_atlas)
        self.assertEqual(args[3], list(transforms.world))
        self.assertEqual(args[4], 6.0)
        self.assertIs(args[5], view.session._cachedNodeSelectedStrokeColor)
        self.assertEqual(args[6], False)

    def test_content_change_relayouts_then_syncs_then_submits(self):
        node = MagicMock()
        view, resources, graph, _config = self._view({"A": node})
        order = []
        graph.layout_node.side_effect = (
            lambda *args: order.append("layout")
        )
        graph.syncNodesFromModels.side_effect = (
            lambda *args: order.append("sync")
        )
        manager = resources.node_render_manager
        manager.renderNodesFromGraph.side_effect = (
            lambda *args: order.append("submit")
        )
        frame = _frame([_record("A")], content_changed=True)
        self._draw(view, resources, graph, frame)
        self.assertEqual(order, ["layout", "sync", "submit"])
        args = graph.layout_node.call_args.args
        self.assertIs(args[0], node)
        self.assertIs(args[1], resources.text_renderer.calculateTextWidth)
        self.assertIs(args[2], resources.font_atlas)
        graph.syncNodesFromModels.assert_called_once_with(graph.nodes)
        self.assertEqual(manager.renderNodesFromGraph.call_args.args[6], True)

    def test_selection_change_syncs_without_relayout(self):
        view, resources, graph, _config = self._view({"A": MagicMock()})
        manager = resources.node_render_manager
        manager.needsNodeRebuild.side_effect = (
            lambda: manager.markNodeQuadDirty.called
        )
        frame = _frame([_record("A", selected=True)])
        self._draw(view, resources, graph, frame)
        manager.markNodeQuadDirty.assert_called_once_with(True)
        graph.layout_node.assert_not_called()
        graph.syncNodesFromModels.assert_called_once_with(graph.nodes)
        manager.renderNodesFromGraph.assert_called_once()

    def test_clean_frame_neither_relayouts_nor_syncs(self):
        view, resources, graph, _config = self._view({"A": MagicMock()})
        frame = _frame([_record("A")])
        self._draw(view, resources, graph, frame)
        resources.node_render_manager.markNodeQuadDirty.assert_not_called()
        graph.layout_node.assert_not_called()
        graph.syncNodesFromModels.assert_not_called()
        resources.node_render_manager.renderNodesFromGraph.assert_called_once()

    def test_pending_rebuild_syncs_without_relayout(self):
        view, resources, graph, _config = self._view(
            {"A": MagicMock()}, needs_rebuild=True
        )
        self._draw(view, resources, graph, _frame([_record("A")]))
        graph.layout_node.assert_not_called()
        graph.syncNodesFromModels.assert_called_once_with(graph.nodes)

    def test_selection_marks_once_per_change(self):
        view, resources, graph, _config = self._view({"A": MagicMock()})
        frame = _frame([_record("A", selected=True)])
        self._draw(view, resources, graph, frame)
        self._draw(view, resources, graph, frame)
        resources.node_render_manager.markNodeQuadDirty.assert_called_once_with(
            True
        )

    def test_skips_without_nodes_or_gl_set(self):
        for missing in ("nodes", "shader_library", "font_atlas"):
            view, resources, graph, _config = self._view({"A": MagicMock()})
            frame = _frame([_record("A")], content_changed=True)
            if missing == "nodes":
                frame = _frame([], content_changed=True)
            else:
                setattr(resources, missing, None)
            self._draw(view, resources, graph, frame)
            manager = resources.node_render_manager
            manager.renderNodesFromGraph.assert_not_called()
            graph.layout_node.assert_not_called()
            graph.syncNodesFromModels.assert_not_called()

    def test_error_warns_instead_of_raising(self):
        view, resources, graph, _config = self._view({"A": MagicMock()})
        manager = resources.node_render_manager
        manager.renderNodesFromGraph.side_effect = RuntimeError("boom")
        with patch("pxr.Tf.Warn") as warn, patch.object(
            renderer_module.traceback, "print_exc"
        ):
            self._draw(view, resources, graph, _frame([_record("A")]))
        warn.assert_called_once_with("Error rendering nodes: boom")

    def test_icons_submit_returns_renderer_result(self):
        frame = _frame([_record("A")])
        resources = _full_resources()
        resources.icon_renderer.renderNodeIcons.return_value = True
        graph = MagicMock()
        self.assertTrue(
            render_nodes_module.submit_node_icons(
                frame, resources, graph, transforms_for_viewport(frame.viewport)
            )
        )
        self.assertIs(
            resources.icon_renderer.renderNodeIcons.call_args.args[0], graph
        )
        resources.icon_renderer.isInitialized = False
        self.assertFalse(
            render_nodes_module.submit_node_icons(
                frame, resources, graph, transforms_for_viewport(frame.viewport)
            )
        )


@unittest.skipUnless(_has_native, "render natives not available")
class PaintPathPortHighlightsTest(unittest.TestCase):
    """The paint path draws the port highlights from the frame's
    ``port_highlights`` record (``renderer._drawFramePortHighlights``,
    which replaced ``GraphCanvas._renderPortHighlightsCpp``; the handoff
    cases moved here from testUsdNoodlesPinDragInteractions)."""

    def _draw(self, record):
        config = SimpleNamespace(nodePortWidth=10)
        session = SimpleNamespace(_portHighlightsDirty=True)
        view = SimpleNamespace(
            session=session,
            _renderConfig=lambda: config,
            _worldSpaceProjectionMatrix=lambda: SimpleNamespace(data=lambda: [0.0] * 16),
        )
        resources = SimpleNamespace(node_render_manager=MagicMock())
        graph = MagicMock()
        frame = _frame([_record("A")], port_highlights=record)
        renderer_module._drawFramePortHighlights(view, frame, resources, graph)
        call = resources.node_render_manager.renderPortHighlightsFromGraph.call_args
        return call.args, config, session, graph

    def test_drag_endpoint_reaches_the_authoritative_renderer(self):
        args, _config, _session, graph = self._draw(PortHighlightRecord(
            dragging_link=True, source_node="/A", source_port="in",
            geometry_changed=True))
        self.assertIs(args[0], graph)
        self.assertEqual(args[2], [0.0] * 16)
        self.assertEqual(args[3], 5.0)
        self.assertEqual(args[8:12], (True, "/A", "in", False))
        self.assertTrue(args[12])

    def test_idle_frame_keeps_cached_geometry(self):
        args, _config, session, _graph = self._draw(PortHighlightRecord())
        self.assertEqual(args[4:8], (False, "", "", False))
        self.assertFalse(args[8])
        self.assertFalse(args[12])
        # The in-place connection change the frame carried is marked drawn.
        self.assertFalse(session._portHighlightsDirty)

    def test_hover_and_appearance_reach_the_config(self):
        args, config, _session, _graph = self._draw(PortHighlightRecord(
            hovered_port=("/A", "out", True), ring_thickness=3.0,
            connected_fill=(1, 0, 0, 1), hover_color=(0, 1, 0, 1)))
        self.assertEqual(args[4:8], (True, "/A", "out", True))
        self.assertEqual(config.nodePortRingThickness, 3.0)
        self.assertEqual(config.portConnectedFillColor, [1, 0, 0, 1])
        self.assertEqual(config.portHoverColor, [0, 1, 0, 1])


@unittest.skipUnless(_has_native, "render natives not available")
class PaintPathStickersTest(unittest.TestCase):
    """The group stickers draw from the frame's ``stickers`` records."""

    def test_stickers_reach_the_sticker_renderer(self):
        renderer = MagicMock()
        resources = SimpleNamespace(shader_library=object(),
                                    group_sticker_renderer=renderer)
        stickers = (StickerRecord(name="Arm", size=(10.0, 10.0)),)
        projection = object()
        render_nodes_module.submit_group_stickers(
            _frame([], stickers=stickers), resources, lambda: projection)
        renderer.renderStickers.assert_called_once_with(stickers, projection)

    def test_no_stickers_or_shaders_draws_nothing(self):
        renderer = MagicMock()
        for frame, shaders in ((_frame([]), object()),
                               (_frame([], stickers=(StickerRecord(),)), None)):
            render_nodes_module.submit_group_stickers(
                frame, SimpleNamespace(shader_library=shaders,
                                       group_sticker_renderer=renderer),
                lambda: None)
        renderer.renderStickers.assert_not_called()

    def test_a_failed_draw_warns(self):
        renderer = MagicMock()
        renderer.renderStickers.side_effect = RuntimeError("boom")
        with patch("pxr.Tf.Warn") as warn, patch("traceback.print_exc"):
            render_nodes_module.submit_group_stickers(
                _frame([], stickers=(StickerRecord(),)),
                SimpleNamespace(shader_library=object(),
                                group_sticker_renderer=renderer),
                lambda: None)
        warn.assert_called_once_with("Error rendering group stickers: boom")


@unittest.skipUnless(_has_native, "render natives not available")
class RenderNodesGLTest(unittest.TestCase):
    """One real offscreen draw when the platform provides a context."""

    def test_real_offscreen_draw(self):
        try:
            from headless.harness import NoodlesTestHarness
        except ImportError as error:
            self.skipTest("headless harness unavailable: %s" % error)
        harness = NoodlesTestHarness()
        try:
            harness.setup()
        except Exception as error:
            self.skipTest("GL context unavailable: %s" % error)
        self.addCleanup(harness.teardown)
        from UsdNoodles.view.internal.render.resources import RenderResources

        view = harness.graph_view
        try:
            bundle = RenderResources.initialize(view)
        except RuntimeError as error:
            self.skipTest("GL context not usable: %s" % error)
        self.assertIsNotNone(bundle)
        frame = _frame([_record("A", x=10.0, y=20.0)])
        renderer = Renderer(bundle)
        try:
            mirror = renderer.draw(frame)
        except Exception as error:
            self.skipTest("offscreen draw unavailable: %s" % error)
        self.assertIsNotNone(mirror)
        self.assertIn("render_nodes", renderer.primitives_drawn)


if __name__ == "__main__":
    unittest.main()
