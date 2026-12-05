"""Headless submissions from immutable link records."""
import unittest
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

from UsdNoodles.view.internal.render import links as render_links
from UsdNoodles.viewmodel import (
    Frame,
    LinkId,
    LinkRecord,
    TemporaryLinkRecord,
    Viewport,
)
from UsdNoodles.view.internal.render.renderer import Renderer, transforms_for_viewport


class TestRenderLinks(unittest.TestCase):
    def test_retained_frame_does_not_replace_current_mirror(self):
        renderer = Renderer()
        dangling = LinkRecord(link_id=LinkId(dangling_id='/missing'),
                              start=(3, 5), end=(33, 55), is_dangling=True)
        old = Frame(revision=1, links=(dangling,), dangling_links=(dangling,))
        current = Frame(revision=2)
        current_mirror = renderer.draw(current)
        old_mirror = renderer.draw(old)
        self.assertIsNot(old_mirror, current_mirror)
        self.assertEqual(old_mirror.getLinkCount(), 1)
        self.assertEqual(current_mirror.getLinkCount(), 0)
        self.assertIs(renderer.mirror, current_mirror)
        self.assertEqual(renderer.mirror_revision, 2)
        self.assertIs(renderer.hit_data, current.hit_candidates)

    def test_relationship_tip_and_hover_precedence(self):
        link = LinkRecord(start=(3, 5), end=(83, 55), is_relationship=True,
                          vertical_end_tangent=True, selected=True)
        manager = Mock()
        resources = SimpleNamespace(node_render_manager=manager)
        frame = Frame(viewport=Viewport(width=200, height=100, zoom=2),
                      links=(link, replace(link, end=(93, 65), hovered=True)))
        render_links.draw(frame, resources, None,
                          transforms_for_viewport(frame.viewport))
        selected, hovered = manager.renderEndpointTriangle.call_args_list
        self.assertEqual(selected.args[:2], (83, 55))
        self.assertLess(selected.args[3], 55)
        self.assertEqual(hovered.args[:2], (93, 65))
        self.assertNotEqual(selected.args[-1], hovered.args[-1])

    def test_dangling_indicator_without_adjacency(self):
        link = LinkRecord(link_id=LinkId(dangling_id='/missing'),
                          start=(3, 5), end=(33, 55), is_dangling=True)
        manager = Mock()
        resources = SimpleNamespace(node_render_manager=manager)
        frame = Frame(dangling_links=(link,))
        render_links.draw(frame, resources, None,
                          transforms_for_viewport(frame.viewport))
        self.assertEqual(manager.renderEndpointCircle.call_args.args[:3], (33, 55, 6))


def _relationship_to_prim(**fields):
    """A relationship link onto a whole prim (no target pin or property)."""
    values = dict(link_id=LinkId(source_id="/Constraint", source_pin="sources",
                                 target_id="/Driven", owner_property="sources",
                                 kind="relationship"),
                  start=(0, 0), end=(30, 18), is_relationship=True)
    values.update(fields)
    return LinkRecord(**values)


def _temporary_frame(end, start=(0, 0), snapped=False, zoom=1.0):
    link = LinkRecord(start=start, end=end, is_relationship=True)
    return Frame(viewport=Viewport(width=200, height=100, zoom=zoom),
                 temporary_link=TemporaryLinkRecord(link=link, snapped=snapped))


def _draw(frame, **resources):
    render_links.draw(frame, SimpleNamespace(**resources), Mock(),
                      transforms_for_viewport(frame.viewport))


class TestRelationshipArrowheads(unittest.TestCase):
    """Ported from the retired view-based ``_renderRelationshipArrowheads``
    and ``_relationshipArrowheadPoints`` cases (plan stage 6)."""

    def test_dangling_relationship_draws_no_arrowhead(self):
        manager = Mock()
        _draw(Frame(links=(_relationship_to_prim(is_dangling=True),)),
              node_render_manager=manager)
        manager.renderEndpointTriangle.assert_not_called()

    def test_prim_target_arrowhead_points_down_onto_the_prim(self):
        tip, base_a, base_b = render_links._arrow_points(
            (0.0, 0.0), (30.0, 18.0), True, 10.0, 8.0)
        self.assertEqual(tip, (30.0, 18.0))
        self.assertLess(base_a[1], tip[1])
        self.assertLess(base_b[1], tip[1])
        self.assertLess(base_a[0], tip[0])
        self.assertGreater(base_b[0], tip[0])

    def test_prim_target_link_draws_a_downward_triangle(self):
        manager = Mock()
        _draw(Frame(links=(_relationship_to_prim(),)), node_render_manager=manager)
        args = manager.renderEndpointTriangle.call_args.args
        self.assertEqual(args[:2], (30.0, 18.0))
        self.assertLess(args[3], 18.0)
        self.assertLess(args[5], 18.0)


class TestLinkPasses(unittest.TestCase):
    """Ported from the retired view-based ``paintLinks`` cases: the frame's
    links draw from the renderer's mirror, relationship links in their own
    pass with the relationship base colour."""

    def test_links_draw_from_the_mirror_in_attribute_and_relationship_passes(self):
        renderer = Mock()
        mirror = Mock()
        regular = LinkRecord(start=(0, 0), end=(10, 10))
        frame = Frame(links=(regular, _relationship_to_prim()))
        render_links.draw(frame, SimpleNamespace(link_renderer=renderer,
                                                 link_config=Mock()),
                          mirror, transforms_for_viewport(frame.viewport))
        relationship_color = list(frame.link_colors[3][:3])
        calls = renderer.renderLinksFromGraph.call_args_list
        self.assertEqual(len(calls), 4)
        self.assertTrue(all(call.args[0] is mirror for call in calls))
        relationship = [call for call in calls
                        if call.kwargs["relationshipOnly"] is True]
        self.assertEqual(len(relationship), 2)
        self.assertTrue(all(call.kwargs["baseColor"] == relationship_color
                            for call in relationship))
        renderer.renderLinks.assert_not_called()

    def test_configured_colours_reach_the_ribbons_and_arrowheads(self):
        renderer = Mock()
        manager = Mock()
        colors = ((0.1, 0.2, 0.3, 1.0), (0.2, 0.3, 0.4, 1.0), (0.3, 0.4, 0.5),
                  (0.4, 0.5, 0.6), (0.5, 0.6, 0.7, 1.0))
        frame = Frame(links=(LinkRecord(start=(0, 0), end=(10, 10)),
                             _relationship_to_prim()),
                      link_colors=colors)
        render_links.draw(frame, SimpleNamespace(link_renderer=renderer,
                                                 node_render_manager=manager,
                                                 link_config=Mock()),
                          Mock(), transforms_for_viewport(frame.viewport))
        for call in renderer.renderLinksFromGraph.call_args_list:
            self.assertEqual(call.kwargs["hoveredColor"], [0.1, 0.2, 0.3, 1.0])
            self.assertEqual(call.kwargs["selectedColor"], [0.2, 0.3, 0.4, 1.0])
            self.assertEqual(call.kwargs["highlightedColor"], [0.5, 0.6, 0.7])
            self.assertEqual(call.kwargs["baseColor"],
                             [0.4, 0.5, 0.6] if call.kwargs["relationshipOnly"]
                             else [0.3, 0.4, 0.5])
        # An RGB relationship colour still draws an opaque base arrowhead.
        self.assertEqual(manager.renderEndpointTriangle.call_args.args[-1],
                         [0.4, 0.5, 0.6, 1.0])


class TestTemporaryLink(unittest.TestCase):
    """Ported from the retired view-based ``_renderTemporaryLink`` cases."""

    def _wire_end(self, renderer):
        (native,), *_ = renderer.renderLinks.call_args.args
        return (native.end[0], native.end[1])

    def test_snapped_prim_target_noodle_stops_at_the_arrow_base(self):
        renderer = Mock()
        frame = _temporary_frame(end=(25.0, 100.0), snapped=True)
        _draw(frame, link_renderer=renderer, link_config=Mock())
        length = max(12.0 / max(frame.viewport.zoom, 1e-6), 4.0)
        self.assertEqual(self._wire_end(renderer), (25.0, 100.0 - length))
        self.assertEqual(frame.temporary_link.link.end, (25.0, 100.0))

    def test_unsnapped_noodle_follows_the_cursor(self):
        renderer = Mock()
        _draw(_temporary_frame(end=(40.0, 70.0)), link_renderer=renderer,
              link_config=Mock())
        self.assertEqual(self._wire_end(renderer), (40.0, 70.0))

    def test_snapped_triangle_faces_down_with_its_tip_on_the_prim_top(self):
        manager = Mock()
        _draw(_temporary_frame(end=(50.0, 30.0), start=(10.0, 10.0), snapped=True),
              node_render_manager=manager)
        args = manager.renderEndpointTriangle.call_args.args
        self.assertEqual(args[:2], (50.0, 30.0))
        self.assertGreater(args[1], args[3])
        self.assertGreater(args[1], args[5])

    def test_arrowhead_points_point_toward_tip(self):
        # Moved from testUsdNoodlesDualPins with arrowhead_points itself.
        tip, base_a, base_b = render_links.arrowhead_points(
            10.0,
            5.0,
            2.0,
            5.0,
            length=4.0,
            width=6.0,
        )

        self.assertGreater(tip[0], base_a[0])
        self.assertGreater(tip[0], base_b[0])

    def test_unsnapped_triangle_faces_the_drag_direction(self):
        for start, end, faces_right in (((10.0, 30.0), (50.0, 30.0), True),
                                        ((50.0, 30.0), (10.0, 30.0), False)):
            with self.subTest(faces_right=faces_right):
                manager = Mock()
                _draw(_temporary_frame(end=end, start=start),
                      node_render_manager=manager)
                manager.renderEndpointTriangle.assert_called_once()
                tip_x, _, base_a_x, _, base_b_x = (
                    manager.renderEndpointTriangle.call_args.args[:5])
                if faces_right:
                    self.assertGreater(tip_x, base_a_x)
                    self.assertGreater(tip_x, base_b_x)
                else:
                    self.assertLess(tip_x, base_a_x)
                    self.assertLess(tip_x, base_b_x)
