#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The link pass: ribbons, relationship arrowheads, dangling indicators and
the drag preview, drawn from a ``Frame``.

The view-based adapters (``paintLinks``, ``_renderRelationshipArrowheads``,
``_renderDanglingIndicators``, ``_renderTemporaryLink`` and
``_relationshipArrowheadPoints``) retired in plan stage 6; the paint
callback has drawn links from the frame since stage 5.
``arrowhead_points`` moved here from ``pinUtils``: it is the pass's own
geometry, not a pin rule.
"""

import math
from dataclasses import replace

from UsdNoodles.render import LinkData

from ....linkRenderer import sampleLinkCurve
from .live_graph import populate_link
from .text import _Projection


def arrowhead_points(
    tip_x: float,
    tip_y: float,
    prev_x: float,
    prev_y: float,
    *,
    length: float,
    width: float,
) -> tuple[tuple[float, float], tuple[float, float], tuple[float, float]]:
    """Return a filled arrowhead triangle pointing from ``prev`` to ``tip``."""
    dir_x = tip_x - prev_x
    dir_y = tip_y - prev_y
    magnitude = math.hypot(dir_x, dir_y)
    if magnitude <= 1e-6:
        unit_x, unit_y = 1.0, 0.0
    else:
        unit_x = dir_x / magnitude
        unit_y = dir_y / magnitude

    perp_x = -unit_y
    perp_y = unit_x
    base_center_x = tip_x - unit_x * length
    base_center_y = tip_y - unit_y * length
    half_width = width * 0.5

    return (
        (tip_x, tip_y),
        (base_center_x + perp_x * half_width, base_center_y + perp_y * half_width),
        (base_center_x - perp_x * half_width, base_center_y - perp_y * half_width),
    )


def _arrow_points(start, end, vertical, length, width):
    tip = tuple(end)
    if vertical:
        previous = (tip[0], tip[1] - length)
    else:
        curve = sampleLinkCurve(tuple(start), tip, 20)
        if len(curve) < 2:
            return None
        previous = tuple(curve[-2])
    return arrowhead_points(*tip, *previous, length=length, width=width)


def draw(frame, resources, mirror, transforms):
    """Draw ribbons first, then endpoint affordances and the drag preview."""
    renderer = getattr(resources, 'link_renderer', None)
    manager = getattr(resources, 'node_render_manager', None)
    config = getattr(resources, 'link_config', None)
    if renderer is not None and config is None:
        from ....nodeGraph import build_render_config

        config = build_render_config()
    viewport = frame.viewport
    projection = _Projection(transforms.world)
    args = (projection, viewport.zoom, viewport.pan_x, viewport.pan_y,
            viewport.width, viewport.height, config)
    hovered, selected, attribute, relationship, highlighted = frame.link_colors
    if frame.draw_links:
        if renderer is not None and mirror is not None and frame.links:
            for draw_selected, dimming in ((True, 0.3), (False, 1.0)):
                for rel, color in ((False, attribute), (True, relationship)):
                    renderer.renderLinksFromGraph(
                        mirror, *args, relationshipOnly=rel, dimming=dimming,
                        drawSelected=draw_selected, hoveredColor=list(hovered),
                        selectedColor=list(selected), baseColor=list(color[:3]),
                        highlightedColor=list(highlighted[:3]), cacheKey=int(rel),
                    )
        if manager is not None:
            for link in frame.links:
                if not link.is_relationship or link.is_dangling:
                    continue
                length = max(10.0 / max(viewport.zoom, 1e-6), 2.0)
                width = max(8.0 / max(viewport.zoom, 1e-6), 2.0)
                points = _arrow_points(link.start, link.end, not link.link_id.target_pin and not link.target_property,
                                       length, width)
                # The base arrowhead is opaque whatever alpha (or none) the
                # configured relationship colour has, as the ribbon's is.
                color = (hovered if link.hovered else selected if link.selected
                         else (*relationship[:3], 1.0))
                _triangle(manager, projection, points, color)
            for link in frame.dangling_links:
                color = ((0.85, 0.90, 0.95, 1.0)
                         if frame.dangling_hover >= 0 and link.index == frame.dangling_hover
                         else (0.55, 0.57, 0.60, 0.85))
                manager.renderEndpointCircle(*link.end, 6.0, 0.0, projection.data(),
                                             list(color), list(color), 0.0)

    temp = frame.temporary_link
    if temp is None:
        return
    link = temp.link
    anchor, end = (link.start, link.end) if temp.free_at_end else (link.end, link.start)
    length = max(12.0 / max(viewport.zoom, 1e-6), 4.0)
    width = max(10.0 / max(viewport.zoom, 1e-6), 3.0)
    if renderer is not None:
        wire = link
        if temp.snapped:
            inset = (end[0], end[1] - length)
            wire = replace(link, end=inset) if temp.free_at_end else replace(link, start=inset)
        native = LinkData()
        populate_link(native, wire)
        renderer.renderLinks([native], *args, baseColor=list(temp.color),
                             hoveredColor=list(hovered), selectedColor=list(selected), cacheKey=2)
    if manager is None:
        return
    color = (*temp.color, 1.0)
    if link.is_relationship:
        if temp.snapped:
            tip, previous = end, (end[0], end[1] - length)
        else:
            sign = 1 if end[0] > anchor[0] else -1
            tip = (end[0] + sign * length * 0.5, end[1])
            previous = (tip[0] - sign * length, tip[1])
        _triangle(manager, projection, arrowhead_points(*tip, *previous, length=length, width=width), color)
    else:
        manager.renderEndpointCircle(*end, temp.radius, 0.0, projection.data(),
                                     list(color), [*(c * 0.7 for c in temp.color), 1.0],
                                     temp.stroke_width)


def _triangle(manager, projection, points, color):
    if points and len(points) == 3:
        manager.renderEndpointTriangle(*(v for point in points for v in point),
                                       0.0, projection.data(), list(color))
