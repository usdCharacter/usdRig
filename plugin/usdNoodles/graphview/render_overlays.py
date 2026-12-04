#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The status and marquee overlay passes, drawn from a ``Frame``.

The view-based ``paintStatusOverlay`` and ``paintMarquee`` retired in plan
stage 6.
"""

from types import SimpleNamespace

from ..constants import MAX_RENDER_DEPTH
from ..widgets.statusOverlay import StatusOverlay
from ..widgets.valueCell import Rect, append_quad
from UsdNoodles.viewmodel import find_node
from .render_text import _Projection, _submit_quads, _vertex_class


def draw(frame, resources, mirror, transforms):
    draw_status(frame, resources, transforms)
    draw_marquee(frame, resources, transforms)


def draw_status(frame, resources, transforms):
    text = getattr(resources, "text_renderer", None)
    if text is None or not frame.overlay.status_node_id:
        return
    node = find_node(frame, frame.overlay.status_node_id)
    if node is None:
        return
    StatusOverlay().render(
        SimpleNamespace(name=node.title, type=node.node_type), text, _vertex_class(),
        lambda vertices, projection, radius, stroke, **_: _submit_quads(
            resources, vertices, projection, radius, stroke),
        _Projection(transforms.screen), frame.viewport.height, MAX_RENDER_DEPTH,
    )


def draw_marquee(frame, resources, transforms):
    rect = frame.overlay.marquee_rect
    if rect is None or rect[2] - rect[0] < 1.0 or rect[3] - rect[1] < 1.0:
        return
    vertices = []
    append_quad(vertices, _vertex_class(), Rect(*rect), MAX_RENDER_DEPTH - 1.0,
                (100 / 255, 150 / 255, 1.0, 80 / 255))
    _submit_quads(resources, vertices, _Projection(transforms.world), 0.0,
                  (150 / 255, 200 / 255, 1.0, 180 / 255))
