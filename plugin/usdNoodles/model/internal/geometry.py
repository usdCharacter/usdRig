#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""World-space bounds the graph state keys its spatial index on.

The same numbers ``linkRenderer.computeLinkCurveBounds`` gives (the graph
state used to call it), computed here from ``native.core`` alone so the
model does not import the renderer. Both go to the one C++
``LinkGeometry::computeLinkCurveBounds``; keep the curve classification
below in step with ``linkRenderer._uses_prim_target_relationship_curve``
until the pick path moves to the view model (plan stage 5).
"""

from pxr import Gf

from . import native_core

# Samples along the shaped curve; linkRenderer._NUM_CURVE_SAMPLES.
CURVE_SAMPLES = 20
# Margin the spatial index pads link bounds with.
LINK_BOUNDS_MARGIN = 20.0


def uses_prim_target_relationship_curve(link):
    """Whether ``link`` draws the vertical-ended whole-prim target curve."""
    return (
        bool(getattr(link, "is_relationship_link", False))
        and bool(str(getattr(link, "targetNodeId", "")))
        and not str(getattr(link, "targetPort", ""))
        and not str(getattr(link, "targetPropertyName", ""))
    )


def link_curve_bounds(link, num_samples=CURVE_SAMPLES, margin=0.0):
    """Conservative world-space bounds of a link's shaped curve, plus ``margin``.

    Covers the backward S-bow that extends past the straight start/end box.
    Returns a ``Gf.Range2d``. Needs the native core.
    """
    if native_core.LinkGeometry is None:
        raise RuntimeError(
            "link bounds need UsdNoodles.native.core, which is not built"
        )
    bounds = native_core.LinkGeometry.computeLinkCurveBounds(
        Gf.Vec2d(link.start[0], link.start[1]),
        Gf.Vec2d(link.end[0], link.end[1]),
        num_samples,
        uses_prim_target_relationship_curve(link),
    )
    if not margin:
        return bounds
    return Gf.Range2d(
        Gf.Vec2d(bounds.GetMin()[0] - margin, bounds.GetMin()[1] - margin),
        Gf.Vec2d(bounds.GetMax()[0] + margin, bounds.GetMax()[1] + margin),
    )


def node_bounds(node):
    """World-space rectangle of ``node`` (position to position + size)."""
    return Gf.Range2d(
        Gf.Vec2d(node.position),
        Gf.Vec2d(node.position + node.size),
    )
