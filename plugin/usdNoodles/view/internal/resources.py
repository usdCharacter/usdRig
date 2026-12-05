#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""``make_resources()``: the render resources one canvas paints with.

These are the renderers, render managers and profiler a ``GraphCanvas``
holds from construction; none needs a GL context yet (``initializeGL``
compiles their shaders and uploads their atlases later). A host may make
them itself and hand them to the canvas, or let the canvas make its own.
"""

from UsdNoodles.render import NodeRenderManager, NodeTransformFrame, RenderProfiler

from ...linkRenderer import LinkRenderer
from ...nodeGraph import createNodeRenderer
from .render.text_renderer import TextRenderer
from ...widgets import GroupStickerRenderer, StatusOverlay

# Frames the render profiler averages over.
_PROFILER_WINDOW = 60


class RenderResources:
    """The canvas' renderers, render managers and profiler."""

    __slots__ = (
        "link_renderer", "text_renderer", "status_overlay", "default_renderer",
        "profiler", "node_render_manager", "node_transform_frame",
        "group_sticker_renderer",
    )

    def __init__(self, **resources):
        for name in self.__slots__:
            setattr(self, name, resources.pop(name))
        if resources:
            raise TypeError(f"unknown render resources: {sorted(resources)}")


def make_resources():
    """New render resources for one canvas, in the order the canvas made them."""
    return RenderResources(
        link_renderer=LinkRenderer(),
        text_renderer=TextRenderer(),
        status_overlay=StatusOverlay(),
        default_renderer=createNodeRenderer("default"),
        profiler=RenderProfiler(_PROFILER_WINDOW),
        node_render_manager=NodeRenderManager(),
        node_transform_frame=NodeTransformFrame(),
        group_sticker_renderer=GroupStickerRenderer(),
    )
