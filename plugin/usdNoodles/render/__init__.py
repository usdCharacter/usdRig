#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

from UsdNoodles.native.core import Glyph  # noqa: F401
from UsdNoodles.native.render import (  # noqa: F401
    DefaultNodeRenderer,
    DummyContext,
    FontAtlas,
    GraffiNodeRenderer,
    GraphModel,
    GraphNodeRenderer,
    IconRenderManager,
    LinkData,
    LinkRenderManager,
    NodeData,
    NodeRenderManager,
    NodeTransformFrame,
    NodeVertex,
    NodeVertexCache,
    PortInfo,
    RenderProfiler,
    ShaderLibrary,
    StickerRenderer,
    TextRenderManager,
    VertexGenerator,
)

__all__ = [
    "DefaultNodeRenderer",
    "DummyContext",
    "FontAtlas",
    "Glyph",
    "GraffiNodeRenderer",
    "GraphModel",
    "GraphNodeRenderer",
    "IconRenderManager",
    "LinkData",
    "LinkRenderManager",
    "NODE_VERTEX_ATTRIB_LAYOUT",
    "NodeData",
    "NodeRenderManager",
    "NodeTransformFrame",
    "NodeVertex",
    "NodeVertexCache",
    "PortInfo",
    "RenderProfiler",
    "ShaderLibrary",
    "StickerRenderer",
    "TextRenderManager",
    "VertexGenerator",
]

NODE_VERTEX_ATTRIB_LAYOUT = [
    (0, 3, "GL_FLOAT", False, 48, 0),
    (1, 2, "GL_FLOAT", False, 48, 12),
    (2, 2, "GL_FLOAT", False, 48, 20),
    (3, 4, "GL_UNSIGNED_BYTE", True, 48, 28),
    (4, 1, "GL_FLOAT", False, 48, 32),
    (5, 4, "GL_UNSIGNED_BYTE", True, 48, 36),
    (6, 1, "GL_FLOAT", False, 48, 40),
    (7, 1, "GL_FLOAT", False, 48, 44),
]
