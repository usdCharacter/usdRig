#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The noodles OpenGL render managers, text layout and vertex generation.

The facade over the ``_noodlesRender`` extension. Its functions take the
core types (NodeData, GraphModel, RenderConfig, ...) whose Python classes
``_noodlesCore`` registers, so the core facade is imported first. This is
the only module that imports the extension.
"""

# Imported for its side effect: _noodlesCore registers the core types.
from . import core
# The graph types the render bindings read and the renderer's mirror is
# made of. The view builds that mirror and may import only this facade of
# native, so these three core types are part of the render surface too.
from .core import GraphModel, LinkData, NodeData
from ._noodlesRender import (
    DefaultNodeRenderer,
    DummyContext,
    FontAtlas,
    GLSLProgram,
    GraffiNodeRenderer,
    GraphNodeRenderer,
    IconRenderManager,
    LinkRenderManager,
    NodeRenderManager,
    NodeTransformFrame,
    NodeVertex,
    NodeVertexCache,
    PortInfo,
    RenderProfiler,
    ShaderLibrary,
    StickerRenderer,
    TextLayout,
    TextRenderManager,
    TextVertexResult,
    VertexGenerator,
)

del core

__all__ = [
    "DefaultNodeRenderer",
    "DummyContext",
    "FontAtlas",
    "GLSLProgram",
    "GraffiNodeRenderer",
    "GraphModel",
    "GraphNodeRenderer",
    "IconRenderManager",
    "LinkData",
    "LinkRenderManager",
    "NodeData",
    "NodeRenderManager",
    "NodeTransformFrame",
    "NodeVertex",
    "NodeVertexCache",
    "PortInfo",
    "RenderProfiler",
    "ShaderLibrary",
    "StickerRenderer",
    "TextLayout",
    "TextRenderManager",
    "TextVertexResult",
    "VertexGenerator",
]
