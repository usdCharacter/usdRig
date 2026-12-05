// Copyright (c) Meta Platforms, Inc. and affiliates.
// Licensed under the terms set forth in the LICENSE.txt file available
// in plugin/usdNoodles/ in this repository.
#include "pxr/base/tf/pyModule.h"
#include "pxr/pxr.h"

PXR_NAMESPACE_USING_DIRECTIVE

// _noodlesRender: the OpenGL render managers, text layout, vertex
// generation and vertex cache. Its functions take the _noodlesCore types
// (NodeData, GraphModel, RenderConfig, ...) whose Python classes
// _noodlesCore registers, so UsdNoodles.native.render imports the core
// facade first; it is this module's only importer.
TF_WRAP_MODULE {
  TF_WRAP(Rendering);
  TF_WRAP(TextLayout);
  TF_WRAP(VertexCache);
  TF_WRAP(RenderManagers);
}
