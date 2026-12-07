// Copyright (c) Meta Platforms, Inc. and affiliates.
// Licensed under the terms set forth in the LICENSE.txt file available
// in plugin/usdNoodles/ in this repository.
#include "pxr/base/tf/pyModule.h"
#include "pxr/pxr.h"

PXR_NAMESPACE_USING_DIRECTIVE

// _noodlesCore: the noodles data types, layout, spatial index and link
// geometry. Nothing it wraps touches OpenGL; UsdNoodles.native.core is its
// only importer.
TF_WRAP_MODULE {
  TF_WRAP(NodeData);
  TF_WRAP(GraphLayout);
  TF_WRAP(Spatial);
  TF_WRAP(LinkGeometry);
}
