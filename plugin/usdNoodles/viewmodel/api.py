#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Public surface of the usdNoodles view-model layer.

GraphEditorViewModel, input events, Frame records, Region and TextMetrics. Imports the model and native.core; no Qt, OpenGL, pxr.Usdviewq or USD writes.

Only the names in ``__all__`` are public; the package ``__init__`` re-exports
exactly them and everything else lives under ``internal/``.
tools/usdNoodlesApi.json records each exported name and its parameter names,
and tools/check_graphview_layers.py fails when the two drift apart. The list
is empty until code moves in (see FORK.md and the restructuring plan).
"""

__all__ = []
