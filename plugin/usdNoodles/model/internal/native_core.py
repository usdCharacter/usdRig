#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The native.core names the model uses, imported in one place.

The model layer may import ``UsdNoodles.native.core`` (which links no
OpenGL), but its records, keys, deltas and document are plain Python and
stay importable without the extension, so a checkout without a build can
still run the headless model suite. Each name below is None when
``_noodlesCore`` is not importable; the code that needs one says so where
it uses it (a graph state cannot wrap an index it cannot recognise, and a
population pass cannot make links).
"""

try:
    from UsdNoodles.native.core import LinkData, LinkGeometry, SpatialIndex
except ImportError:  # the extension is not built here
    LinkData = None
    LinkGeometry = None
    SpatialIndex = None

AVAILABLE = SpatialIndex is not None
