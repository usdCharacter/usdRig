#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Public surface of the usdNoodles view layer.

GraphCanvas and make_resources(): Qt widgets, GL resources and render passes. Imports the view model and native.render; never the model or pxr.Usd/Sdf.

Only the names in ``__all__`` are public; the package ``__init__`` re-exports
exactly them and everything else lives under ``internal/``.
tools/usdNoodlesApi.json records each exported name and its parameter names,
and tools/check_graphview_layers.py fails when the two drift apart. The list
grows as code moves in (see FORK.md and the restructuring plan).

``GraphCanvas`` is the Qt widget hosting one editor session: it maps Qt
events onto the session and paints. ``make_resources()`` makes the render
resources (renderers, render managers, profiler) a canvas paints with;
a host may make them and hand them to the canvas as ``resources``.
"""

from .internal.canvas import GraphCanvas
from .internal.resources import make_resources

__all__ = ["GraphCanvas", "make_resources"]
