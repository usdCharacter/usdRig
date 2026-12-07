#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The render passes and their resources. Internal to view.

``renderer`` owns the native mirror and ``paintGL``; ``links``, ``nodes``,
``text``, ``overlays`` and ``hotbox`` are the passes; ``resources`` the GL
resources a canvas paints with; ``live_graph`` the graph the live native
passes read; ``text_renderer`` and ``icon_renderer`` the facades over the
native text and icon managers."""
