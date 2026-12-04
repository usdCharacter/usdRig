#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Public surface of the usdNoodles model layer.

Graph document and records, change sets, intents, the Editor, ports and LinkKey. Imports native.core only; no Qt, OpenGL or pxr.Usdviewq.

Only the names in ``__all__`` are public; the package ``__init__`` re-exports
exactly them and everything else lives under ``internal/``.
tools/usdNoodlesApi.json records each exported name and its parameter names,
and tools/check_graphview_layers.py fails when the two drift apart.

The ports come first: the protocols the host implements (host/usdview/ holds
the usdview adapters) and tests fake, so the model never reaches for usdview.
"""

from .internal.ports import EditTargetPort, HistoryPort, SelectionSink, SettingsPort

__all__ = ["EditTargetPort", "HistoryPort", "SelectionSink", "SettingsPort"]
