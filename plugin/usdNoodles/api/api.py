#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Public surface of the usdNoodles host-neutral API layer.

EditorSession, open_editor, intents, NodeLibrary and the port protocols. Composes the model, view-model and view surfaces from injected ports.

Only the names in ``__all__`` are public; the package ``__init__`` re-exports
exactly them and everything else lives under ``internal/``.
tools/usdNoodlesApi.json records each exported name and its parameter names,
and tools/check_graphview_layers.py fails when the two drift apart. The list
grows as code moves in (see FORK.md and the restructuring plan).

``EditorSession`` is one editor's host-neutral state and operations: the
view model, the graph, the editor, the host ports and the graph handlers,
reaching its canvas only through ``CANVAS_PORT``. ``open_editor(parent,
settings)`` composes one: it returns the ``GraphCanvas`` a host embeds,
whose ``session`` is the editor's ``EditorSession``.
"""

from .internal.compose import open_editor
from .internal.session import EditorSession

__all__ = ["EditorSession", "open_editor"]
