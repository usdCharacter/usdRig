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

Then the graph (plan stage 3): ``LinkKey``, the ``GraphModelState`` that
every graph mutation enters through as a ``GraphDelta`` of ops, the
``ChangeSet`` it publishes per commit, and its read side, a
``GraphDocument`` of plain node, pin, link and group records. Population
and reconciliation read a stage and return deltas for the caller to apply.

Then the one write path (plan stage 4): ``intents`` (the payloads and the
``CommandRegistry``), the ``Editor`` that turns each editing intent into a
journaled, recorded USD edit, the ``EditObserver`` port a host implements
to follow those edits on a canvas, and the ``Journal`` observers register
inverses on. ``authoring`` holds the writes themselves; code outside the
model that still calls it is counted by R13 and may only shrink.

``stage_source`` (plan stage 6) is the stage lifecycle service: the
``StageSync`` that gates notices and reloads by epoch and owner thread,
and the records (``BeginReload``, ``Load``, ``Remove``, ...) it publishes.
``value_cell`` (plan stage 6) is the inline value cells' geometry: pure
numbers that node sizing, picking and drawing share.
``node_ops`` holds every in-place change to a live graph node (re-key
after a namespace move, position, draw order, selected flag, drag and
fold state, cached reads): the view model asks the model for these
instead of assigning node fields, and the layer checker counts any
assignment left under ``viewmodel/``.
"""

from .internal.document import (
    GraphDocument,
    GroupRecord,
    LinkRecord,
    NodeRecord,
    PinRecord,
)
from .internal.edit import authoring, intents
from .internal.edit.editor import EditObserver, Editor
from .internal.edit.journal import Journal
from .internal.keys import KIND_ATTRIBUTE, KIND_RELATIONSHIP, LinkKey, link_key_for
from .internal.ports import (
    EditTargetPort,
    HistoryPort,
    SelectionSink,
    SettingsPort,
    StagePort,
)
from .internal.state import (
    ChangeSet,
    GraphDelta,
    GraphDeltaError,
    GraphModelState,
    InsertLink,
    InsertNode,
    MoveNodes,
    RemoveLink,
    RemoveNode,
    Replace,
    UpdateLink,
    UpdateNode,
)
from .internal.usd.populate.reconcile import stale_nodes_delta
from .internal.usd.populate.stage import append_collected_links, populate_stage
from .internal.usd import stage_source
from .internal import node_ops, value_cell

__all__ = [
    "ChangeSet",
    "EditObserver",
    "EditTargetPort",
    "Editor",
    "GraphDelta",
    "GraphDeltaError",
    "GraphDocument",
    "GraphModelState",
    "GroupRecord",
    "HistoryPort",
    "InsertLink",
    "InsertNode",
    "Journal",
    "KIND_ATTRIBUTE",
    "KIND_RELATIONSHIP",
    "LinkKey",
    "LinkRecord",
    "MoveNodes",
    "NodeRecord",
    "PinRecord",
    "RemoveLink",
    "RemoveNode",
    "Replace",
    "SelectionSink",
    "SettingsPort",
    "StagePort",
    "UpdateLink",
    "UpdateNode",
    "append_collected_links",
    "authoring",
    "intents",
    "link_key_for",
    "node_ops",
    "populate_stage",
    "stage_source",
    "stale_nodes_delta",
    "value_cell",
]
