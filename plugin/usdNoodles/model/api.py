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
"""

from .internal.document import (
    GraphDocument,
    GroupRecord,
    LinkRecord,
    NodeRecord,
    PinRecord,
)
from .internal.keys import KIND_ATTRIBUTE, KIND_RELATIONSHIP, LinkKey, link_key_for
from .internal.ports import EditTargetPort, HistoryPort, SelectionSink, SettingsPort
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

__all__ = [
    "ChangeSet",
    "EditTargetPort",
    "GraphDelta",
    "GraphDeltaError",
    "GraphDocument",
    "GraphModelState",
    "GroupRecord",
    "HistoryPort",
    "InsertLink",
    "InsertNode",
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
    "UpdateLink",
    "UpdateNode",
    "append_collected_links",
    "link_key_for",
    "populate_stage",
    "stale_nodes_delta",
]
