#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Prim authoring, by subject: the writes the ``Editor``'s handlers make.

``activation`` (``active`` opinions), ``positions``
(``ui:nodegraph:node:pos``), ``prims`` (new prims and backdrops),
``rename`` (namespace edits), ``schemas`` (applied API schemas) and
``connections`` (link list ops). Exported as ``UsdNoodles.model.authoring``
for the code that still authors outside an intent until it moves into the
model or retires: ``NodeLibrary.create_node`` implementations (which the
``Create`` handler runs inside its transaction), ``NodeModel`` and the
legacy ``GraphView`` paths. tools/check_graphview_layers.py (R13) counts
every such use outside the model, and the count may only fall.
"""

from .activation import (
    ActivationEdit,
    activation_step,
    capture_activation,
    capture_activation_at,
    prune_activation_ancestors,
    replay_activation,
)
from .connections import prepare_connection, write_connection
from .positions import POSITION, POSITION_SCALE, PositionOpinion, write_node_position
from .prims import PrimAuthor
from .rename import (
    INVALID_NAME,
    NAME_TAKEN,
    REFUSED,
    RENAMED,
    UNCHANGED,
    prepare_rename,
    rename_prim,
    validate_new_name,
)
from .schemas import apply_named, apply_to_prim, remove_from_prim
from ..journal import journal_layer, set_spec_field

__all__ = [
    "ActivationEdit",
    "INVALID_NAME",
    "NAME_TAKEN",
    "POSITION",
    "POSITION_SCALE",
    "PositionOpinion",
    "PrimAuthor",
    "REFUSED",
    "RENAMED",
    "UNCHANGED",
    "activation_step",
    "apply_named",
    "apply_to_prim",
    "capture_activation",
    "capture_activation_at",
    "journal_layer",
    "prepare_connection",
    "prepare_rename",
    "prune_activation_ancestors",
    "remove_from_prim",
    "rename_prim",
    "replay_activation",
    "set_spec_field",
    "validate_new_name",
    "write_connection",
    "write_node_position",
]
