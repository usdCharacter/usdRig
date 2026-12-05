#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Prim authoring, by subject: the writes the ``Editor``'s handlers make.

``activation`` (``active`` opinions), ``positions``
(``ui:nodegraph:node:pos``), ``expansion`` (a node's title fold),
``prims`` (new prims from a library's ``NodeSpec``, and backdrops),
``rename`` (namespace edits), ``schemas`` (applied API schemas),
``connections`` (link list ops) and ``values`` (inline value cells and a
value drag's preview). Exported as ``UsdNoodles.model.authoring`` for
tests; nothing outside the model authors through it, and
tools/check_graphview_layers.py (R13) fails any code outside the model
that does.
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
from .expansion import EXPANSION_STATE, can_author_expansion, write_expansion_state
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
from .values import (
    ValuePreview,
    ValuePreviewOpinion,
    read_value_opinion,
    set_value_opinion,
    write_value,
)
from ..journal import journal_layer, set_spec_field

__all__ = [
    "ActivationEdit",
    "EXPANSION_STATE",
    "INVALID_NAME",
    "NAME_TAKEN",
    "POSITION",
    "POSITION_SCALE",
    "PositionOpinion",
    "PrimAuthor",
    "REFUSED",
    "RENAMED",
    "UNCHANGED",
    "ValuePreview",
    "ValuePreviewOpinion",
    "activation_step",
    "apply_named",
    "apply_to_prim",
    "can_author_expansion",
    "capture_activation",
    "capture_activation_at",
    "journal_layer",
    "prepare_connection",
    "prepare_rename",
    "prune_activation_ancestors",
    "read_value_opinion",
    "remove_from_prim",
    "rename_prim",
    "replay_activation",
    "set_spec_field",
    "set_value_opinion",
    "validate_new_name",
    "write_connection",
    "write_expansion_state",
    "write_node_position",
    "write_value",
]
