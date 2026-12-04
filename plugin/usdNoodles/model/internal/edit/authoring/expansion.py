#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""A node's title fold: ``ui:nodegraph:node:expansionState``."""

from pxr import Tf

try:
    from pxr import UsdUI
except ImportError:
    UsdUI = None

EXPANSION_STATE = "ui:nodegraph:node:expansionState"


def can_author_expansion(prim):
    """Whether *prim* can take an expansion opinion at all.

    An expired prim (undo, delete) and an instance proxy cannot; bulk
    authoring must skip them rather than abort, as positions do.
    """
    return bool(prim and prim.IsValid() and not prim.IsInstanceProxy())


def write_expansion_state(prim, collapsed):
    """Author ``closed`` or ``open`` on *prim* at the stage's edit target.

    Never raises: a refused write is reported with ``Tf.Warn`` and costs
    only the persisted state. Answers whether the state was authored.
    """
    path = prim.GetPath()
    state = "closed" if collapsed else "open"
    try:
        api = UsdUI.NodeGraphNodeAPI(prim)
        attr = api.GetExpansionStateAttr()
        if not attr or not attr.IsValid():
            attr = api.CreateExpansionStateAttr()
        # An attribute carrying an empty property name throws from its
        # own truth test as readily as from Set(), so every check here
        # has to stay inside the guard rather than in front of it.
        if not attr or not attr.IsValid() or not attr.GetName():
            Tf.Warn(
                "usdNoodles: could not author "
                "ui:nodegraph:node:expansionState on %s; the fold is "
                "not persisted" % path
            )
            return False
        attr.Set(state)
    except (Tf.ErrorException, RuntimeError) as e:
        Tf.Warn(
            "usdNoodles: authoring ui:nodegraph:node:expansionState on "
            "%s failed, so the fold is not persisted: %s" % (path, e)
        )
        return False
    return True
