#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#


"""Connection edits on a real stage through the model's ``Editor``.

Node libraries resolve a connection's endpoints (``_resolve_attr``,
``_resolve_endpoint_path``, ``prepare_connection_removal``); the ``Editor``
authors it as a ``Connect`` or ``Disconnect`` intent. These helpers drive
that path without a canvas: the observer has no links to reorder and
nothing to redraw, and the history step goes to a list.

The leading underscore keeps this module out of ``-p "test*.py"`` discovery;
testenv/sitecustomize.py keeps the directory importable.
"""

from __future__ import annotations

from contextlib import nullcontext

from UsdNoodles.model import Editor, intents


class _Observer:
    """The ``EditObserver`` half a connection edit uses."""

    def __init__(self, stage):
        self._stage = stage

    def stage(self):
        return self._stage

    def suppressed(self):
        return nullcontext()

    def link_order(self):
        return ()

    def connections_changed(self, order=()):
        pass


def connection_editor(stage, library, recorded=None):
    """An ``Editor`` on *stage* whose prims are all handled by *library*."""
    observer = _Observer(stage)
    history = recorded if recorded is not None else []
    return Editor(
        stage=lambda: stage,
        observer=lambda: observer,
        record=lambda _stage, description, _replay: history.append(description),
        library_for=lambda prim: library,
    )


def endpoints(source, source_port, target, target_port,
              source_property_name="", target_property_name=""):
    return intents.LinkEndpoints(source, source_port, target, target_port,
                                 source_property_name, target_property_name)


def connect(stage, library, *args, **kwargs):
    """Author one connection; raises when the endpoints do not resolve."""
    return connection_editor(stage, library).execute(
        intents.Connect(endpoints(*args, **kwargs)))


def disconnect(stage, library, *args, **kwargs):
    """Remove one connection; raises when USD does not hold it."""
    return connection_editor(stage, library).execute(
        intents.Disconnect(endpoints(*args, **kwargs)))
