#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#
"""The old GraphView names of everything its session owns.

``bind_compat`` installs, for each name an ``EditorSession`` owns, a
descriptor on the widget class that reads, writes and deletes that name
on the widget's ``session``. Read on the class it answers the session
class' own member, so ``GraphView._gridPlaceNodes(stub, ...)`` still runs
the handler unbound. Plan stage 7 deletes this module once nothing uses
the widget names.
"""


class _SessionAttribute:
    """One session-owned name, reached on a widget through ``session``."""

    __slots__ = ("name", "owner")

    def __init__(self, name, owner):
        self.name = name
        self.owner = owner

    def __get__(self, widget, owner=None):
        if widget is None:
            return getattr(self.owner, self.name)
        return getattr(_session(widget, self.name), self.name)

    def __set__(self, widget, value):
        setattr(_session(widget, self.name), self.name, value)

    def __delete__(self, widget):
        delattr(_session(widget, self.name), self.name)


def _session(widget, name):
    session = vars(widget).get("session")
    if session is None:
        raise AttributeError(f"{type(widget).__name__}.{name}: no session yet")
    return session


def bind_compat(cls, session_cls):
    """Forward every name ``session_cls`` owns from ``cls`` to its session."""
    for name in session_cls.owned_names():
        if any(name in vars(klass) for klass in cls.__mro__):
            raise TypeError(f"{cls.__name__}.{name} already exists; a session "
                            "name may not shadow a widget member")
        setattr(cls, name, _SessionAttribute(name, session_cls))
    return cls
