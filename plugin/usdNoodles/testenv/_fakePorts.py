#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Fake model ports for the suite.

Tests inject these instead of patching ``UsdNoodles.graphView.NoodlesConfig``
or shimming ``UsdNoodles.noodlesConfig`` in ``sys.modules``: NoodlesConfig
delegates to whatever SettingsPort is injected, and imports no Qt.
"""

import contextlib

from UsdNoodles.noodlesConfig import NoodlesConfig


class FakeSettings:
    """In-memory SettingsPort.

    *values* answers ``get``; a key it lacks answers the caller's default,
    or *every* when that is given (a port that answers one value for every
    key). ``set`` stores any key unless *known* limits the keys, and
    records each call. *source* is what ``NoodlesConfig.settings()`` hands
    the preference code (default: this port).
    """

    _NO_VALUE = object()

    def __init__(self, values=None, *, every=_NO_VALUE, known=None, source=None):
        self.values = dict(values or {})
        self._every = every
        self._known = None if known is None else set(known)
        self._source = source
        self.set_calls = []
        self.saves = 0

    def get(self, key, default=None):
        if key in self.values:
            return self.values[key]
        return default if self._every is self._NO_VALUE else self._every

    def set(self, key, value):
        self.set_calls.append((key, value))
        if self._known is not None and key not in self._known:
            return False
        self.values[key] = value
        return True

    def save(self):
        self.saves += 1

    def source(self):
        return self if self._source is None else self._source


@contextlib.contextmanager
def injected_settings(port):
    """Inject *port* (a SettingsPort, or None) into NoodlesConfig for the block."""
    previous = NoodlesConfig.inject(port)
    try:
        yield port
    finally:
        NoodlesConfig.inject(previous)
