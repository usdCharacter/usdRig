#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Compose one noodle editor: an ``EditorSession`` hosted by a ``GraphCanvas``.

``open_editor`` makes the canvas (``UsdNoodles.view``) and, once the widget
exists, the session it hosts, from ``NoodlesConfig`` and the view model's
native helpers. The host embeds the returned canvas and reaches the
session as ``canvas.session``.
"""

from UsdNoodles.view import GraphCanvas
from UsdNoodles.viewmodel import session_natives

from ...nodeGraph import subscribe_edit_target_warning
from ...noodlesConfig import NoodlesConfig
from .session import EditorSession


def _config():
    return NoodlesConfig


def open_editor(parent=None, settings=None):
    """A new editor canvas under *parent*; its session is ``.session``.

    *settings* is the host's SettingsPort; when given, ``NoodlesConfig``
    reads through it from now on.
    """

    def make_session(canvas):
        if settings is not None:
            _config().initialize(settings)
        session = EditorSession(canvas, _config, **session_natives())
        subscribe_edit_target_warning(canvas._showWarningPopup)
        return session

    return GraphCanvas(parent, config=_config, make_session=make_session)
