#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""``SessionView``: the view's surface onto its session forwards late.

Each member must behave exactly as the ``view.session._name`` spelling it
replaced: read and written at the moment of use, a patched session
method seen, a missing name falling back under ``getattr``/``hasattr``,
and the pxr helpers read from pxr when used.
Runs without Qt, OpenGL or the native extension.
"""

import unittest
from types import SimpleNamespace
from unittest.mock import patch

from pxr import Gf

from UsdNoodles.viewmodel import SessionView


class _Session:
    def __init__(self):
        self._mungState = None
        self.calls = []

    def _setZoom(self, zoom, focus=None):
        self.calls.append((zoom, focus))
        return zoom


class SessionViewTest(unittest.TestCase):
    def test_state_reads_and_writes_the_session_name(self):
        session = _Session()
        surface = SessionView(session)
        self.assertIsNone(surface.mung_state)
        surface.mung_state = {"nodeId": "/A"}
        self.assertEqual(session._mungState, {"nodeId": "/A"})
        session._mungState = None
        self.assertIsNone(surface.mung_state)
        self.assertIs(surface.session, session)

    def test_missing_state_falls_back_like_getattr_did(self):
        surface = SessionView(SimpleNamespace())
        self.assertEqual(getattr(surface, "mung_state", "fallback"), "fallback")
        self.assertFalse(hasattr(surface, "value_hover"))

    def test_operations_call_the_session_handler_at_call_time(self):
        session = _Session()
        surface = SessionView(session)
        self.assertEqual(surface.set_zoom(2.0, focus=(1, 1)), 2.0)
        self.assertEqual(session.calls, [(2.0, (1, 1))])
        with patch.object(session, "_setZoom", return_value="patched") as patched:
            self.assertEqual(surface.set_zoom(3.0), "patched")
        patched.assert_called_once_with(3.0)

    def test_callbacks_are_the_session_bound_methods(self):
        session = _Session()
        session._autoLayoutNodes = lambda: "laid out"
        self.assertEqual(SessionView(session).auto_layout_nodes(), "laid out")

    def test_view_model_state_reads_and_writes_the_view_model(self):
        session = SimpleNamespace(viewModel=SimpleNamespace(
            display=SimpleNamespace(draw_links=True, draw_nodes=True, draw_text=True),
            edit=SimpleNamespace(value_error=False)))
        surface = SessionView(session)
        surface.draw_links = False
        self.assertFalse(session.viewModel.display.draw_links)
        session.viewModel.edit.value_error = True
        self.assertTrue(surface.value_edit_error)
        self.assertTrue(surface.draw_text)
        # A stand-in without a view model falls back under getattr.
        self.assertTrue(getattr(SessionView(SimpleNamespace()), "draw_links", True))

    def test_pxr_helpers_are_read_when_used(self):
        self.assertEqual(SessionView.world_point(1, 2), Gf.Vec2d(1, 2))
        with patch("pxr.Tf.Warn") as warn, patch("pxr.Tf.Status") as status:
            SessionView.warn("careful")
            SessionView.status("done")
        warn.assert_called_once_with("careful")
        status.assert_called_once_with("done")


if __name__ == "__main__":
    unittest.main()
