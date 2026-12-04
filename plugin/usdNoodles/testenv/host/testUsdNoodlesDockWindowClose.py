#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#


"""
Closing the usdview dock tears the graph's stage sync down.

The dock window is the usdview adapter's; the case drives it against a real
in-memory Usd.Stage and a stub usdviewApi. Only OpenUSD and the Qt bridge are
optional here: the editor module is product code, so an ImportError from it
is a broken staged package and fails the run instead of skipping the case.
(Moved from testUsdNoodlesStageSync.py with the editor into the host layer.)
"""

import os
import unittest
from unittest.mock import patch

try:
    from pxr import Usd, UsdGeom

    _has_usd = True
except ImportError as error:  # pragma: no cover - OpenUSD not installed
    print("OpenUSD imports failed: %s" % error)
    _has_usd = False

if _has_usd:
    from UsdNoodles.graphview import stage_adapter

# The Qt bridge is the only optional piece here; the editor module that uses
# it is product code, so its import is not guarded -- a broken staged package
# fails the run instead of quietly skipping the dock coverage.
try:
    from pxr.Usdviewq.qt import QtCore, QtWidgets

    _has_qt = True
except ImportError as error:  # pragma: no cover - Qt bridge not installed
    print("Qt bridge imports failed: %s" % error)
    _has_qt = False

if _has_qt:
    from UsdNoodles.host.usdview.internal.editor import NoodlesEditorWindow

# A widget needs a live QApplication for its whole life. The headless harness
# drops its app when the GL check fails, and Qt then aborts on the next widget
# while QApplication.instance() still hands back the dead wrapper. Holding one
# from import keeps every widget test in the file on a live app.
_dock_app = None
if _has_qt:
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    _dock_app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

if _has_qt:

    class _DockDataModel(QtCore.QObject):
        """The usdview data model, with only the signal the wiring needs."""

        signalStageReplaced = QtCore.Signal()

    class _DockApi:
        """A usdviewApi whose stage and frame are off-limits once it is closed.

        Both are properties rather than plain attributes so a read after close
        raises instead of quietly returning the replacement, and the count is
        bumped BEFORE the raise: PySide reports a slot exception instead of
        propagating it through ``emit()``, so the counters asserted from the
        test body are what make a forbidden read visible.
        """

        def __init__(self, stage):
            self.dataModel = _DockDataModel()
            self._frame = Usd.TimeCode.Default()
            self._stage = stage
            self.host_closed = False
            self.api_reads = 0
            self.post_close_reads = []

        def _borrow(self, name, value):
            self.api_reads += 1
            if self.host_closed:
                self.post_close_reads.append(name)
                raise AssertionError("a closed editor read the %s" % name)
            return value

        @property
        def stage(self):
            return self._borrow("stage", self._stage)

        @property
        def frame(self):
            return self._borrow("frame", self._frame)


@unittest.skipUnless(_has_usd and _has_qt, "OpenUSD or the Qt bridge not available")
class DockWindowCloseTest(unittest.TestCase):
    """Closing the dock runs the graph's teardown before the close is reported.

    Qt hides a dock's children without delivering their closeEvent, so the
    window's handler has to reach through to the graph's teardown. Without it
    the epoch stays live, the reload finish stays queued, and the notice
    receiver stays registered for a graph nobody is displaying. Neither close
    path reads the host api, and a replacement arriving after the close is
    refused before the api or the closed graph is touched.
    """

    def setUp(self):
        if _dock_app is None:  # pragma: no cover - Qt without a usable platform
            raise unittest.SkipTest("no QApplication could be created")
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Sphere.Define(stage, "/Alpha")
        self.api = _DockApi(stage)
        self.window = NoodlesEditorWindow(self.api, 7)
        self.view = self.window.graphView
        self.closes = []

        def note(window_id):
            # What the close report sees: the teardown must already have run.
            self.closes.append(
                (
                    window_id,
                    self.view.session._stageSync.isClosed(),
                    self.view.session._undoHistory is None,
                )
            )

        self.window.windowClosed.connect(note)

    def tearDown(self):
        self.window.close()

    def _state(self):
        view = self.view
        return (
            view.initialized,
            view.updatesEnabled(),
            len(view.session.nodes),
            len(view.session.links),
            view.session._undoHistory,
            view.session._stageSync.boundStage(),
        )

    def test_close_teardowns_then_ignores_a_later_replace(self):
        view = self.view
        service = view.session._stageSync
        queued = []
        ran = []

        with patch(
            "pxr.Usdviewq.qt.QtCore.QTimer.singleShot",
            lambda delay, callback: queued.append(callback),
        ):
            # A reload started through the real signal and not yet finished:
            # the finish is queued, paint is off and the new sender is bound.
            # Emitting while the editor is open also
            # proves the wiring is live, so the zero-count assertion after the
            # close measures a refused read rather than an unconnected slot.
            self.api.dataModel.signalStageReplaced.emit()
            self.assertEqual(len(queued), 1)
            self.assertFalse(view.initialized)
            self.assertFalse(view.updatesEnabled())
            live = service.epoch()
            reads = self.api.api_reads
            self.assertGreater(reads, 0)

            self.window.close()
            self.assertEqual(self.closes, [(7, True, True)])
            self.assertTrue(service.isClosed())
            self.assertEqual(service.epoch(), live + 1)
            self.assertIsNone(view.session._undoHistory)
            self.assertIsNone(view.session._stageSync.boundStage())
            torn_down = self._state()

            # usdview moves on to another stage and emits through the same
            # signal; the host is now off-limits, so any read the slot makes
            # is recorded by the api before it raises. PySide reports a slot
            # exception instead of raising it back through emit(), so the
            # assertion lives out here, not in the slot.
            self.api.host_closed = True
            self.api.dataModel.signalStageReplaced.emit()

            # Drain what the reload left behind through the body an open
            # editor would have run, so an unwired finish is visible rather
            # than silent.
            with patch.object(
                stage_adapter,
                "_finishReloadOnView",
                lambda view, epoch: ran.append("finish"),
            ):
                for callback in queued:
                    callback()

        self.assertEqual(ran, [])
        self.assertEqual(self.api.post_close_reads, [])
        self.assertEqual(self.api.api_reads, reads)
        self.assertEqual(len(queued), 1)  # the late replace queued nothing
        self.assertEqual(self._state(), torn_down)
        self.assertEqual(service.epoch(), live + 1)

    def test_both_close_paths_teardown_once(self):
        view = self.view
        service = view.session._stageSync
        live = service.epoch()
        reads = self.api.api_reads

        # Neither close handler may consult the host: the teardown works from
        # the view and its stage service alone.
        self.api.host_closed = True

        # The dock path first: Qt never forwards the close to the child.
        self.window.close()
        self.assertTrue(service.isClosed())
        self.assertEqual(self.closes, [(7, True, True)])

        # The widget path on top of it: the closed service is the guard, so the
        # epoch, the history and the notice receiver are untouched a second time.
        view.close()
        self.window.close()
        self.assertEqual(service.epoch(), live + 1)
        self.assertEqual(self.closes, [(7, True, True)])
        self.assertIsNone(view.session._undoHistory)
        self.assertIsNone(view.session._stageSync.boundStage())
        self.assertEqual(self.api.post_close_reads, [])
        self.assertEqual(self.api.api_reads, reads)


if __name__ == "__main__":
    unittest.main()
