#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Undo ownership and replay across graph views, without a GL context."""

import gc
from types import SimpleNamespace
import unittest
import weakref

from pxr import Gf, Sdf, Usd
from UsdNoodles.api import EditorSession
from UsdNoodles.view import GraphCanvas
from UsdNoodles.viewmodel.internal.handlers.stage import _makeStageSync
from UsdNoodles.viewmodel.internal.handlers.editing import _push_undo_command
from UsdNoodles.model import authoring
from UsdNoodles.undoHistory import history_for_stage, set_history_backend


def _stage():
    stage = Usd.Stage.CreateInMemory()
    stage.DefinePrim("/Value").CreateAttribute("amount", Sdf.ValueTypeNames.Double).Set(0)
    return stage


def _value(stage):
    return stage.GetAttributeAtPath("/Value.amount").Get()


def _set_value(value):
    """A replay that sets ``/Value.amount`` on the replaying view's stage."""
    def replay(view):
        view.nodeGraph.getStage().GetAttributeAtPath("/Value.amount").Set(value)
    return replay


def _restore_positions(positions):
    """A replay that authors positions by path, canvas or no canvas."""
    def replay(view):
        stage = view.nodeGraph.getStage()
        for path, pos in positions.items():
            authoring.write_node_position(stage.GetPrimAtPath(path), pos)
    return replay


class _View:
    # Stands in for both halves: the canvas reaches the session as .session.
    @property
    def session(self):
        return self

    _cachedValueWriteMode = "default"

    _populateStage = EditorSession._populateStage

    def __init__(self, stage):
        # This double isolates replay from widget reconciliation. Live notice
        # delivery and graph reconciliation are covered by StageSync tests.
        self._syncingSelection = True
        self._deferRenderCacheClear = False
        self._stageSync = _makeStageSync(self)
        self.nodeGraph = SimpleNamespace(nodes={})
        self.reloads = 0
        self.bind(stage)

    def bind(self, stage):
        EditorSession.loadStage(self, stage)

    nodeGraph = property(lambda self: self._nodeGraph,
                         lambda self, graph: setattr(self, "_nodeGraph", graph))

    @property
    def nodes(self):
        return self.nodeGraph.nodes

    def _prepareGraphSwitch(self):
        pass

    def _resetUnboundGraph(self):
        from UsdNoodles.nodeGraph import NodeGraph
        self.nodeGraph = NodeGraph()
        self._undoHistory = None

    def _seedNodeZOrders(self):
        GraphCanvas._seedNodeZOrders(self)

    def _resetRenderCachesAfterBulkMove(self):
        pass

    def _initUndoTracking(self, stage):
        EditorSession._initUndoTracking(self, stage)

    def edit(self, value):
        stage = self.nodeGraph.getStage()
        old = _value(stage)
        stage.GetAttributeAtPath("/Value.amount").Set(value)
        _push_undo_command("Set /Value.amount", _set_value(value), _set_value(old),
                           session=self)

    def _reloadCurrentGraph(self):
        self.reloads += 1


class UndoHistoryTest(unittest.TestCase):
    def test_graph_without_a_stage_does_not_record_commands(self):
        view = _View(None)
        _push_undo_command("No stage", lambda _view: None, lambda _view: None,
                           session=view)
        self.assertIsNone(view._undoHistory)

    def test_opening_another_stage_preserves_and_routes_history(self):
        a, b = _stage(), _stage()
        av = _View(a)
        av.edit(11)
        bv = _View(b)
        self.assertTrue(av._undoHistory.canUndo())
        self.assertFalse(bv._undoHistory.canUndo())
        bv.edit(22)
        EditorSession._performUndo(bv)
        self.assertEqual((_value(a), _value(b)), (11, 0))
        EditorSession._performUndo(av)
        self.assertEqual((_value(a), _value(b)), (0, 0))
        EditorSession._performRedo(av)
        EditorSession._performRedo(bv)
        self.assertEqual((_value(a), _value(b)), (11, 22))

    def test_same_stage_views_share_order_and_survive_origin_rebind(self):
        a, b = _stage(), _stage()
        origin = _View(a)
        origin.edit(11)
        peer = _View(a.GetPrimAtPath("/Value").GetStage())
        self.assertIs(origin._undoHistory, peer._undoHistory)
        peer.edit(22)
        origin.bind(b)
        origin.edit(33)
        EditorSession._performUndo(peer)
        self.assertEqual((_value(a), _value(b)), (11, 33))
        EditorSession._performUndo(peer)
        self.assertEqual((_value(a), _value(b)), (0, 33))
        origin_ref = weakref.ref(origin)
        del origin
        gc.collect()
        self.assertIsNone(origin_ref())
        EditorSession._performRedo(peer)
        self.assertEqual(_value(a), 11)

    def test_stage_identity_includes_distinct_sessions(self):
        a = _stage()
        b = Usd.Stage.Open(a.GetRootLayer(), Sdf.Layer.CreateAnonymous())
        av, bv = _View(a), _View(b)
        self.assertIsNot(av._undoHistory, bv._undoHistory)
        with self.assertRaisesRegex(RuntimeError, "different stage"):
            av._undoHistory.undo(bv)

    def test_last_owner_releases_history_and_commands(self):
        stage = _stage()
        first, second = _View(stage), _View(stage)
        first.edit(11)
        history_ref = weakref.ref(first._undoHistory)
        first.bind(None)
        self.assertTrue(second._undoHistory.canUndo())
        second.bind(None)
        gc.collect()
        self.assertIsNone(history_ref())
        self.assertFalse(history_for_stage(stage).canUndo())

    def test_replay_uses_recorded_edit_target_and_restores_current_target(self):
        stage = _stage()
        view = _View(stage)
        view.edit(11)
        stage.SetEditTarget(stage.GetSessionLayer())
        EditorSession._performUndo(view)
        self.assertEqual(_value(stage), 0)
        self.assertEqual(stage.GetEditTarget().GetLayer(), stage.GetSessionLayer())
        self.assertIsNone(stage.GetSessionLayer().GetPropertyAtPath("/Value.amount"))

    def test_failed_callbacks_leave_undo_and_redo_entries_available(self):
        stage = _stage()
        view = _View(stage)
        history = view._undoHistory

        def fail(_view):
            raise RuntimeError("edit refused")

        history.push("failure", fail, fail)
        with self.assertRaisesRegex(RuntimeError, "edit refused"):
            history.undo(view)
        self.assertTrue(history.canUndo())
        self.assertFalse(history.canRedo())
        history.clear()
        history.push("failure on redo", fail, lambda _view: None)
        history.undo(view)
        with self.assertRaisesRegex(RuntimeError, "edit refused"):
            history.redo(view)
        self.assertFalse(history.canUndo())
        self.assertTrue(history.canRedo())

    def test_move_undo_authors_nodes_absent_from_invoking_canvas(self):
        stage = _stage()
        origin, peer = _View(stage), _View(stage)
        _restore_positions({"/Value": (2000, 3000)})(origin)
        _push_undo_command(
            "Move",
            _restore_positions({"/Value": (2000, 3000)}),
            _restore_positions({"/Value": (0, 0)}),
            session=origin,
        )
        origin.bind(_stage())
        EditorSession._performUndo(peer)
        attr = stage.GetAttributeAtPath("/Value.ui:nodegraph:node:pos")
        self.assertEqual(attr.Get(), Gf.Vec2f(0, 0))
        EditorSession._performRedo(peer)
        self.assertEqual(attr.Get(), Gf.Vec2f(2, 3))


class _Backend:
    def __init__(self):
        self.calls = []
        self.listeners = []
        self.replaying = False
        self.entries = []

    def Push(self, description, do_func, undo_func, edit_target, view_ref):
        self.calls.append(("push", description, view_ref()))
        self.entries.append((description, do_func, undo_func))

    def Undo(self):
        self.calls.append(("undo",))

    def Redo(self):
        self.calls.append(("redo",))

    def CanUndo(self):
        return bool(self.entries)

    def CanRedo(self):
        return False

    def UndoText(self):
        return self.entries[-1][0] if self.entries else ""

    def RedoText(self):
        return "redo text"

    def AddReloadListener(self, fn):
        self.listeners.append(fn)
        return len(self.listeners)

    def IsReplaying(self):
        return self.replaying


class HistoryBackendTest(unittest.TestCase):
    def tearDown(self):
        set_history_backend(None)

    def test_backend_receives_history_calls(self):
        stage = _stage()
        view = _View(stage)
        backend = _Backend()
        set_history_backend(lambda s: backend if s is stage else None)
        self.assertTrue(view._undoHistory.bridged())
        view.edit(5)
        self.assertEqual(backend.calls[0][0], "push")
        self.assertIs(backend.calls[0][2], view)
        self.assertTrue(view._undoHistory.canUndo())
        self.assertFalse(view._undoHistory.canRedo())
        self.assertEqual(view._undoHistory.undoDescription(), backend.calls[0][1])
        self.assertEqual(view._undoHistory.redoDescription(), "redo text")
        view._undoHistory.undo(view)
        view._undoHistory.redo(view)
        self.assertEqual([c[0] for c in backend.calls], ["push", "undo", "redo"])
        # The backend owns the stack; Noodles' own lists stay empty.
        self.assertEqual(view._undoHistory._undo, [])

    def test_one_reload_listener_per_backend(self):
        stage = _stage()
        view = _View(stage)
        backend = _Backend()
        set_history_backend(lambda s: backend if s is stage else None)
        view.edit(1)
        view.edit(2)
        view._undoHistory.undo(view)
        self.assertEqual(len(backend.listeners), 1)
        backend.listeners[0]()
        # With a QApplication (an earlier test may have made one) the reload
        # runs one event-loop turn later; pump the loop until it has run.
        try:
            from pxr.Usdviewq.qt import QtCore, QtWidgets
            app = QtWidgets.QApplication.instance()
        except Exception:
            app = None
        for _ in range(10):
            if view.reloads or app is None:
                break
            QtCore.QCoreApplication.processEvents()
        self.assertEqual(view.reloads, 1)

    def test_replay_guard_suppresses_notice_handling(self):
        stage = _stage()
        view = _View(stage)
        seen = []
        view._handleUsdChanges = lambda *a, **k: seen.append(a) or "handled"
        backend = _Backend()
        set_history_backend(lambda s: backend if s is stage else None)
        view.edit(1)
        view._handleUsdChanges(1)
        self.assertEqual(seen, [(1,)])
        backend.replaying = True
        self.assertIsNone(view._handleUsdChanges(2))
        self.assertEqual(seen, [(1,)])

    def test_no_backend_uses_own_lists(self):
        stage = _stage()
        view = _View(stage)
        self.assertFalse(view._undoHistory.bridged())
        view.edit(3)
        self.assertTrue(view._undoHistory.canUndo())
        EditorSession._performUndo(view)
        self.assertEqual(_value(stage), 0)


if __name__ == "__main__":
    unittest.main()
