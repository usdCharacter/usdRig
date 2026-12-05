#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Run the stage loader against live Tf senders without painting."""

import os
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from pxr import Sdf, Tf, Usd
from pxr.Usdviewq.qt import QtCore, QtWidgets
from UsdNoodles.host.usdview.internal.editor import NoodlesLayerEditorWidget
from UsdNoodles.core import FontMetrics

if not hasattr(unittest.TestCase, "enterContext"):  # Python < 3.11
    from contextlib import ExitStack as _ExitStack

    def _enter_context(self, cm):
        stack = getattr(self, "_exit_stack", None)
        if stack is None:
            stack = self._exit_stack = _ExitStack()
            self.addCleanup(stack.close)
        return stack.enter_context(cm)

    unittest.TestCase.enterContext = _enter_context
from UsdNoodles.api import open_editor
from UsdNoodles.nodeGraph import NodeGraph
from UsdNoodles.nodeGraphStage import NodeGraphStage
from UsdNoodles.undoHistory import history_for_stage


_RECIPE = Sdf.Path('/Recipe')
_NESTED = Sdf.Path('/Recipe/Nested')


def _plain_stage():
    stage = Usd.Stage.CreateInMemory()
    stage.DefinePrim(_RECIPE, 'Xform')
    stage.DefinePrim(_NESTED, 'Scope')
    for parent in (_RECIPE, _NESTED):
        stage.DefinePrim(parent.AppendChild('Visible'), 'Shader')
    return stage


class LoaderLifecycleTest(unittest.TestCase):
    def setUp(self):
        if sys.platform == 'linux' and not (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
            os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
        self.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        self.view = open_editor()
        self.addCleanup(self.view.close)
        self.view.fontAtlas = FontMetrics()
        self.view.fontAtlas.ascender = 0.8
        self.view.fontAtlas.descender = -0.2
        self.view.fontAtlas.lineHeight = 1.2
        self.view.textRenderer = SimpleNamespace(
            calculateTextWidth=lambda text, size: len(text) * size * 0.5,
            resetPositionCaches=Mock(),
        )
        self.view.makeCurrent = Mock()
        self.view.doneCurrent = Mock()
        self.view._nodeRenderManager = Mock(
            wraps=self.view._nodeRenderManager, clearCache=Mock()
        )

        self.host = SimpleNamespace(stage=Usd.Stage.CreateInMemory())
        self.view.session._usdviewApi = self.host
        active_window = SimpleNamespace(graphView=self.view)
        self.enterContext(patch.object(NoodlesLayerEditorWidget, '_activeNoodlesWindow',
                                       return_value=active_window))
        self.layers = NoodlesLayerEditorWidget(self.host)
        self.addCleanup(self.layers.close)
        # Spy on the graph handlers' reconcile entry (a patch target, so
        # the test names the module without importing past the view model).
        reconcile = patch('UsdNoodles.viewmodel.internal.handlers.stage.applyUsdChanges')
        self.reconcile = self.enterContext(patch(
            'UsdNoodles.viewmodel.internal.handlers.stage.applyUsdChanges', wraps=reconcile.get_original()[0]
        ))
        self.posts = []
        self.enterContext(patch.object(
            QtCore.QTimer, 'singleShot', side_effect=lambda delay, fn: self.posts.append(fn)
        ))

    def assert_graph(self, graph_type, model_stage, bound_stage):
        view = self.view
        self.assertIs(type(view.session.nodeGraph), graph_type)
        self.assertIs(view.session.nodeGraph.getStage(), model_stage)
        self.assertIs(view.session._stageSync.boundStage(), bound_stage)
        self.assertEqual(view.session._graphScopeParentPath(), '/')
        expected_history = history_for_stage(model_stage)
        self.assertIs(view.session._undoHistory, expected_history)
        self.assertFalse(view.session._selectedNodes)
        self.assertFalse(view.session._selectedLinks)
        self.assertIsNone(view.session._lastSelectedNode)
        self.assertIsNone(view.session._valueEditTarget)
        self.assertIsNone(view.session._dragLinkSourceNode)
        self.assertFalse(any(node.selected for node in view.session.nodes.values()))
        self.assertIs(self.layers._attachedNodeGraph, view.session.nodeGraph)
        self.assertIs(self.layers._activeStage(), model_stage)
        displayed = [self.layers._listWidget.item(i).data(QtCore.Qt.UserRole)
                     for i in range(self.layers._listWidget.count())]
        if model_stage is None:
            self.assertEqual(displayed, [])
        else:
            self.assertIn(model_stage.GetRootLayer(), displayed)
            if self.host.stage is not model_stage:
                self.assertNotIn(self.host.stage.GetRootLayer(), displayed)

    def assert_dispatch(self, stage, path, delivered):
        self.reconcile.reset_mock()
        self.assertTrue(stage.DefinePrim(path, 'Shader'))
        if delivered:
            self.reconcile.assert_called_once()
            session, resynced, *_ = self.reconcile.call_args.args
            self.assertIs(session, self.view.session)
            self.assertEqual(resynced, {str(path)})
            self.assertIs(session.nodeGraph.getStage(), stage)
        else:
            self.reconcile.assert_not_called()

    def select_and_pin(self, node_id):
        view = self.view
        view.session.nodes[node_id].selected = True
        view.session._selectedNodes.add(node_id)
        view.session._lastSelectedNode = node_id
        view.session._valueEditTarget = (node_id, 'inputs:amount', 0)
        view.session._dragLinkSourceNode = node_id

    def test_stage_loads_switch_senders(self):
        view = self.view
        first, second, third = Usd.Stage.CreateInMemory(), _plain_stage(), _plain_stage()
        first.DefinePrim('/NotOnCanvas', 'Shader')
        view.session.loadStage(first)
        self.assert_graph(NodeGraphStage, first, first)
        self.assertTrue(view.session.nodeGraph.syncSelectionToPrimTree)
        self.assertFalse(view.session.nodes)
        self.assert_dispatch(first, '/StageEdit', True)
        self.select_and_pin('/StageEdit')

        view.session.loadStage(second)
        self.assert_graph(NodeGraphStage, second, second)
        self.assertFalse(view.session.nodes)
        self.assert_dispatch(first, '/RetiredStageEdit', False)
        self.assert_dispatch(second, '/SecondEdit', True)
        self.assertIn('/SecondEdit', view.session.nodes)
        self.assert_dispatch(second, '/Recipe/Nested/DeepEdit', True)
        self.assertNotIn('/Recipe/Nested/DeepEdit', view.session.nodes)
        self.select_and_pin('/SecondEdit')
        history = view.session._undoHistory
        epoch = view.session._stageSync.epoch()

        view.session.loadStage(second)
        self.assert_graph(NodeGraphStage, second, second)
        self.assertIs(view.session._undoHistory, history)
        self.assertEqual(view.session._stageSync.epoch(), epoch + 1)
        self.assertFalse(view.session.nodes)
        self.assert_dispatch(second, '/SameSenderEdit', True)
        self.assertIn('/SameSenderEdit', view.session.nodes)

        view.session.loadStage(third)
        self.assert_graph(NodeGraphStage, third, third)
        self.assert_dispatch(second, '/RetiredSecondEdit', False)
        self.assert_dispatch(third, '/ThirdEdit', True)
        self.assertIn('/ThirdEdit', view.session.nodes)
        self.select_and_pin('/ThirdEdit')

        view.session.loadStage(first)
        self.assert_graph(NodeGraphStage, first, first)
        self.assertFalse(view.session.nodes)
        self.assert_dispatch(third, '/RetiredThirdEdit', False)
        self.assert_dispatch(second, '/StillRetired', False)
        self.assert_dispatch(first, '/ReboundStageEdit', True)
        self.assertEqual(set(view.session.nodes), {'/ReboundStageEdit'})
        self.assertFalse(self.posts)

    def _exercise_failed_switch(self, failure):
        view = self.view
        for replace in (False, True):
            with self.subTest(replace=replace):
                old, new = _plain_stage(), _plain_stage()
                self.host.stage = old
                view.session.loadStage(old)
                self.assert_dispatch(old, '/OldEdit', True)
                self.select_and_pin('/OldEdit')
                old_layers = (old.GetRootLayer(), old.GetSessionLayer())
                before = [layer.ExportToString() for layer in old_layers]
                view.makeCurrent.reset_mock()
                view.doneCurrent.reset_mock()
                view.session.textChanged = False
                self.reconcile.reset_mock()
                if replace:
                    self.host.stage = new

                def fail(*args, **kwargs):
                    expected = old if failure == 'populate' else new
                    self.assertIs(view.session.nodeGraph.getStage(), expected)
                    self.assertIs(view.session._undoHistory, history_for_stage(expected))
                    self.assertIsNone(view.session._stageSync.boundStage())
                    if failure == 'populate':
                        self.assertIn('/OldEdit', view.session.nodes)
                    else:
                        self.assertFalse(view.session.nodes)
                    raise RuntimeError(f'injected {failure}')

                target, method = {
                    'populate': (NodeGraphStage, 'setStage'),
                    'publish': (view, '_seedNodeZOrders'),
                    'Tf': (Tf.Notice, 'Register'),
                }[failure]
                with patch.object(target, method, side_effect=fail) as injected:
                    if replace:
                        with patch.object(Tf, 'Warn') as warn:
                            view.session._onStageReplaced()
                        warn.assert_called_once()
                        self.assertIn(f'injected {failure}', warn.call_args.args[0])
                    else:
                        with self.assertRaisesRegex(RuntimeError, f'injected {failure}'):
                            view.session.loadStage(new)
                    injected.assert_called_once()
                self.reconcile.assert_not_called()
                self.assert_graph(NodeGraph, None, None)
                self.assertFalse(view.session.nodes)
                self.assertTrue(view.session.textChanged)
                self.assertTrue(view._renderCacheClearPending)
                self.assertFalse(view._deferRenderCacheClear)
                view.makeCurrent.assert_not_called()
                self.assertEqual([layer.ExportToString() for layer in old_layers], before)
                self.assert_dispatch(old, '/Recipe/RetiredAfterFailure', False)
                self.assert_dispatch(new, '/Recipe/UncommittedAfterFailure', False)
                if replace:
                    self.assertFalse(view.updatesEnabled())
                    self.assertEqual(len(self.posts), 1)
                    self.posts.pop()()
                    self.assertTrue(view.updatesEnabled())
                    self.assertTrue(view.initialized)
                    self.assertTrue(view._renderCacheClearPending)
                    view.makeCurrent.assert_not_called()
                    view.doneCurrent.assert_not_called()
                else:
                    self.assertTrue(view.updatesEnabled())
                    self.assertFalse(self.posts)

                view.session.loadStage(new)
                self.assert_graph(NodeGraphStage, new, new)
                self.assert_dispatch(old, '/Recipe/StillRetiredAfterRecovery', False)
                self.assert_dispatch(new, '/RecoveryEdit', True)
                self.assertIn('/RecoveryEdit', view.session.nodes)

    def test_candidate_load_failure_before_publication(self):
        self._exercise_failed_switch('populate')

    def test_post_publication_failure(self):
        self._exercise_failed_switch('publish')

    def test_tf_acquisition_failure(self):
        self._exercise_failed_switch('Tf')


if __name__ == '__main__':
    unittest.main()
