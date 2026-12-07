#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#


"""Unit tests for GraphView._saveStage and GraphView._persistNodePositions.

Covers:
  _persistNodePositions:
    1. Every node's position is written into the saved layer, as one
       ``SavePositions`` intent on the ``Editor``
    2. The edit target is the saved layer during the writes and is
       restored afterwards, also with no nodes
    3. A failed write rolls the layer back and restores the edit target

  _saveStage:
    1. Early-returns: no stage, no edit-target layer, anonymous layer
    2. Successful save: _persistNodePositions + layer.Save() + popup
    3. Unsaved-layer warnings when other layers are dirty
    4. Outer try/except: unexpected failure shows "Save failed: ..."

Production methods run against view doubles without constructing a GL widget.
"""

import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from pxr import Gf, Usd
from UsdNoodles.api import EditorSession
from UsdNoodles.model import authoring


_persist_node_positions = EditorSession._persistNodePositions
_save_layer_as_spelled = EditorSession._saveLayerAsSpelled
_save_stage = EditorSession._saveStage

_POSITION = "ui:nodegraph:node:pos"


# -- helpers ---------------------------------------------------------------


def _make_node(position=(100.0, 200.0)):
    """Build a mock node with a position."""
    node = MagicMock()
    node.position = position
    return node


def _make_layer(identifier="/tmp/scene.usda", anonymous=False, dirty=False):
    """Build a mock SdfLayer."""
    layer = MagicMock()
    layer.identifier = identifier
    layer.anonymous = anonymous
    layer.dirty = dirty
    return layer


def _make_stage(*, edit_target_layer=None, layer_stack=None):
    """Build a mock USD stage with an edit target that returns the given layer."""
    stage = MagicMock()
    edit_target = MagicMock()
    edit_target.GetLayer.return_value = edit_target_layer
    stage.GetEditTarget.return_value = edit_target
    stage.GetLayerStack.return_value = layer_stack or []
    return stage


def _make_view(stage=None, has_node_graph=True, nodes=None):
    """Build a minimal mock view with the surface _saveStage touches.

    ``_persistNodePositions`` is a stand-in here; it runs for real, on a
    real stage, in ``TestPersistNodePositions``.
    """
    view = MagicMock(spec=[])
    view.nodeGraph = MagicMock() if has_node_graph else None
    if has_node_graph:
        view.nodeGraph.getStage.return_value = stage
    view._showPopupMessage = MagicMock()
    view.nodes = nodes if nodes is not None else {}
    view._persistNodePositions = MagicMock()
    view._saveLayerAsSpelled = EditorSession._saveLayerAsSpelled
    return view


class _Node:
    """The two things the flush reads from a node: its prim and position."""

    def __init__(self, prim, position):
        self.prim = prim
        self.position = Gf.Vec2d(*position)

    def getUsdPrim(self):
        return self.prim


# -- _persistNodePositions tests -------------------------------------------


class TestPersistNodePositions(unittest.TestCase):
    """Coverage gap pattern #7 (LIFECYCLE_CLEANUP):
    edit target must be set to the layer, positions written, then the
    previous target restored -- even when a write raises."""

    def setUp(self):
        self.stage = Usd.Stage.CreateInMemory()
        self.root = self.stage.GetRootLayer()
        self.session = self.stage.GetSessionLayer()
        self.stage.SetEditTarget(self.session)

    def _view(self, positions):
        nodes = {
            path: _Node(self.stage.DefinePrim(path, "Scope"), pos)
            for path, pos in positions.items()
        }
        stage = self.stage
        return SimpleNamespace(
            nodeGraph=SimpleNamespace(getStage=lambda: stage), nodes=nodes
        )

    def _root_position(self, path):
        spec = self.root.GetAttributeAtPath(path + "." + _POSITION)
        return None if spec is None else tuple(spec.default)

    def test_positions_written_to_all_nodes(self):
        view = self._view({"/A": (10.0, 20.0), "/B": (30.0, 40.0)})

        _persist_node_positions(view, self.stage, self.root)

        self.assertEqual(self._root_position("/A"), tuple(Gf.Vec2f(0.01, 0.02)))
        self.assertEqual(self._root_position("/B"), tuple(Gf.Vec2f(0.03, 0.04)))
        self.assertIsNone(self.session.GetAttributeAtPath("/A." + _POSITION))

    def test_edit_target_set_to_layer_then_restored(self):
        view = self._view({"/N": (100.0, 200.0)})
        targets = []
        write = authoring.write_node_position

        def spy(prim, value):
            targets.append(self.stage.GetEditTarget().GetLayer())
            return write(prim, value)

        with patch.object(authoring, "write_node_position", spy):
            _persist_node_positions(view, self.stage, self.root)

        self.assertEqual(targets, [self.root])
        self.assertEqual(self.stage.GetEditTarget().GetLayer(), self.session)

    def test_empty_nodes_still_restores_edit_target(self):
        view = self._view({})
        before = self.root.ExportToString()

        _persist_node_positions(view, self.stage, self.root)

        self.assertEqual(self.root.ExportToString(), before)
        self.assertEqual(self.stage.GetEditTarget().GetLayer(), self.session)

    def test_edit_target_restored_on_write_error(self):
        view = self._view({"/Bad": (1.0, 2.0)})
        before = self.root.ExportToString()

        with patch.object(authoring, "write_node_position",
                          side_effect=RuntimeError("write boom")):
            with self.assertRaises(RuntimeError):
                _persist_node_positions(view, self.stage, self.root)

        self.assertEqual(self.root.ExportToString(), before)
        self.assertEqual(self.stage.GetEditTarget().GetLayer(), self.session)

    def test_partial_write_restores_edit_target(self):
        """First node succeeds, second raises -- the layer rolls back and the
        edit target is restored."""
        view = self._view({"/Good": (1.0, 2.0), "/Bad": (3.0, 4.0)})
        before = self.root.ExportToString()
        write = authoring.write_node_position
        written = []

        def flaky(prim, value):
            if prim.GetPath().name == "Bad":
                raise RuntimeError("boom")
            written.append(str(prim.GetPath()))
            return write(prim, value)

        with patch.object(authoring, "write_node_position", flaky):
            with self.assertRaises(RuntimeError):
                _persist_node_positions(view, self.stage, self.root)

        self.assertEqual(written, ["/Good"])
        self.assertEqual(self.root.ExportToString(), before)
        self.assertEqual(self.stage.GetEditTarget().GetLayer(), self.session)


# -- _saveStage: early returns --------------------------------------------


class TestSaveStageEarlyReturns(unittest.TestCase):
    """Coverage gap pattern #1 (STATE_MACHINE): early-return branches."""

    def test_no_node_graph_shows_popup(self):
        view = _make_view(has_node_graph=False)
        _save_stage(view)
        view._showPopupMessage.assert_called_once_with("No stage to save")

    def test_no_stage_shows_popup(self):
        view = _make_view(stage=None)
        _save_stage(view)
        view._showPopupMessage.assert_called_once_with("No stage to save")

    def test_no_edit_target_layer_shows_popup(self):
        stage = _make_stage(edit_target_layer=None)
        view = _make_view(stage=stage)
        _save_stage(view)
        view._showPopupMessage.assert_called_once_with("No edit target layer to save")

    def test_anonymous_layer_shows_popup(self):
        layer = _make_layer(identifier="anon:0001", anonymous=True)
        stage = _make_stage(edit_target_layer=layer)
        view = _make_view(stage=stage)
        _save_stage(view)
        view._showPopupMessage.assert_called_once_with(
            "Layer 'anon:0001' is anonymous — use File > Save As"
        )
        layer.Save.assert_not_called()


# -- _saveStage: successful save ------------------------------------------


class TestSaveStageHappyPath(unittest.TestCase):
    """Coverage gap pattern #7 (LIFECYCLE_CLEANUP):
    _persistNodePositions must run before layer.Save()."""

    def test_persist_positions_called_before_save(self):
        layer = _make_layer(identifier="/tmp/scene.usda")
        stage = _make_stage(edit_target_layer=layer)
        view = _make_view(stage=stage, nodes={"n": _make_node()})

        order = []
        view._persistNodePositions.side_effect = lambda *args: order.append("persist")
        layer.Save.side_effect = lambda: order.append("save")

        _save_stage(view)

        self.assertEqual(order, ["persist", "save"])
        view._persistNodePositions.assert_called_once_with(stage, layer)

    def test_successful_save_shows_saved_popup(self):
        layer = _make_layer(identifier="/tmp/scene.usda")
        stage = _make_stage(edit_target_layer=layer)
        view = _make_view(stage=stage)

        _save_stage(view)

        layer.Save.assert_called_once()
        view._showPopupMessage.assert_called_once_with("Saved layer: /tmp/scene.usda")

    def test_unsaved_dirty_layers_shown_in_warning(self):
        layer = _make_layer(identifier="/tmp/scene.usda")
        other = _make_layer(identifier="/tmp/materials.usda", dirty=True)
        stage = _make_stage(
            edit_target_layer=layer,
            layer_stack=[layer, other],
        )
        view = _make_view(stage=stage)

        _save_stage(view)

        msg = view._showPopupMessage.call_args[0][0]
        self.assertIn("Saved layer: /tmp/scene.usda", msg)
        self.assertIn("materials.usda", msg)

    def test_clean_layers_no_warning(self):
        layer = _make_layer(identifier="/tmp/scene.usda")
        other = _make_layer(identifier="/tmp/materials.usda", dirty=False)
        stage = _make_stage(
            edit_target_layer=layer,
            layer_stack=[layer, other],
        )
        view = _make_view(stage=stage)

        _save_stage(view)

        view._showPopupMessage.assert_called_once_with("Saved layer: /tmp/scene.usda")


# -- _saveStage: error handling --------------------------------------------


class TestSaveStageErrorHandling(unittest.TestCase):
    """Coverage gap pattern #4 (ERROR_HANDLING): outer try/except."""

    def test_save_failure_shows_popup(self):
        layer = _make_layer()
        layer.Save.side_effect = OSError("disk full")
        stage = _make_stage(edit_target_layer=layer)
        view = _make_view(stage=stage)

        _save_stage(view)

        msg = view._showPopupMessage.call_args[0][0]
        self.assertTrue(msg.startswith("Save failed:"), msg)
        self.assertIn("disk full", msg)

    def test_persist_failure_shows_popup_and_skips_save(self):
        layer = _make_layer()
        stage = _make_stage(edit_target_layer=layer)
        view = _make_view(stage=stage, nodes={"n": _make_node()})
        view._persistNodePositions.side_effect = RuntimeError("write boom")

        _save_stage(view)

        msg = view._showPopupMessage.call_args[0][0]
        self.assertTrue(msg.startswith("Save failed:"), msg)
        self.assertIn("write boom", msg)
        layer.Save.assert_not_called()

    def test_layer_stack_error_swallowed(self):
        """GetLayerStack failure must not abort the save popup."""
        layer = _make_layer(identifier="/tmp/scene.usda")
        stage = _make_stage(edit_target_layer=layer)
        stage.GetLayerStack.side_effect = RuntimeError("stack error")
        view = _make_view(stage=stage)

        _save_stage(view)

        layer.Save.assert_called_once()
        view._showPopupMessage.assert_called_once_with("Saved layer: /tmp/scene.usda")
