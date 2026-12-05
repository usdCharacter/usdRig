#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The model ports and their usdview adapters, headless.

NoodlesConfig delegates to an injected SettingsPort; the undo history takes
a HistoryPort backend; edit target warnings go to EditTargetPorts; the
graph's selection mirrors the host's through a SelectionSink. The usdview
adapters (UsdNoodles.host.usdview) only call the usdview objects they are
handed, so fakes of those objects drive them here without usdview or Qt.
"""

import typing
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from pxr import Usd

from _fakePorts import FakeSettings, injected_settings
from UsdNoodles import model
from UsdNoodles.host.usdview import UsdviewSelection, UsdviewSettings
from UsdNoodles.noodlesConfig import NoodlesConfig
from UsdNoodles import undoHistory

try:
    from UsdNoodles.nodeGraph import (
        add_edit_target_port,
        remove_edit_target_port,
        subscribe_edit_target_warning,
        unsubscribe_edit_target_warning,
        warn_if_non_persistent_edit_target,
    )

    _has_node_graph = True
except ImportError:  # needs the native core
    _has_node_graph = False


class PortSurfaceTest(unittest.TestCase):
    def test_model_exports_the_four_ports_as_protocols(self):
        ports = ["EditTargetPort", "HistoryPort", "SelectionSink", "SettingsPort"]
        # The model surface also carries the graph document since stage 3;
        # tools/usdNoodlesApi.json pins the whole of it.
        self.assertLessEqual(set(ports), set(model.__all__))
        for name in ports:
            with self.subTest(name=name):
                self.assertIn(typing.Protocol, getattr(model, name).__mro__)


class NoodlesConfigTest(unittest.TestCase):
    def test_without_a_port_every_lookup_answers_the_default(self):
        with injected_settings(None):
            self.assertFalse(NoodlesConfig.isInitialized())
            self.assertEqual(NoodlesConfig.get("linkLineWidth", 10.0), 10.0)
            self.assertIsNone(NoodlesConfig.settings())
            NoodlesConfig.save()
            with patch("UsdNoodles.noodlesConfig.Tf.Warn") as warn:
                NoodlesConfig.set("linkLineWidth", 4.0)
            warn.assert_called_once()

    def test_reads_writes_and_saves_go_to_the_injected_port(self):
        port = FakeSettings({"linkLineWidth": 3.0}, known={"linkLineWidth"})
        with injected_settings(port):
            self.assertTrue(NoodlesConfig.isInitialized())
            self.assertEqual(NoodlesConfig.get("linkLineWidth", 10.0), 3.0)
            self.assertEqual(NoodlesConfig.get("missing", "fallback"), "fallback")
            self.assertIs(NoodlesConfig.settings(), port)
            NoodlesConfig.set("linkLineWidth", 5.0)
            NoodlesConfig.save()
            with patch("UsdNoodles.noodlesConfig.Tf.Warn") as warn:
                NoodlesConfig.set("unknownKey", 1)
        self.assertEqual(port.values["linkLineWidth"], 5.0)
        self.assertEqual(port.saves, 1)
        warn.assert_called_once()

    def test_inject_answers_the_previous_port(self):
        first, second = FakeSettings(), FakeSettings()
        with injected_settings(first):
            self.assertIs(NoodlesConfig.inject(second), first)
            self.assertIs(NoodlesConfig.inject(first), second)

    def test_initialize_installs_the_port_and_keeps_the_ui_state(self):
        port, uiState = FakeSettings(), object()
        saved = NoodlesConfig._uiState
        self.addCleanup(setattr, NoodlesConfig, "_uiState", saved)
        with injected_settings(None):
            NoodlesConfig.initialize(port, uiState=uiState)
            self.assertIs(NoodlesConfig.settings(), port)
            NoodlesConfig.initialize(port)
            self.assertIs(NoodlesConfig.uiState(), uiState)


class _StateSource:
    """The slice of a usdview StateSource the settings adapter reads."""

    def __init__(self, parent=None, **values):
        self._parentStateSource = parent
        for key, value in values.items():
            setattr(self, key, value)


class UsdviewSettingsTest(unittest.TestCase):
    def test_known_keys_are_attributes_of_the_data_model(self):
        data = _StateSource(linkLineWidth=2.0)
        port = UsdviewSettings(data)
        self.assertEqual(port.get("linkLineWidth", 10.0), 2.0)
        self.assertEqual(port.get("missing", 7), 7)
        self.assertTrue(port.set("linkLineWidth", 4.0))
        self.assertEqual(data.linkLineWidth, 4.0)
        self.assertFalse(port.set("missing", 1))
        self.assertFalse(hasattr(data, "missing"))
        self.assertIs(port.source(), data)

    def test_save_saves_the_parent_settings(self):
        parent = MagicMock()
        UsdviewSettings(_StateSource(parent)).save()
        parent.save.assert_called_once_with()
        UsdviewSettings(_StateSource(None)).save()  # nothing to save into


class _Batch:
    def __init__(self, log, name):
        self._log, self._name = log, name

    def __enter__(self):
        self._log.append(f"begin {self._name}")

    def __exit__(self, *_exc):
        self._log.append(f"end {self._name}")
        return False


class _Selection:
    """usdview's dataModel.selection, recording what the adapter does."""

    def __init__(self, prims=(), props=(), focus=None):
        self.log = []
        self._prims, self._props, self._focus = list(prims), list(props), focus
        self.batchPrimChanges = _Batch(self.log, "prims")
        self.batchPropChanges = _Batch(self.log, "props")

    def getPrims(self):
        return list(self._prims)

    def getProps(self):
        return list(self._props)

    def getFocusPrim(self):
        if isinstance(self._focus, Exception):
            raise self._focus
        return self._focus

    def clearPrims(self):
        self.log.append("clearPrims")
        self._prims = []

    def addPrim(self, prim):
        self.log.append(("addPrim", prim))
        self._prims.append(prim)

    def clearProps(self):
        self.log.append("clearProps")
        self._props = []

    def addProp(self, prop):
        self.log.append(("addProp", prop))
        self._props.append(prop)


def _api(selection):
    return SimpleNamespace(dataModel=SimpleNamespace(selection=selection))


class UsdviewSelectionTest(unittest.TestCase):
    def test_unavailable_without_an_api_data_model_or_selection(self):
        for api in (None, SimpleNamespace(), _api(None)):
            with self.subTest(api=api):
                self.assertFalse(UsdviewSelection(api).available())
        self.assertTrue(UsdviewSelection(_api(_Selection())).available())

    def test_reads_the_tree_selection(self):
        selection = _Selection(prims=["a", "b"], props=["a.x"], focus="b")
        sink = UsdviewSelection(_api(selection))
        self.assertEqual(list(sink.prims()), ["a", "b"])
        self.assertEqual(list(sink.props()), ["a.x"])
        self.assertEqual(sink.focus_prim(), "b")

    def test_focus_prim_failures_answer_none(self):
        self.assertIsNone(UsdviewSelection(_api(_Selection(focus=RuntimeError()))).focus_prim())
        self.assertIsNone(UsdviewSelection(_api(SimpleNamespace())).focus_prim())

    def test_show_replaces_the_selection_in_one_batch(self):
        selection = _Selection(prims=["old"], props=["old.x"])
        sink = UsdviewSelection(_api(selection))
        sink.show_prims(["a", "b"])
        sink.show_props(["a.x"])
        self.assertEqual(selection.log, [
            "begin prims", "clearPrims", ("addPrim", "a"), ("addPrim", "b"), "end prims",
            "begin props", "clearProps", ("addProp", "a.x"), "end props",
        ])

    def test_reveal_scrolls_the_prim_tree(self):
        prim = MagicMock()
        api = _api(_Selection())
        controller = MagicMock()
        api._UsdviewApi__appController = controller
        UsdviewSelection(api).reveal(prim)
        controller._getItemAtPath.assert_called_once_with(
            prim.GetPath(), ensureExpanded=True)
        controller._ui.primView.scrollToItem.assert_called_once_with(
            controller._getItemAtPath.return_value)

    def test_reveal_without_a_controller_or_prim_does_nothing(self):
        UsdviewSelection(_api(_Selection())).reveal(MagicMock())
        UsdviewSelection(None).reveal(MagicMock())
        api = _api(_Selection())
        api._UsdviewApi__appController = MagicMock()
        UsdviewSelection(api).reveal(None)
        api._UsdviewApi__appController._getItemAtPath.assert_not_called()


class _History:
    """A HistoryPort that records what the editor's history hands it."""

    def __init__(self):
        self.pushed = []
        self.listeners = []

    def Push(self, description, do_func, undo_func, edit_target, view_ref):
        self.pushed.append((description, edit_target, view_ref()))

    def Undo(self):
        pass

    def Redo(self):
        pass

    def CanUndo(self):
        return bool(self.pushed)

    def CanRedo(self):
        return False

    def UndoText(self):
        return self.pushed[-1][0] if self.pushed else ""

    def RedoText(self):
        return ""

    def AddReloadListener(self, fn):
        self.listeners.append(fn)
        return len(self.listeners)

    def IsReplaying(self):
        return False


class HistoryPortTest(unittest.TestCase):
    def test_the_history_records_through_the_installed_port(self):
        self.assertEqual(
            {name for name in vars(model.HistoryPort) if name[:1].isupper()},
            {name for name in vars(_History) if name[:1].isupper()},
        )
        stage = Usd.Stage.CreateInMemory()
        backend = _History()
        undoHistory.set_history_backend(lambda s: backend if s is stage else None)
        self.addCleanup(undoHistory.set_history_backend, None)

        history = undoHistory.history_for_stage(stage)
        history.push("Move", lambda view: True, lambda view: True)

        self.assertTrue(history.bridged())
        self.assertEqual(backend.pushed, [("Move", stage.GetEditTarget(), None)])
        self.assertTrue(history.canUndo())
        self.assertEqual(history.undoDescription(), "Move")
        self.assertEqual(len(backend.listeners), 1)


class _Warnings:
    """An EditTargetPort that records warnings."""

    def __init__(self):
        self.messages = []

    def warn(self, message):
        self.messages.append(message)


@unittest.skipUnless(_has_node_graph, "UsdNoodles.nodeGraph not available")
class EditTargetPortTest(unittest.TestCase):
    def _anonymous_target(self):
        stage = MagicMock()
        stage.GetSessionLayer.return_value = MagicMock(anonymous=False)
        stage.GetEditTarget.return_value.GetLayer.return_value = MagicMock(anonymous=True)
        return stage

    def test_ports_and_callbacks_both_hear_the_warning(self):
        port, heard = _Warnings(), []
        add_edit_target_port(port)
        self.addCleanup(remove_edit_target_port, port)
        subscribe_edit_target_warning(heard.append)
        self.addCleanup(unsubscribe_edit_target_warning, heard.append)

        message = warn_if_non_persistent_edit_target(self._anonymous_target())

        self.assertIn("anonymous", message)
        self.assertEqual(port.messages, [message])
        self.assertEqual(heard, [message])

    def test_a_removed_port_hears_nothing(self):
        port = _Warnings()
        add_edit_target_port(port)
        remove_edit_target_port(port)
        with patch("UsdNoodles.nodeGraph.Tf.Warn"):
            warn_if_non_persistent_edit_target(self._anonymous_target())
        self.assertEqual(port.messages, [])


if __name__ == "__main__":
    unittest.main()
