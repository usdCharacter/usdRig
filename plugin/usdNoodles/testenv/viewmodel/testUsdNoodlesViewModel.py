#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""GraphEditorViewModel, headless: input events in, frames and intents out.

No Qt, no OpenGL and no native extension: the graph is a duck-typed fake,
the model state a fake with ``subscribe``, and the editor a recorder of
the intents it was asked to execute. Each case drives the view model only
through ``InputEvent``s (or its documented methods) and asserts on the
frames it builds and the intents it returns -- the contract a widget, or
any other canvas, relies on.
"""

from __future__ import annotations

import ast
import math
import os
import unittest
from types import SimpleNamespace

from UsdNoodles import viewmodel
from UsdNoodles.model import KIND_ATTRIBUTE, LinkKey, intents
from UsdNoodles.viewmodel import (
    Button,
    EventKind,
    GraphEditorViewModel,
    InputEvent,
    Keymap,
    Modifier,
    Region,
    TextMetrics,
)
from UsdNoodles.viewmodel.internal.metrics import FixedTextMetrics
from UsdNoodles.viewmodel.internal.selection import Selection
from UsdNoodles.viewmodel.internal.settings import ViewSettings

CTRL = frozenset({Modifier.CTRL})
SHIFT = frozenset({Modifier.SHIFT})
CTRL_SHIFT = frozenset({Modifier.CTRL, Modifier.SHIFT})


def _node(x, y, w=120.0, h=80.0, z=0):
    return SimpleNamespace(
        position=(x, y), size=(w, h), zOrder=z, name="n",
        inputPins=["in"], outputPins=["out"],
        layoutPortStartY=20.0, layoutPortLineHeight=20.0,
        layoutInputCenterY=[30.0], layoutOutputCenterY=[30.0],
        inputRowKinds=[0], inputRowSlots=[0],
        outputRowKinds=[0], outputRowSlots=[0], renderer=None,
    )


def _link(src, tgt, start, end):
    return SimpleNamespace(
        sourceNodeId=src, sourcePort="out", targetNodeId=tgt, targetPort="in",
        start=start, end=end, is_relationship_link=False, isDangling=False,
        danglingDirection="", targetPropertyName="", propertyName="",
        sourcePropertyName="", is_input_link=False,
    )


def _graph():
    """A at (0, 0) and B at (400, 0), each 120x80, linked A.out -> B.in."""
    graph = SimpleNamespace(nodes={}, links=[])
    graph.nodes["/A"] = _node(0.0, 0.0, z=1)
    graph.nodes["/B"] = _node(400.0, 0.0, z=2)
    graph.links.append(_link("/A", "/B", (120.0, 30.0), (400.0, 30.0)))
    return graph


class _Editor:
    """Records what the view model asks the model to write."""

    def __init__(self):
        self.executed = []

    def execute(self, intent):
        self.executed.append(intent)


class _State:
    """Duck-typed GraphModelState: graph, revision, subscribe."""

    def __init__(self, graph):
        self.graph = graph
        self.revision = 0
        self.subscribers = []

    def subscribe(self, callback):
        self.subscribers.append(callback)
        return lambda: self.subscribers.remove(callback)

    def commit(self, **fields):
        self.revision += 1
        change = SimpleNamespace(changed_nodes=(), removed_nodes=(), remaps=(),
                                 changed_links=(), removed_links=())
        for name, value in fields.items():
            setattr(change, name, value)
        for callback in list(self.subscribers):
            callback(change)


def _vm(document=None, **kwargs):
    vm = GraphEditorViewModel(_graph() if document is None else document, **kwargs)
    vm.handle(InputEvent(EventKind.RESIZE, delta=(800.0, 600.0)))
    return vm


def _press(vm, x, y, button=Button.LEFT, modifiers=frozenset()):
    return vm.handle(InputEvent(EventKind.PRESS, (x, y), button, modifiers))


def _move(vm, x, y, button=Button.LEFT, modifiers=frozenset()):
    return vm.handle(InputEvent(EventKind.MOVE, (x, y), button, modifiers))


def _release(vm, x, y, button=Button.LEFT, modifiers=frozenset()):
    return vm.handle(InputEvent(EventKind.RELEASE, (x, y), button, modifiers))


def _key(vm, key, modifiers=frozenset()):
    return vm.handle(InputEvent(EventKind.KEY_PRESS, key=key, modifiers=modifiers))


def _kinds(produced):
    return [type(intent).__name__ for intent in produced]


class ViewportTest(unittest.TestCase):
    def test_wheel_zooms_around_the_cursor(self):
        vm = _vm()
        produced = vm.handle(InputEvent(EventKind.WHEEL, (400.0, 300.0), delta=(0.0, 120.0)))
        self.assertEqual(_kinds(produced), ["Zoom"])
        self.assertAlmostEqual(vm.viewport.zoom, 1.15)
        # The world point under the cursor stays under the cursor.
        self.assertAlmostEqual(vm.viewport.pan_x, 400.0 * (1.0 - 1.0 / 1.15))
        frame = vm.frame()
        self.assertAlmostEqual(frame.viewport.zoom, 1.15)
        world = frame.viewport.screen_to_world((400.0, 300.0))
        self.assertAlmostEqual(world[0], 400.0)
        self.assertAlmostEqual(world[1], 300.0)

    def test_zoom_is_clamped_by_graph_bounds_and_node_size(self):
        vm = _vm()
        for _ in range(60):
            vm.handle(InputEvent(EventKind.WHEEL, (0.0, 0.0), delta=(0.0, -120.0)))
        # Graph is 520 x 80: fit is min(800/520, 600/80); out to 25% of fit.
        self.assertAlmostEqual(vm.viewport.zoom, min(800.0 / 520.0, 600.0 / 80.0) * 0.25)
        for _ in range(60):
            vm.handle(InputEvent(EventKind.WHEEL, (0.0, 0.0), delta=(0.0, 120.0)))
        self.assertAlmostEqual(vm.viewport.zoom, max(800.0 / 1000.0, 600.0 / 500.0))

    def test_middle_drag_pans(self):
        vm = _vm()
        vm.viewport.zoom = 2.0
        self.assertEqual(_press(vm, 100.0, 100.0, Button.MIDDLE), ())
        produced = _move(vm, 130.0, 110.0, Button.MIDDLE)
        self.assertEqual(produced, (intents.Pan(30.0, 10.0),))
        self.assertEqual((vm.viewport.pan_x, vm.viewport.pan_y), (-15.0, -5.0))
        self.assertEqual(_release(vm, 130.0, 110.0, Button.MIDDLE), ())
        self.assertEqual(_move(vm, 200.0, 200.0, Button.NONE), ())
        self.assertEqual((vm.viewport.pan_x, vm.viewport.pan_y), (-15.0, -5.0))

    def test_space_left_drag_pans(self):
        vm = _vm()
        _key(vm, "Space")
        self.assertTrue(vm.pointer.space_pressed)
        _press(vm, 600.0, 500.0)
        self.assertEqual(_move(vm, 590.0, 500.0), (intents.Pan(-10.0, 0.0),))
        self.assertEqual(vm.viewport.pan_x, 10.0)
        vm.handle(InputEvent(EventKind.KEY_RELEASE, key="Space"))
        self.assertFalse(vm.pointer.space_pressed)

    def test_ctrl_middle_drag_zooms_around_the_press(self):
        vm = _vm()
        _press(vm, 200.0, 100.0, Button.MIDDLE, CTRL)
        produced = _move(vm, 140.0, 100.0, Button.MIDDLE, CTRL)
        self.assertEqual(produced, (intents.Zoom((200.0, 100.0), 0.5),))
        self.assertAlmostEqual(vm.viewport.zoom, 0.5)
        # The world point under the press stays under the press.
        world = vm.viewport.screen_to_world((200.0, 100.0))
        self.assertAlmostEqual(world[0], 200.0)
        self.assertAlmostEqual(world[1], 100.0)

    def test_frame_all_fits_every_node(self):
        vm = _vm()
        self.assertTrue(vm.frame_all())
        left, top, right, bottom = vm.viewport.visible_bounds()
        self.assertLessEqual(left, 0.0)
        self.assertGreaterEqual(right, 520.0)
        self.assertAlmostEqual((left + right) / 2.0, 260.0)
        self.assertAlmostEqual(vm.viewport.zoom, 800.0 / (520.0 * 1.1))

    def test_frame_selection_frames_three_times_the_selection(self):
        vm = _vm()
        vm.selection.update("replace", {"/B"}, ())
        _key(vm, "F")
        left, top, right, bottom = vm.viewport.visible_bounds()
        self.assertAlmostEqual((left + right) / 2.0, 460.0)
        self.assertAlmostEqual(vm.viewport.zoom, 800.0 / 360.0)


class NodeDragTest(unittest.TestCase):
    def test_press_drag_release_moves_by_one_set_positions(self):
        editor = _Editor()
        vm = _vm(editor=editor)
        produced = _press(vm, 60.0, 10.0)
        self.assertEqual(produced, (intents.BeginNodeDrag("/A", False),))
        self.assertEqual(vm.selection.node_ids, {"/A"})
        self.assertTrue(vm.pointer.dragging_nodes)
        self.assertEqual(_kinds(_move(vm, 110.0, 30.0)), ["UpdateNodeDrag"])
        self.assertEqual(_move(vm, 160.0, 50.0), (intents.UpdateNodeDrag(50.0, 20.0),))
        # The frame carries the drag as a transform offset: the records
        # stay put and the hit candidates move.
        frame = vm.frame()
        self.assertEqual(viewmodel.find_node(frame, "/A").position, (0.0, 0.0))
        self.assertEqual(frame.hit((200.0, 50.0)).node_id, "/A")
        self.assertIsNone(frame.hit((10.0, 5.0)))
        produced = _release(vm, 160.0, 50.0)
        expected = intents.SetPositions(
            (("/A", (100.0, 40.0)),), "Move Nodes", (("/A", (0.0, 0.0)),), warn=True)
        self.assertEqual(produced, (intents.FinishNodeDrag(), expected))
        self.assertEqual(editor.executed, [expected])
        self.assertFalse(vm.pointer.dragging_nodes)
        self.assertEqual(vm.frame().hit((10.0, 5.0)).node_id, "/A")

    def test_drag_moves_the_whole_selection(self):
        vm = _vm()
        vm.selection.update("replace", {"/A", "/B"}, ())
        _press(vm, 60.0, 10.0)
        self.assertEqual(vm.selection.node_ids, {"/A", "/B"})
        _move(vm, 70.0, 10.0)
        produced = _release(vm, 70.0, 10.0)
        self.assertEqual(produced[1].positions,
                         (("/A", (10.0, 0.0)), ("/B", (410.0, 0.0))))

    def test_click_without_moving_writes_nothing(self):
        editor = _Editor()
        vm = _vm(editor=editor)
        _press(vm, 60.0, 10.0)
        self.assertEqual(_release(vm, 60.0, 10.0), (intents.FinishNodeDrag(),))
        self.assertEqual(editor.executed, [])

    def test_ctrl_press_toggles_the_node(self):
        vm = _vm()
        vm.selection.update("replace", {"/A", "/B"}, ())
        self.assertEqual(_press(vm, 460.0, 10.0, modifiers=CTRL),
                         (intents.BeginNodeDrag("/B", True),))
        self.assertEqual(vm.selection.node_ids, {"/A"})

    def test_second_press_is_ignored_while_dragging(self):
        vm = _vm()
        _press(vm, 60.0, 10.0)
        self.assertTrue(vm.pointer.dragging_nodes)
        # A second press must not re-arm on another node or clear the
        # selection out from under the live drag.
        self.assertEqual(_press(vm, 460.0, 10.0), ())
        self.assertEqual(vm.selection.node_ids, {"/A"})
        self.assertTrue(vm.pointer.dragging_nodes)
        _move(vm, 160.0, 10.0)
        produced = _release(vm, 160.0, 10.0)
        self.assertEqual(produced[1].positions, (("/A", (100.0, 0.0)),))
        self.assertFalse(vm.pointer.dragging_nodes)

    def test_drag_offsets_are_stale_after_release(self):
        vm = _vm()
        _press(vm, 60.0, 10.0)
        _move(vm, 160.0, 10.0)
        during = vm.frame().transform_inputs
        _release(vm, 160.0, 10.0)
        after = vm.frame().transform_inputs
        self.assertEqual(after.offsets, ())
        self.assertNotEqual(after.generation, during.generation)


class MarqueeTest(unittest.TestCase):
    def test_empty_press_clears_and_marquee_selects(self):
        vm = _vm()
        vm.selection.update("replace", {"/A"}, ())
        produced = _press(vm, 380.0, -20.0)
        self.assertEqual(produced, (intents.ClearSelection(),
                                    intents.BeginMarquee((380.0, -20.0), "replace")))
        self.assertEqual(vm.selection.node_ids, set())
        self.assertTrue(vm.marquee.active)
        self.assertEqual(_move(vm, 600.0, 120.0), (intents.UpdateMarquee((600.0, 120.0)),))
        self.assertEqual(vm.selection.node_ids, {"/B"})
        self.assertEqual(_release(vm, 600.0, 120.0), (intents.FinishMarquee(),))
        self.assertFalse(vm.marquee.active)
        self.assertEqual(vm.selection.node_ids, {"/B"})
        self.assertEqual(vm.frame().nodes[1].selected, True)

    def test_ctrl_marquee_adds_to_the_selection(self):
        vm = _vm()
        vm.selection.update("replace", {"/A"}, ())
        produced = _press(vm, 380.0, -20.0, modifiers=CTRL)
        self.assertEqual(produced, (intents.BeginMarquee((380.0, -20.0), "union"),))
        _move(vm, 600.0, 120.0, modifiers=CTRL)
        self.assertEqual(vm.selection.node_ids, {"/A", "/B"})

    def test_tiny_marquee_selects_from_its_base_only(self):
        vm = _vm()
        _press(vm, 130.0, 100.0)
        _move(vm, 131.0, 101.0)
        self.assertEqual(vm.selection.node_ids, set())
        self.assertEqual(vm.selection.link_keys, set())

    def test_marquee_over_a_link_selects_its_key(self):
        vm = _vm()
        _press(vm, 200.0, 0.0)
        _move(vm, 300.0, 60.0)
        self.assertEqual(vm.selection.node_ids, set())
        (key,) = vm.selection.link_keys
        self.assertIsInstance(key, LinkKey)
        self.assertEqual((key.kind, key.source_id, key.target_id),
                         (KIND_ATTRIBUTE, "/A", "/B"))
        (link_id,) = vm.interaction_state().selected_links
        self.assertEqual((link_id.source_id, link_id.target_id), ("/A", "/B"))

    def test_marquee_grows_shrinks_and_drops_below_the_threshold(self):
        # The view-model form of the widget's grow / shrink-past-base /
        # shrink-below-threshold sequence: selection tracks the rectangle
        # on every move, and a rectangle under the drag threshold selects
        # only its base.
        vm = _vm()
        _press(vm, -20.0, -20.0)
        _move(vm, 600.0, 120.0)
        self.assertEqual(vm.selection.node_ids, {"/A", "/B"})
        _move(vm, 300.0, 120.0)
        self.assertEqual(vm.selection.node_ids, {"/A"})
        _move(vm, -19.0, -19.0)
        self.assertEqual(vm.selection.node_ids, set())
        self.assertEqual(vm.selection.link_keys, set())
        self.assertEqual([n.selected for n in vm.frame().nodes], [False, False])

    def test_tiny_ctrl_marquee_keeps_its_base(self):
        vm = _vm()
        vm.selection.update("replace", {"/A"}, ())
        _press(vm, 380.0, -20.0, modifiers=CTRL)
        _move(vm, 600.0, 120.0, modifiers=CTRL)
        self.assertEqual(vm.selection.node_ids, {"/A", "/B"})
        _move(vm, 381.0, -19.0, modifiers=CTRL)
        self.assertEqual(vm.selection.node_ids, {"/A"})

class HoverGatingTest(unittest.TestCase):
    """Hover is picked only while no gesture owns the pointer (the
    view-model form of the widget's hover gating during drags and pans)."""

    def _hover_after(self, vm, x, y, button):
        before = (vm.hover.node_id, vm.hover.port, vm.hover.link_index)
        _move(vm, x, y, button)
        return before, (vm.hover.node_id, vm.hover.port, vm.hover.link_index)

    def test_hover_suppressed_during_node_drag(self):
        vm = _vm()
        _press(vm, 60.0, 10.0)
        before, after = self._hover_after(vm, 460.0, 10.0, Button.LEFT)
        self.assertTrue(vm.pointer.dragging_nodes)
        self.assertEqual(after, before)
        self.assertNotEqual(vm.hover.node_id, "/B")

    def test_hover_suppressed_during_middle_button_pan(self):
        vm = _vm()
        _press(vm, 260.0, 300.0, Button.MIDDLE)
        before, after = self._hover_after(vm, 460.0, 10.0, Button.MIDDLE)
        self.assertEqual(after, before)

    def test_hover_suppressed_during_space_left_pan(self):
        vm = _vm()
        _key(vm, "Space")
        _press(vm, 260.0, 300.0)
        before, after = self._hover_after(vm, 460.0, 10.0, Button.LEFT)
        self.assertEqual(after, before)

    def test_hover_resumes_after_the_gesture(self):
        vm = _vm()
        _press(vm, 260.0, 300.0, Button.MIDDLE)
        _move(vm, 270.0, 300.0, Button.MIDDLE)
        _release(vm, 270.0, 300.0, Button.MIDDLE)
        # The pan moved the view by (10, 0): B's screen box starts at 410.
        _move(vm, 470.0, 10.0, Button.NONE)
        self.assertEqual(vm.hover.node_id, "/B")


class KeymapTest(unittest.TestCase):
    def test_default_bindings(self):
        keymap = Keymap.defaults()
        self.assertEqual(keymap.action_for("a", CTRL), "selectAll")
        self.assertEqual(keymap.action_for("L", CTRL_SHIFT), "toggleLinks")
        self.assertEqual(keymap.action_for("L"), "autoLayout")
        self.assertEqual(keymap.action_for("Z", CTRL_SHIFT), "redo")
        self.assertEqual(keymap.action_for("["), "navigateBackward")
        self.assertIsNone(keymap.action_for("Q"))

    def test_settings_rebind_a_shortcut(self):
        keymap = Keymap.from_settings({"shortcutSelectAll": "Ctrl+Shift+A",
                                       "shortcutFrameAll": ""})
        self.assertEqual(keymap.action_for("A", CTRL_SHIFT), "selectAll")
        self.assertIsNone(keymap.action_for("A", CTRL))
        self.assertIsNone(keymap.action_for("F", CTRL_SHIFT))

    def test_keys_produce_intents(self):
        editor = _Editor()
        vm = _vm(editor=editor)
        self.assertEqual(_key(vm, "A", CTRL), (intents.SelectAll(),))
        self.assertEqual(vm.selection.node_ids, {"/A", "/B"})
        self.assertEqual(_key(vm, "Escape"), (intents.ClearSelection(),))
        self.assertEqual(vm.selection.node_ids, set())
        self.assertEqual(_key(vm, "L"), (intents.AutoLayout(),))
        self.assertEqual(_key(vm, "Z", CTRL), (intents.Undo(),))
        self.assertEqual(_key(vm, "Y", CTRL), (intents.Redo(),))
        self.assertEqual(_key(vm, "]"), (intents.Navigate("forward"),))
        # Nothing selected: delete produces no write.
        self.assertEqual(_key(vm, "Delete"), (intents.DeleteSelection(),))
        self.assertEqual(editor.executed, [])

    def test_delete_writes_one_delete_for_nodes_and_links(self):
        editor = _Editor()
        vm = _vm(editor=editor)
        vm.selection.update("replace", {"/B"},
                            {LinkKey.from_link(vm.live_links()[0])})
        produced = _key(vm, "Backspace")
        self.assertEqual(_kinds(produced), ["DeleteSelection", "Delete"])
        delete = produced[1]
        self.assertEqual(delete.paths, ("/B",))
        (removal,) = delete.links
        self.assertEqual((removal.endpoints.source_id, removal.endpoints.target_id),
                         ("/A", "/B"))
        self.assertEqual(editor.executed, [delete])

    def test_display_toggles_reach_the_frame(self):
        vm = _vm()
        self.assertEqual(_key(vm, "L", CTRL_SHIFT), ())
        self.assertFalse(vm.display.draw_links)
        self.assertFalse(vm.frame().draw_links)
        _key(vm, "G")
        self.assertEqual(vm.display.link_dimming.target, 0.0)
        _key(vm, "N", CTRL_SHIFT)
        _key(vm, "T", CTRL_SHIFT)
        self.assertEqual((vm.display.draw_nodes, vm.display.draw_text), (False, False))


class StateAndLifetimeTest(unittest.TestCase):
    def test_invalidate_listeners(self):
        vm = _vm()
        calls = []
        unsubscribe = vm.on_invalidate(lambda: calls.append(1))
        _move(vm, 5.0, 5.0, Button.NONE)
        self.assertEqual(calls, [1])
        unsubscribe()
        _move(vm, 6.0, 6.0, Button.NONE)
        self.assertEqual(calls, [1])

    def test_hover_follows_the_pointer(self):
        vm = _vm()
        _move(vm, 460.0, 10.0, Button.NONE)
        self.assertEqual(vm.hover.node_id, "/B")
        self.assertEqual(vm.frame().node_under_cursor, "/B")
        _move(vm, 260.0, 30.0, Button.NONE)
        self.assertEqual((vm.hover.node_id, vm.hover.link_index), ("", 0))
        _move(vm, 260.0, 300.0, Button.NONE)
        self.assertEqual((vm.hover.node_id, vm.hover.link_index), ("", -1))

    def test_model_state_publications_reach_frames(self):
        graph = _graph()
        state = _State(graph)
        vm = _vm(state)
        first = vm.frame()
        graph.nodes["/B"].position = (420.0, 0.0)
        state.commit(changed_nodes=("/B",))
        second = vm.frame()
        self.assertEqual((first.revision, second.revision), (0, 1))
        self.assertIs(viewmodel.find_node(second, "/A"), viewmodel.find_node(first, "/A"))
        self.assertEqual(viewmodel.find_node(second, "/B").position, (420.0, 0.0))
        vm.close()
        self.assertEqual(state.subscribers, [])
        # A closed view model still answers from its retained frame.
        self.assertEqual(second.hit((440.0, 10.0)).node_id, "/B")

    def test_handle_after_close_is_a_noop(self):
        vm = _vm()
        _press(vm, 60.0, 10.0)
        vm.close()
        # Input after close changes nothing and produces nothing; the
        # retained frame above is the only thing still answered.
        self.assertEqual(_press(vm, 460.0, 10.0), ())
        self.assertEqual(vm.selection.node_ids, {"/A"})
        self.assertEqual(_move(vm, 100.0, 100.0, Button.NONE), ())
        self.assertEqual(vm.hover.node_id, "")

    def test_settings_come_from_the_config(self):
        vm = GraphEditorViewModel(_graph(), settings={"linkLineWidth": 4.0,
                                                      "panAnimationSpeed": 3.0})
        self.assertEqual(vm.settings.linkLineWidth, 4.0)
        self.assertEqual(vm.viewport.pan_x_anim.speed, 3.0)
        self.assertEqual(vm.frame().hit_params.link_line_width, 4.0)
        defaults = ViewSettings()
        self.assertEqual(defaults.linkLineWidth, 12.0)
        self.assertEqual(defaults.valueWriteMode, "auto")
        self.assertEqual(GraphEditorViewModel.SETTING_KEYS, ViewSettings.__slots__)
        self.assertIn("linkLineWidth", GraphEditorViewModel.SETTING_KEYS)
        vm.reload_settings({"linkLineWidth": 6.0})
        self.assertEqual(vm.settings.linkLineWidth, 6.0)

    def test_animated_pan_settles_on_target(self):
        vm = _vm()
        vm.viewport.center_on((460.0, 40.0), animate=True, speed=18.0)
        self.assertTrue(vm.viewport.pan_animating)
        for _ in range(200):
            vm.viewport.step(1.0 / 60.0)
            vm.viewport.settle_pan()
        self.assertFalse(vm.viewport.pan_animating)
        self.assertEqual((vm.viewport.pan_x, vm.viewport.pan_y), (60.0, -260.0))

    def test_selection_modes(self):
        selection = Selection({"/A"})
        selection.update("union", {"/B"}, ())
        self.assertEqual(selection.node_ids, {"/A", "/B"})
        selection.update("toggle", {"/A"}, ())
        self.assertEqual(selection.node_ids, {"/B"})
        base = selection.copy()
        selection.marquee(base, "union", {"/C"}, ())
        self.assertEqual(selection.node_ids, {"/B", "/C"})
        self.assertEqual(base.node_ids, {"/B"})
        with self.assertRaises(ValueError):
            selection.update("bogus", (), ())

    def test_metrics_and_regions(self):
        metrics = FixedTextMetrics(advance=0.5)
        self.assertIsInstance(metrics, TextMetrics)
        self.assertEqual(metrics.text_width("abcd", 10.0), 20.0)
        region = Region.from_bounds((0.0, 0.0, 10.0, 5.0))
        self.assertTrue(region.contains((10.0, 5.0)))
        self.assertTrue(region.intersects(Region(9.0, 4.0, 3.0, 3.0)))
        self.assertFalse(region.intersects(Region(11.0, 0.0, 1.0, 1.0)))
        self.assertTrue(math.isclose(region.bounds[2], 10.0))


class LayerContractTest(unittest.TestCase):
    def test_view_model_imports_no_toolkit(self):
        root = os.path.dirname(viewmodel.__file__)
        forbidden = ("PySide", "Qt", "OpenGL", "Usdviewq")
        seen = 0
        for directory, _, files in os.walk(root):
            for name in files:
                if not name.endswith(".py"):
                    continue
                seen += 1
                with open(os.path.join(directory, name), encoding="utf-8") as handle:
                    tree = ast.parse(handle.read())
                for node in ast.walk(tree):
                    if isinstance(node, ast.Import):
                        modules = [alias.name for alias in node.names]
                    elif isinstance(node, ast.ImportFrom):
                        modules = [node.module or ""]
                    else:
                        continue
                    for module in modules:
                        self.assertFalse(
                            any(part in module for part in forbidden),
                            "%s imports %s" % (name, module))
        self.assertGreater(seen, 10)

    def test_input_events_are_normalized(self):
        event = InputEvent(EventKind.PRESS, (1, 2), Button.LEFT, [Modifier.CTRL])
        self.assertEqual(event.position, (1.0, 2.0))
        self.assertTrue(event.ctrl)
        self.assertFalse(event.shift)
        self.assertIsInstance(event.modifiers, frozenset)



class CanvasPassRecordsTest(unittest.TestCase):
    """What the canvas passes read travels in the frame (plan stage 6):
    the display toggles, the value font size, the value-cell flash with
    its start and end times, the group stickers and the port-highlight
    inputs."""

    def test_display_toggles_and_settings_reach_the_frame(self):
        vm = GraphEditorViewModel(_graph(), settings={
            "showMinimap": False, "portRingThickness": 3.0,
            "portHoverColor": [0.0, 1.0, 0.0, 1.0]})
        vm.display.draw_nodes = False
        frame = vm.frame(time=1.0)
        self.assertFalse(frame.draw_nodes)
        self.assertTrue(frame.draw_text)
        self.assertFalse(frame.show_minimap)
        self.assertEqual(frame.stickers, ())
        self.assertEqual(frame.port_highlights.ring_thickness, 3.0)
        self.assertEqual(frame.port_highlights.hover_color, (0.0, 1.0, 0.0, 1.0))

    def test_hover_and_link_drag_reach_the_port_highlights(self):
        vm = GraphEditorViewModel(_graph())
        vm.hover.port = ("/A", "out", True)
        vm.link_drag.active = True
        vm.link_drag.source_node = "/A"
        vm.link_drag.source_port = "out"
        vm.link_drag.source_is_output = True
        record = vm.frame(time=1.0).port_highlights
        self.assertEqual(record.hovered_port, ("/A", "out", True))
        self.assertEqual(
            (record.dragging_link, record.source_node, record.source_port,
             record.source_is_output), (True, "/A", "out", True))

    def test_the_flash_runs_until_its_end_time(self):
        vm = GraphEditorViewModel(_graph())
        flash = vm.start_flash("/A", "radius", now=10.0)
        self.assertEqual((flash.start_time, flash.end_time, flash.kind),
                         (10.0, 10.0 + 0.12, "commit"))
        self.assertIs(vm.frame(time=10.05).overlay.flash, flash)
        self.assertIs(vm.frame(time=10.05).animations.flash, flash)
        self.assertIsNone(vm.frame(time=10.12).overlay.flash)
        self.assertTrue(flash.running(10.11))
        self.assertFalse(flash.running(10.12))
        error = vm.start_flash("/A", "radius", "error", now=20.0)
        self.assertEqual(error.end_time, 20.0 + 0.6)
        vm.clear_flash()
        self.assertIsNone(vm.frame(time=20.1).overlay.flash)

    def test_frame_records_are_plain(self):
        from UsdNoodles.viewmodel import PortHighlightRecord, StickerRecord

        record = PortHighlightRecord(hovered_port=["/A", 3, 0],
                                     connected_fill=[1, 0, 0, 1])
        self.assertEqual(record.hovered_port, ("/A", "3", False))
        self.assertEqual(record.connected_fill, (1, 0, 0, 1))
        sticker = StickerRecord(position=[1, 2], size=[3, 4], color=[0.1, 0.2, 0.3])
        self.assertEqual((sticker.position, sticker.size, sticker.color),
                         ((1.0, 2.0), (3.0, 4.0), (0.1, 0.2, 0.3)))


class SelectionReadsTest(unittest.TestCase):
    """The session's _selectedNodes / _selectedLinks read these."""

    @staticmethod
    def _link(source, target):
        return SimpleNamespace(
            sourceNodeId=source, targetNodeId=target, sourcePort="out",
            targetPort="in", propertyName="inputs:in", is_input_link=True,
        )

    def test_selected_node_ids_is_the_selection_set(self):
        vm = GraphEditorViewModel()
        vm.selection.update("replace", ("/A", "/B"), ())
        self.assertIs(vm.selected_node_ids(), vm.selection.node_ids)
        self.assertEqual(vm.selected_node_ids(), {"/A", "/B"})

    def test_selected_link_indices_follow_the_link_keys(self):
        vm = GraphEditorViewModel()
        links = [self._link("/A", "/B"), self._link("/B", "/C"), self._link("/C", "/D")]
        self.assertEqual(vm.selected_link_indices(links), set())
        vm.selection.update("replace", (), (LinkKey.from_link(links[1]),))
        self.assertEqual(vm.selected_link_indices(links), {1})
        self.assertEqual(vm.selected_link_indices(links[:1]), set())


if __name__ == "__main__":
    unittest.main()
