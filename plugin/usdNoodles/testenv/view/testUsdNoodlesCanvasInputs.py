#!/pxrpythonsubst
#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""The widget's canvas port: the adapters that detach a frame's viewport
and interaction state from a (stub) GraphView, and ``WidgetCanvas``.

The adapters moved from graphview/frame.py to graphview/canvas_inputs.py
with plan stage 5, and to view/internal/canvas_inputs.py with plan stage 6;
their case moved here from testUsdNoodlesFrame.py.
Runs without Qt, OpenGL or the native extension.
"""

import unittest
from types import SimpleNamespace

from UsdNoodles.view.internal import canvas_inputs


class CanvasInputsTest(unittest.TestCase):
    def test_adapters_read_a_stub_view(self):
        view = SimpleNamespace(
            panX=4.0,
            panY=6.0,
            zoom=2.0,
            width=lambda: 400,
            height=300,
            _selection=SimpleNamespace(
                node_ids={"B", "A"}, link_keys=set()
            ),
            nodeIdUnderCursor="A",
            _linkUnderCursor=3,
            _hoveredPort=("A", "out", True),
            _valueHover=("A", "p", 1),
            _cachedLinkLineWidth=10.0,
            _cachedShowAttributeValues=True,
            _cachedValueMinPixelHeight=5.0,
            textChanged=True,
            _currentTimeCode=None,
            _panXAnim=SimpleNamespace(current=1.0, target=9.0, speed=4.0),
            _panYAnim=SimpleNamespace(current=2.0, target=8.0, speed=4.0),
            _panAnimating=True,
            linkDimming=SimpleNamespace(current=0.5),
            marqueeActive=True,
            marqueeStart=(0.0, 0.0),
            marqueeCurrent=(50.0, 40.0),
            _renamingNodeId="B",
            _valueFlash=("A", "p", 2, 999.0, "commit"),
            nodeCreationHotbox=SimpleNamespace(
                is_visible=True, rect=(1.0, 2.0, 3.0, 4.0)
            ),
        )
        view.session = view
        viewport = canvas_inputs.viewport_from_view(view)
        self.assertEqual(
            (viewport.pan_x, viewport.pan_y, viewport.zoom),
            (4.0, 6.0, 2.0),
        )
        self.assertEqual((viewport.width, viewport.height), (400.0, 300.0))
        state = canvas_inputs.interaction_state_from_view(view)
        self.assertEqual(state.selected_nodes, ("A", "B"))
        self.assertEqual(state.node_under_cursor, "A")
        self.assertEqual(state.link_under_cursor, 3)
        self.assertEqual(state.hovered_port, ("A", "out", True))
        self.assertEqual(state.value_hover, ("A", "p", 1))
        self.assertEqual(state.link_line_width, 10.0)
        self.assertTrue(state.content_changed)
        self.assertEqual(
            (state.pan.current_x, state.pan.target_x, state.pan.speed),
            (1.0, 9.0, 4.0),
        )
        self.assertTrue(state.pan.animating)
        self.assertEqual(state.link_dimming, 0.5)
        self.assertEqual(
            state.overlay.marquee_rect, (0.0, 0.0, 50.0, 40.0)
        )
        self.assertEqual(state.overlay.rename_node_id, "B")
        self.assertEqual(state.overlay.flash.node_id, "A")
        self.assertTrue(state.hotbox.visible)
        legacy = SimpleNamespace(_valueFlash=("A", "p", 999.0, "commit"))
        legacy.session = legacy
        adapted = canvas_inputs.interaction_state_from_view(legacy)
        self.assertEqual(
            (adapted.overlay.flash.component, adapted.overlay.flash.kind),
            (0, "commit"),
        )

    def test_widget_canvas_reads_the_widget(self):
        calls = []
        graph = SimpleNamespace(nodes={}, links=[])
        renderer = object()
        widget = SimpleNamespace(
            nodeGraph=graph,
            _currentTimeCode=24.0,
            defaultRenderer=renderer,
            _updateAnimator=lambda: calls.append("animator"),
            _updatePanAnimation=lambda: calls.append("pan"),
            panX=1.0, panY=2.0, zoom=3.0, width=lambda: 30, height=lambda: 20,
        )
        widget.session = widget
        canvas = canvas_inputs.WidgetCanvas(widget)
        self.assertIs(canvas.graph(), graph)
        self.assertEqual(canvas.time_code(), 24.0)
        self.assertIs(canvas.default_renderer(), renderer)
        canvas.advance_animations()
        self.assertEqual(calls, ["animator", "pan"])
        self.assertIsNone(canvas.graph_bounds())
        viewport = canvas.viewport()
        self.assertEqual((viewport.pan_x, viewport.zoom, viewport.width),
                         (1.0, 3.0, 30.0))


class LinkColorsTest(unittest.TestCase):
    """The configured link colours reach the frame (they used to stay at
    the frame's defaults: the adapter read ``_cachedLink<Name>Color`` off
    the widget, which has no such attributes)."""

    COLORS = {
        "linkHoveredColor": [0.1, 0.2, 0.3, 1.0],
        "linkSelectedColor": [0.2, 0.3, 0.4, 1.0],
        "linkAttributeBaseColor": [0.3, 0.4, 0.5],
        "linkRelationshipBaseColor": [0.4, 0.5, 0.6, 0.5],
        "linkHighlightedColor": [0.5, 0.6, 0.7, 1.0],
    }

    def _view(self, config):
        from UsdNoodles.viewmodel import GraphEditorViewModel

        session = SimpleNamespace(viewModel=GraphEditorViewModel(settings=config))
        return SimpleNamespace(session=session)

    def test_the_config_colours_reach_the_frame_in_pass_order(self):
        state = canvas_inputs.interaction_state_from_view(self._view(self.COLORS))
        self.assertEqual(state.link_colors, (
            (0.1, 0.2, 0.3, 1.0), (0.2, 0.3, 0.4, 1.0), (0.3, 0.4, 0.5),
            (0.4, 0.5, 0.6, 0.5), (0.5, 0.6, 0.7, 1.0)))

    def test_a_settings_reload_reaches_the_next_frame(self):
        view = self._view({})
        view.session.viewModel.reload_settings(self.COLORS)
        state = canvas_inputs.interaction_state_from_view(view)
        self.assertEqual(state.link_colors[3], (0.4, 0.5, 0.6, 0.5))

    def test_the_headless_frame_carries_them_too(self):
        from UsdNoodles.viewmodel import GraphEditorViewModel

        view_model = GraphEditorViewModel(settings=self.COLORS)
        self.assertEqual(view_model.interaction_state().link_colors[0],
                         (0.1, 0.2, 0.3, 1.0))

    def test_unconfigured_colours_match_the_frame_defaults(self):
        from UsdNoodles.viewmodel import InteractionState

        default = InteractionState.__dataclass_fields__["link_colors"].default
        self.assertEqual(
            canvas_inputs.interaction_state_from_view(self._view(None)).link_colors,
            default)
        stub = SimpleNamespace(session=SimpleNamespace())
        self.assertEqual(
            canvas_inputs.interaction_state_from_view(stub).link_colors, default)


class AdvanceAnimationsTest(unittest.TestCase):
    """``WidgetCanvas.advance_animations`` runs the session's animator step
    and pan settle (it used to ask the widget, which has neither)."""

    def test_the_session_steps_run_in_order(self):
        calls = []
        session = SimpleNamespace(
            _updateAnimator=lambda: calls.append("animator"),
            _updatePanAnimation=lambda: calls.append("pan"),
        )
        widget = SimpleNamespace(session=session)
        canvas_inputs.WidgetCanvas(widget).advance_animations()
        self.assertEqual(calls, ["animator", "pan"])

    def test_the_handler_steps_advance_the_animator_and_settle_the_pan(self):
        from UsdNoodles.viewmodel import SessionHandlers as handlers

        steps = []

        class Timer:
            valid = False

            def isValid(self):
                return self.valid

            def start(self):
                self.valid = True

        session = SimpleNamespace(
            frameTimer=Timer(),
            animator=SimpleNamespace(update=steps.append),
            _panAnimating=True,
            _panXAnim=SimpleNamespace(current=9.8, target=10.0),
            _panYAnim=SimpleNamespace(current=-4.9, target=-5.0),
            panX=0.0, panY=0.0,
        )
        session._updateAnimator = lambda: handlers._updateAnimator(session)
        session._updatePanAnimation = lambda: handlers._updatePanAnimation(session)
        canvas_inputs.WidgetCanvas(SimpleNamespace(session=session)).advance_animations()
        self.assertEqual(steps, [0])
        self.assertEqual((session.panX, session.panY), (10.0, -5.0))
        self.assertFalse(session._panAnimating)

    def test_a_widget_without_a_session_steps_nothing(self):
        canvas_inputs.WidgetCanvas(SimpleNamespace(session=None)).advance_animations()


class _Session(SimpleNamespace):
    """A stand-in session with the port-highlight state the adapter reads."""

    def __init__(self, **fields):
        values = dict(
            _hoveredPort=None,
            _portHighlightsDirty=False,
            textChanged=False,
            draggingNodes=False,
            _draggingLink=False,
            _dragLinkSourceNode=None,
            _dragLinkSourcePort=None,
            _dragLinkSourceIsOutput=False,
            _cachedPortRingThickness=1,
            _cachedPortConnectedFillColor=(1, 1, 1, 1),
            _cachedPortConnectedRingColor=(1, 1, 1, 1),
            _cachedPortDisconnectedFillColor=(0, 0, 0, 1),
            _cachedPortDisconnectedRingColor=(0, 0, 0, 1),
            _cachedPortHoverColor=(1, 1, 0, 1),
        )
        values.update(fields)
        super().__init__(**values)


def _state(**fields):
    session = _Session(**fields)
    return canvas_inputs.interaction_state_from_view(SimpleNamespace(session=session))


class PortHighlightRecordTest(unittest.TestCase):
    """The port-highlight pass's inputs travel in the frame (ported from
    the retired ``_renderPortHighlightsCpp`` cases in
    testUsdNoodlesPinDragInteractions)."""

    def test_drag_endpoint_reaches_the_record(self):
        record = _state(_draggingLink=True, _dragLinkSourceNode="/A",
                        _dragLinkSourcePort="in").port_highlights
        self.assertEqual(
            (record.dragging_link, record.source_node, record.source_port,
             record.source_is_output),
            (True, "/A", "in", False))
        self.assertTrue(record.geometry_changed)

    def test_idle_frame_keeps_cached_geometry(self):
        record = _state().port_highlights
        self.assertFalse(record.dragging_link)
        self.assertEqual((record.source_node, record.source_port), ("", ""))
        self.assertIsNone(record.hovered_port)
        self.assertFalse(record.geometry_changed)

    def test_each_geometry_source_rebuilds(self):
        for fields in ({"_portHighlightsDirty": True}, {"textChanged": True},
                       {"draggingNodes": True}):
            with self.subTest(fields=fields):
                self.assertTrue(_state(**fields).port_highlights.geometry_changed)

    def test_hover_and_appearance(self):
        record = _state(_hoveredPort=("/A", "out", 1)).port_highlights
        self.assertEqual(record.hovered_port, ("/A", "out", True))
        self.assertEqual(record.ring_thickness, 1)
        self.assertEqual(list(record.connected_fill), [1, 1, 1, 1])
        self.assertEqual(list(record.hover_color), [1, 1, 0, 1])


class StickerRecordTest(unittest.TestCase):
    def test_stickers_detach_from_the_session(self):
        sticker = SimpleNamespace(
            name="Arm", position=(1.0, 2.0), size=(30.0, 40.0),
            getColorRGB=lambda: (0.1, 0.2, 0.3), cornerRadius=8.0,
            strokeColor=(0.0, 0.0, 0.0, 0.5))
        state = _state(groupStickers=[sticker])
        (record,) = state.stickers
        self.assertEqual(
            (record.name, record.position, record.size, record.color,
             record.corner_radius, record.stroke_color),
            ("Arm", (1.0, 2.0), (30.0, 40.0), (0.1, 0.2, 0.3), 8.0,
             (0.0, 0.0, 0.0, 0.5)))

    def test_no_stickers(self):
        self.assertEqual(_state().stickers, ())
        self.assertEqual(_state(groupStickers=[]).stickers, ())


class DisplayFlagsTest(unittest.TestCase):
    def test_flags_come_from_the_view_model_and_settings(self):
        from UsdNoodles.viewmodel import GraphEditorViewModel

        view_model = GraphEditorViewModel(settings={"showMinimap": False})
        view_model.display.draw_text = False
        state = _state(viewModel=view_model, _cachedShowMinimap=False)
        self.assertTrue(state.draw_nodes)
        self.assertFalse(state.draw_text)
        self.assertFalse(state.show_minimap)


class FlashTest(unittest.TestCase):
    """The value-cell flash is the view model's, and the frame carries it
    with its start and end times."""

    def test_the_view_model_flash_reaches_the_frame(self):
        from UsdNoodles.viewmodel import GraphEditorViewModel

        view_model = GraphEditorViewModel()
        flash = view_model.start_flash("/A", "radius", "commit", now=100.0)
        self.assertEqual((flash.start_time, flash.end_time), (100.0, 100.12))
        state = _state(viewModel=view_model)
        self.assertIs(state.overlay.flash, flash)
        view_model.clear_flash()
        self.assertIsNone(_state(viewModel=view_model).overlay.flash)


if __name__ == "__main__":
    unittest.main()
