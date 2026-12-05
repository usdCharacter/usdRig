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


if __name__ == "__main__":
    unittest.main()
