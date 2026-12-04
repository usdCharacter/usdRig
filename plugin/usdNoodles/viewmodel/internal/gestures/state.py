#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Gesture and display state the widget used to keep on itself.

Each class is a plain bag of the attributes ``GraphView.__init__`` used
to set, under the same initial values (plan stage 5). The editor session
reaches them through forwarding properties (``api/internal/session.py``),
so code that still says ``session.draggingNodes`` reads and writes the view
model; new code reads ``viewModel.pointer.dragging_nodes`` directly.
Values that are toolkit objects (Qt points, timers, text-input widgets,
native link records) stay on the widget.
"""

from ..viewport import animated


class DisplayState:
    """What the canvas draws: links, nodes, text, and the link dimming."""

    def __init__(self, animator=None):
        self.draw_links = True
        self.draw_nodes = True
        self.draw_text = True
        self.link_dimming = animated(animator, 1.0, 1.0)

    def set_link_dimming(self, enabled):
        self.link_dimming.target = 1.0 if enabled else 0.0

    @property
    def link_dimming_enabled(self):
        return self.link_dimming.target > 0.0


class PointerState:
    """Buttons, keys and drags in progress."""

    def __init__(self):
        self.dragging_nodes = False
        self.space_pressed = False
        self.ctrl_on_press = False
        self.press_position = (0.0, 0.0)
        self.last_position = (0.0, 0.0)
        self.panning = False
        self.zooming = False
        self.press_zoom = 1.0
        self.drag_origin = None
        self.drag_offset = (0.0, 0.0)


class HoverState:
    """What the pointer is over."""

    def __init__(self):
        self.node_id = ""
        self.link_index = -1
        self.port = None  # (node_id, port_name, is_output) or None
        self.value = None  # (node_id, property, component) or None
        self.tooltip_property = None  # (node_id, pin_name) or None


class LinkDragState:
    """A link being dragged out of a port."""

    def __init__(self):
        self.active = False
        self.source_node = None
        self.source_port = None
        self.source_is_output = None
        self.cursor = None
        self.valid_target = False
        self.synthetic_target = None
        self.resolved_target = None


class ReconnectState:
    """A link picked up by its arrowhead to reconnect or disconnect."""

    def __init__(self):
        self.active = False
        self.old_source_node = None
        self.old_source_port = None
        self.old_target_node = None
        self.old_target_port = None
        self.old_source_property = ""
        self.old_target_property = ""
        self.capture = None


class EditState:
    """In-place edits: rename, value edit and the value mung."""

    def __init__(self):
        self.renaming_node = ""
        self.value_target = None
        self.value_fresh = True
        self.value_error = False
        self.mung = None
        self.mung_active = False
        self.time_code = None


class NavigationState:
    """Keyboard navigation memory along links and pins."""

    def __init__(self):
        self.last_jump_direction = "target"
        self.last_selected_node = None
        self.last_pin_index = -1
        self.last_link_cycle_index = 0
        self.last_input_link_index = -1
        self.last_output_link_index = -1
        self.last_dangling_link_index = -1
        self.dangling_follow_count = 0
