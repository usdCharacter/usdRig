#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""GraphView's interaction state, forwarded to its view model.

Plan stage 5 moved the camera, selection, gesture, display and per-frame
settings state off the widget into ``GraphEditorViewModel``. The widget
code that still reads ``view.zoom`` or writes ``view.draggingNodes``
keeps working through the properties this module installs on the
``GraphView`` class: each old attribute name reads and writes one
attribute of ``view.viewModel``. The table is the map from the old
names to the new places; new code reads the view model directly.
"""

from UsdNoodles.viewmodel import GraphEditorViewModel, ViewSettings

from .canvas_inputs import WidgetCanvas

# (widget attribute, view-model part, attribute of that part); a part of
# None means the view model's own attribute.
FORWARDED = (
    ("zoom", "viewport", "zoom"),
    ("panX", "viewport", "pan_x"),
    ("panY", "viewport", "pan_y"),
    ("_panXAnim", "viewport", "pan_x_anim"),
    ("_panYAnim", "viewport", "pan_y_anim"),
    ("_panAnimating", "viewport", "pan_animating"),
    ("drawLinks", "display", "draw_links"),
    ("drawNodes", "display", "draw_nodes"),
    ("drawText", "display", "draw_text"),
    ("linkDimming", "display", "link_dimming"),
    ("_selection", None, "selection"),
    ("_marqueeBase", "marquee", "base"),
    ("_marqueeMode", "marquee", "mode"),
    ("marqueeActive", "marquee", "active"),
    ("draggingNodes", "pointer", "dragging_nodes"),
    ("spacePressed", "pointer", "space_pressed"),
    ("ctrlPressedOnMouseDown", "pointer", "ctrl_on_press"),
    ("nodeIdUnderCursor", "hover", "node_id"),
    ("_linkUnderCursor", "hover", "link_index"),
    ("_hoveredPort", "hover", "port"),
    ("_valueHover", "hover", "value"),
    ("_tooltipProperty", "hover", "tooltip_property"),
    ("_draggingLink", "link_drag", "active"),
    ("_dragLinkSourceNode", "link_drag", "source_node"),
    ("_dragLinkSourcePort", "link_drag", "source_port"),
    ("_dragLinkSourceIsOutput", "link_drag", "source_is_output"),
    ("_dragLinkCursorPos", "link_drag", "cursor"),
    ("_dragLinkValidTarget", "link_drag", "valid_target"),
    ("_dragLinkSyntheticTarget", "link_drag", "synthetic_target"),
    ("_dragLinkResolvedTarget", "link_drag", "resolved_target"),
    ("_reconnectingLink", "reconnect", "active"),
    ("_reconnectOldSourceNodeId", "reconnect", "old_source_node"),
    ("_reconnectOldSourcePort", "reconnect", "old_source_port"),
    ("_reconnectOldTargetNodeId", "reconnect", "old_target_node"),
    ("_reconnectOldTargetPort", "reconnect", "old_target_port"),
    ("_reconnectOldSourcePropertyName", "reconnect", "old_source_property"),
    ("_reconnectOldTargetPropertyName", "reconnect", "old_target_property"),
    ("_reconnectCapture", "reconnect", "capture"),
    ("_renamingNodeId", "edit", "renaming_node"),
    ("_valueEditTarget", "edit", "value_target"),
    ("_valueEditFresh", "edit", "value_fresh"),
    ("_valueEditError", "edit", "value_error"),
    ("_mungState", "edit", "mung"),
    ("_mungActive", "edit", "mung_active"),
    ("_currentTimeCode", "edit", "time_code"),
    ("_lastJumpDirection", "navigation", "last_jump_direction"),
    ("_lastSelectedNode", "navigation", "last_selected_node"),
    ("_lastPinIndex", "navigation", "last_pin_index"),
    ("_lastLinkCycleIndex", "navigation", "last_link_cycle_index"),
    ("_lastInputLinkIndex", "navigation", "last_input_link_index"),
    ("_lastOutputLinkIndex", "navigation", "last_output_link_index"),
    ("_lastDanglingLinkIndex", "navigation", "last_dangling_link_index"),
    ("_danglingLinkFollowCount", "navigation", "dangling_follow_count"),
) + tuple(
    # The per-frame settings: _cachedLinkLineWidth -> settings.linkLineWidth.
    ("_cached" + key[0].upper() + key[1:], "settings", key)
    for key in ViewSettings.__slots__
)


def _forward(part, name):
    if part is None:
        def owner(view):
            return view.viewModel
    else:
        def owner(view):
            return getattr(view.viewModel, part)

    def get(view):
        return getattr(owner(view), name)

    def put(view, value):
        setattr(owner(view), name, value)

    return property(get, put, doc=f"Forwards to viewModel.{part + '.' if part else ''}{name}.")


def install(cls):
    """Install the forwarding properties on ``cls`` (never over a member)."""
    for attribute, part, name in FORWARDED:
        if hasattr(cls, attribute):
            raise TypeError(f"{cls.__name__}.{attribute} already exists; "
                            "a forwarded name may not shadow a member")
        setattr(cls, attribute, _forward(part, name))
    return cls


def make_view_model(widget, config, animator):
    """The widget's view model: settings from ``config``, the widget as
    its canvas, pan and dimming on the widget's native ``animator``."""
    return GraphEditorViewModel(settings=config, canvas=WidgetCanvas(widget),
                                animator=animator)
