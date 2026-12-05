#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""Qt event overrides, shortcuts, menus and hotbox: the interaction owner acts.

These are the ``interaction``-tagged bodies that own a QWidget: raw event
dispatch, keyboard and wheel handling, shortcut-conflict migration and
widget actions, the context menu, container opening, the preferences
dialog, hotbox content, popups, and value-cell/token-press dispatch.
``GraphWidgetBase`` at the end of this module binds every function here
by explicit assignment (never a forwarding body); ``GraphCanvas``
(``UsdNoodles.view``) inherits those bindings. It carries the native signals
(including ``nodeGraphReplaced``) and keeps ``guards_qt_boundary`` on the
guarded overrides. The QGLWidget GL lifecycle is inherited; the
render-owned lifecycle bodies (``initializeGL``/``resizeGL``/``paintGL``)
stay on the composing view until their own layer moves them. (It moved
here from ``interaction.py`` in plan stage 5.) The mouse handlers' per-event
phases (``press_*``, ``move_*``, ``release_*``, ``double_click_gesture``),
the value-cell cursor and property-tooltip helpers and
``start_refresh_timer`` moved here from ``interaction.py`` in plan stage 6;
they reach that module's picking queries through the session and its
gesture cores through the view model's ``gesture_*`` functions. (The
package moved from ``graphview/interaction_events.py`` in plan stage 6.)

Moved verbatim from ``GraphView`` as module-level functions whose first
parameter is ``view``, the canvas: what the editor session owns they reach
as ``view.session.<name>``. Every name they use is imported directly, so a
test patches ``QtWidgets`` or ``NoodlesConfig`` on this module. ``super()`` chains spell the Qt base explicitly as
``QGLWidget.<method>(view, event)`` (the next implementation after the
base in the view's MRO, exactly what the original ``super()`` reached).
"""

import functools
from threading import get_ident
import traceback

from PySide6 import QtCore, QtGui, QtWidgets
from PySide6.QtGui import QSurfaceFormat as QGLFormat
from PySide6.QtOpenGLWidgets import QOpenGLWidget as QGLWidget

from UsdNoodles import viewmodel as _viewmodel
from UsdNoodles.viewmodel import SessionView

from ... import noodlesValues
from ...noodlesConfig import NoodlesConfig
from ...noodlesPreferences import NoodlesPreferences
from ...utils import M, MenuBuilder
from ...widgets.selectableList import SelectableListItem

LinkSelectionMode = _viewmodel.link_selection_modes()


def _updateNodeCreationHotbox(view):
    """
    Update the node creation hotbox configuration from enabled libraries.

    This method iterates through all enabled node libraries, collects their
    families and node types, and configures the hotbox to display them.
    Library references are embedded in the node data for later use.

    The applied API schemas registered in this build are appended after the
    libraries. They are not node types - picking one applies it to the
    selected prims rather than creating a prim.
    """
    # Collect all node types with library references from enabled libraries
    node_items = []

    for library in SessionView(view.session).node_libraries:
        if not library.enabled:
            continue

        # Get families from this library
        families = library.get_families()

        for family in families:
            # Get node types for this family
            node_types = library.get_node_types(family)

            if not node_types:
                continue

            # Create node items with embedded library references
            for node_type in node_types:
                node_item = {
                    "name": node_type["name"],
                    "family": family,
                    "identifier": node_type["identifier"],
                    "library": library,  # Reference to the library for creation
                    "kind": "prim",
                }
                node_items.append(node_item)

    node_items.extend(view._apiSchemaHotboxItems())

    # Configure the hotbox with the collected node items
    view.nodeCreationHotbox.configure_from_libraries(node_items)


def _apiSchemaHotboxItems():
    """Hotbox entries for every applied API schema in this build.

    Suffixed "*api" and grouped under the plugin that defines each, so the
    list reads as schemas to apply rather than prims to create; the view
    model builds them (``api_schema_hotbox_items``).
    """
    return _viewmodel.api_schema_hotbox_items()


def _showHotkeyPopup(view, keyText, direction):
    if direction == "left":
        message = f"<- {keyText}"
    else:
        message = f"{keyText} ->"

    cursorPos = view.mapFromGlobal(QtGui.QCursor.pos())
    view.hotkeyPopup.show(message, cursorPos)
    view.update()


def _showPopupMessage(view, message, duration_ms=None):
    cursorPos = view.mapFromGlobal(QtGui.QCursor.pos())
    view.hotkeyPopup.show(message, cursorPos, duration_ms=duration_ms)
    view.update()


def _showWarningPopup(view, message):
    view._showPopupMessage(message, duration_ms=view._WARNING_POPUP_DURATION_MS)


def timerEvent(view, event):
    if view.hotkeyPopup.handle_timer_event(event.timerId()):
        view.update()


def closeEvent(view, event):
    _viewmodel.close_stage_lifecycle(view.session)
    QGLWidget.closeEvent(view, event)


def enterEvent(view, event):
    app = QtWidgets.QApplication.instance()
    if app:
        view._previousActiveWindow = app.activeWindow()

    topLevel = view.window()
    if topLevel:
        topLevel.activateWindow()
    view.setFocus(QtCore.Qt.MouseFocusReason)

    QGLWidget.enterEvent(view, event)


def leaveEvent(view, event):
    if view._previousActiveWindow and view._previousActiveWindow.isVisible():
        view._previousActiveWindow.activateWindow()
    view._previousActiveWindow = None

    view._clearPropertyTooltip()

    # The resize cursor belongs to a value cell the pointer has now left.
    if view._valueCursorSet is not None:
        view.setCursor(QtCore.Qt.ArrowCursor)
        view._valueCursorSet = None
    SessionView(view.session).value_hover = None
    # A drag whose button release happened outside the widget would
    # otherwise leave _mungState live and the notice handler disabled.
    if SessionView(view.session).mung_state is not None and not (
        QtWidgets.QApplication.mouseButtons() & QtCore.Qt.LeftButton
    ):
        SessionView(view.session).cancel_mung()

    QGLWidget.leaveEvent(view, event)


def _resolveShortcutConflicts(view, shortcuts):
    """Reset stored shortcuts that collide with a later-defined action.

    When a default shortcut is reassigned between releases (e.g. "D" moved
    from shortcutToggleLinkDimming to shortcutRemoveFromGraph), a user's
    persisted state can still bind the key to the original action. The
    manual dispatch in keyPressEvent iterates _shortcutActions in insertion
    order and triggers the first match, which means the older action wins
    and the new one is silently masked.

    Walk the shortcuts list and, for each duplicate normalized key
    sequence, reset every earlier configKey to its schema default so the
    latest definition takes effect.
    """
    settings = NoodlesConfig.settings()
    if settings is None:
        return

    # Collect the configured key string for each shortcut in declaration
    # order. We compare on QKeySequence.toString() to normalize formatting
    # (e.g. "ctrl+s" vs "Ctrl+S").
    loaded = []
    for _name, configKey, _checkable, _checkedGetter, _handler in shortcuts:
        shortcutStr = NoodlesConfig.get(configKey, "")
        normalized = (
            QtGui.QKeySequence(shortcutStr).toString() if shortcutStr else ""
        )
        loaded.append((configKey, normalized))

    # For each later entry, blank out any earlier entry that holds the
    # same key. Walking from the end keeps the latest-defined action
    # authoritative without re-iterating.
    seen = {}
    for configKey, normalized in reversed(loaded):
        if not normalized:
            continue
        if normalized in seen:
            # An entry defined LATER already claims this key, so reset
            # this earlier entry to its schema default to break the tie.
            info = settings.getSettingInfo(configKey)
            if not info:
                continue
            defaultStr = info.get("default", "")
            defaultNormalized = (
                QtGui.QKeySequence(defaultStr).toString() if defaultStr else ""
            )
            # Only rewrite when the default would actually free the key,
            # otherwise we would loop the same conflict on the next launch.
            if defaultNormalized == normalized:
                continue
            SessionView.status(
                f"Resetting shortcut {configKey!r} from {normalized!r} to "
                f"default {defaultStr!r} (conflicts with {seen[normalized]!r})"
            )
            NoodlesConfig.set(configKey, defaultStr)
        else:
            seen[normalized] = configKey


def _setupShortcuts(view):
    """Setup shortcuts from configuration."""
    shortcuts = [
        # (name, configKey, checkable, initialCheckedGetter, handler)
        (
            "Toggle Links",
            "shortcutToggleLinks",
            True,
            lambda: SessionView(view.session).draw_links,
            SessionView(view.session).toggle_draw_links,
        ),
        (
            "Toggle Nodes",
            "shortcutToggleNodes",
            True,
            lambda: SessionView(view.session).draw_nodes,
            SessionView(view.session).toggle_draw_nodes,
        ),
        (
            "Toggle Text",
            "shortcutToggleText",
            True,
            lambda: SessionView(view.session).draw_text,
            SessionView(view.session).toggle_draw_text,
        ),
        (
            "Toggle Link Dimming",
            "shortcutToggleLinkDimming",
            True,
            lambda: view.session.linkDimming.target > 0.0,
            SessionView(view.session).toggle_link_dimming,
        ),
        ("Select All", "shortcutSelectAll", False, None, view.session.selectAll),
        (
            "Navigate Backward",
            "shortcutNavigateBackward",
            False,
            None,
            view.session.navigateBackward,
        ),
        (
            "Navigate Forward",
            "shortcutNavigateForward",
            False,
            None,
            view.session.navigateForward,
        ),
        ("Frame Selection", "shortcutFrameSelection", False, None, view.session.frameScene),
        ("Frame All", "shortcutFrameAll", False, None, view.session.frameAll),
        (
            "Frame with Connections",
            "shortcutFrameWithConnections",
            False,
            None,
            view.session.frameSelectionWithConnections,
        ),
        (
            "Remove from Graph",
            "shortcutRemoveFromGraph",
            False,
            None,
            view.session.removeSelectedNodes,
        ),
        (
            "Add from Prim Tree",
            "shortcutAddFromPrimTree",
            False,
            None,
            view.session.addNodesFromPrimTreeSelection,
        ),
    ]

    # Migration: resolve shortcut conflicts. When a default shortcut moves
    # from one action to another (e.g. "D" moved from shortcutToggleLinkDimming
    # to shortcutRemoveFromGraph), a user's persisted value can still claim
    # the key, masking the newer action. Reset any earlier action whose
    # current value collides with a later action's value so the later
    # definition wins.
    view._resolveShortcutConflicts(shortcuts)

    # Store actions for dynamic updates
    view._shortcutActions = {}

    for name, configKey, checkable, checkedGetter, handler in shortcuts:
        # Get shortcut from config (with default fallback already in schema)
        shortcutStr = NoodlesConfig.get(configKey, "")

        action = QtGui.QAction(name, view)

        # Only set shortcut if not empty
        if shortcutStr:
            action.setShortcut(QtGui.QKeySequence(shortcutStr))

        action.setShortcutContext(QtCore.Qt.WidgetShortcut)

        if checkable:
            action.setCheckable(True)
            action.setChecked(checkedGetter())

        action.triggered.connect(handler)
        view.addAction(action)

        # Store for dynamic updates
        view._shortcutActions[configKey] = action

    view._saveAction = QtGui.QAction("Save Stage", view)
    view._saveAction.setShortcut(QtGui.QKeySequence.Save)
    view._saveAction.setShortcutContext(QtCore.Qt.WidgetWithChildrenShortcut)
    view._saveAction.triggered.connect(SessionView(view.session).save_stage)
    view.addAction(view._saveAction)


def updateShortcuts(view):
    """Update all shortcuts from current configuration.
    Called when preferences are applied."""
    if not hasattr(view, "_shortcutActions"):
        return

    for configKey, action in view._shortcutActions.items():
        shortcutStr = NoodlesConfig.get(configKey, "")
        if shortcutStr:
            action.setShortcut(QtGui.QKeySequence(shortcutStr))
        else:
            # Clear shortcut if empty string
            action.setShortcut(QtGui.QKeySequence())


def _getContextMenuConf(view):
    return [
        (
            M.SUBMENU,
            "View",
            [
                (
                    M.CHECK,
                    "Show Links",
                    None,
                    SessionView(view.session).toggle_draw_links,
                    SessionView(view.session).draw_links,
                ),
                (
                    M.CHECK,
                    "Show Nodes",
                    None,
                    SessionView(view.session).toggle_draw_nodes,
                    SessionView(view.session).draw_nodes,
                ),
                (M.CHECK, "Show Text", None, SessionView(view.session).toggle_draw_text, SessionView(view.session).draw_text),
                (
                    M.CHECK,
                    "Show Attribute Values",
                    None,
                    SessionView(view.session).toggle_show_attribute_values,
                    SessionView(view.session).cached_show_attribute_values,
                ),
                (M.SEPARATOR,),
                (
                    M.CHECK,
                    "Link Dimming",
                    None,
                    SessionView(view.session).toggle_link_dimming,
                    view.session.linkDimming.target > 0.0,
                ),
            ],
        ),
        (
            M.SUBMENU,
            "Write Values",
            [
                (
                    M.CHECK,
                    "Auto (key only if already animated)",
                    None,
                    lambda: SessionView(view.session).set_value_write_mode("auto"),
                    SessionView(view.session).cached_value_write_mode == "auto",
                ),
                (
                    M.CHECK,
                    "Default (the rest value)",
                    None,
                    lambda: SessionView(view.session).set_value_write_mode("default"),
                    SessionView(view.session).cached_value_write_mode == "default",
                ),
                (
                    M.CHECK,
                    "Animation (key at current frame)",
                    None,
                    lambda: SessionView(view.session).set_value_write_mode("animation"),
                    SessionView(view.session).cached_value_write_mode == "animation",
                ),
            ],
        ),
        (
            M.SUBMENU,
            "Zoom",
            [
                (M.ACTION, "100%", None, lambda: SessionView(view.session).set_zoom(1.0)),
                (M.ACTION, "50%", None, lambda: SessionView(view.session).set_zoom(0.5)),
                (M.ACTION, "25%", None, lambda: SessionView(view.session).set_zoom(0.25)),
                (M.SEPARATOR,),
                (M.ACTION, "Zoom In", None, lambda: SessionView(view.session).set_zoom(view.session.zoom * 1.5)),
                (
                    M.ACTION,
                    "Zoom Out",
                    None,
                    lambda: SessionView(view.session).set_zoom(view.session.zoom / 1.5),
                ),
            ],
        ),
        (M.SEPARATOR,),
        (M.ACTION, "Frame All (A)", None, view.session.frameAll),
        (M.ACTION, "Frame Selection (F)", None, view.session.frameScene),
        (
            M.ACTION,
            "Frame Selection with Connections (Shift+F)",
            None,
            view.session.frameSelectionWithConnections,
        ),
        (M.ACTION, "Auto Layout (L)", None, SessionView(view.session).auto_layout_nodes),
        (M.SEPARATOR,),
        (M.ACTION, "Select All (Ctrl+A)", None, view.session.selectAll),
        (M.ACTION, "Clear Selection", None, SessionView(view.session).clear_selection_and_sync),
        (
            M.ACTION,
            "Delete Selected Nodes (Delete)",
            None,
            view.session.deleteSelectedNodes,
        ),
        (M.SEPARATOR,),
        (
            M.SUBMENU,
            "Link Selection Mode",
            [
                (
                    M.CHECK,
                    "Nodes Only",
                    None,
                    lambda: SessionView(view.session).set_link_selection_mode(
                        LinkSelectionMode.NODES_ONLY
                    ),
                    SessionView(view.session).link_selection_mode == LinkSelectionMode.NODES_ONLY,
                ),
                (
                    M.CHECK,
                    "With All Links",
                    None,
                    lambda: SessionView(view.session).set_link_selection_mode(
                        LinkSelectionMode.WITH_ALL_LINKS
                    ),
                    SessionView(view.session).link_selection_mode == LinkSelectionMode.WITH_ALL_LINKS,
                ),
                (
                    M.CHECK,
                    "With Input Links",
                    None,
                    lambda: SessionView(view.session).set_link_selection_mode(
                        LinkSelectionMode.WITH_INPUTS
                    ),
                    SessionView(view.session).link_selection_mode == LinkSelectionMode.WITH_INPUTS,
                ),
                (
                    M.CHECK,
                    "With Output Links",
                    None,
                    lambda: SessionView(view.session).set_link_selection_mode(
                        LinkSelectionMode.WITH_OUTPUTS
                    ),
                    SessionView(view.session).link_selection_mode == LinkSelectionMode.WITH_OUTPUTS,
                ),
            ],
        ),
        (M.SEPARATOR,),
        (M.ACTION, "Navigate Backward ([)", None, view.session.navigateBackward),
        (M.ACTION, "Navigate Forward (])", None, view.session.navigateForward),
        (M.SEPARATOR,),
        (
            M.CHECK,
            "Frame in Prim Tree on Select",
            None,
            SessionView(view.session).toggle_frame_in_prim_tree,
            SessionView(view.session).frame_in_prim_tree_on_select,
        ),
    ]


def _initContextMenu(view):
    menuConf = view._getContextMenuConf()
    builder = MenuBuilder(view)
    view._contextMenu, view._contextMenuActions = (
        builder.buildContextMenuWithActions(menuConf)
    )

    # Pre-warm the menu to force Qt to cache layout/rendering data
    # This significantly improves the first-time display performance
    # by triggering Qt's internal menu preparation once during initialization
    view._contextMenu.popup(QtCore.QPoint(-10000, -10000))
    view._contextMenu.hide()


def _updateContextMenuState(view):
    actions = view._contextMenuActions

    hasSelection = len(SessionView(view.session).selected_nodes) > 0
    hasLinkSelection = len(SessionView(view.session).selected_links) > 0

    actions["Show Links"].setChecked(SessionView(view.session).draw_links)
    actions["Show Nodes"].setChecked(SessionView(view.session).draw_nodes)
    actions["Show Text"].setChecked(SessionView(view.session).draw_text)
    actions["Show Attribute Values"].setChecked(SessionView(view.session).cached_show_attribute_values)
    actions["Auto (key only if already animated)"].setChecked(
        SessionView(view.session).cached_value_write_mode == "auto"
    )
    actions["Default (the rest value)"].setChecked(
        SessionView(view.session).cached_value_write_mode == "default"
    )
    actions["Animation (key at current frame)"].setChecked(
        SessionView(view.session).cached_value_write_mode == "animation"
    )
    actions["Link Dimming"].setChecked(view.session.linkDimming.target > 0.0)

    actions["Frame Selection (F)"].setEnabled(hasSelection)
    actions["Frame Selection with Connections (Shift+F)"].setEnabled(hasSelection)
    actions["Clear Selection"].setEnabled(hasSelection or hasLinkSelection)

    actions["Nodes Only"].setChecked(
        SessionView(view.session).link_selection_mode == LinkSelectionMode.NODES_ONLY
    )
    actions["With All Links"].setChecked(
        SessionView(view.session).link_selection_mode == LinkSelectionMode.WITH_ALL_LINKS
    )
    actions["With Input Links"].setChecked(
        SessionView(view.session).link_selection_mode == LinkSelectionMode.WITH_INPUTS
    )
    actions["With Output Links"].setChecked(
        SessionView(view.session).link_selection_mode == LinkSelectionMode.WITH_OUTPUTS
    )

    hasLinkOrNodeSelection = hasLinkSelection or hasSelection
    actions["Navigate Backward ([)"].setEnabled(hasLinkOrNodeSelection)
    actions["Navigate Forward (])"].setEnabled(hasLinkOrNodeSelection)

    actions["Frame in Prim Tree on Select"].setChecked(
        SessionView(view.session).frame_in_prim_tree_on_select
    )


def contextMenuEvent(view, event):
    view._updateContextMenuState()
    view._contextMenu.exec_(event.globalPos())


def _openPreferences(view):
    """Open the preferences dialog."""
    if view._preferencesDlg is None:
        view._preferencesDlg = NoodlesPreferences(view, view)
        # Clean up when dialog closes
        view._preferencesDlg.finished.connect(view._onPreferencesClosed)

    view._preferencesDlg.show()
    view._preferencesDlg.raise_()
    view._preferencesDlg.activateWindow()


def _onPreferencesClosed(view):
    """Called when preferences dialog closes."""
    # Keep instance for reuse, but could set to None to recreate each time
    pass


def wheelEvent(view, event):
    # If hotbox is visible, scroll the list instead of zooming
    if view.nodeCreationHotbox.is_visible:
        # Pixels first, degrees second.
        #
        # A macOS trackpad sends high-resolution pixelDelta, and the OS
        # keeps sending events after the fingers lift -- that IS the
        # momentum, so honouring the pixels gives native inertia for
        # free. The old `-angleDelta // 120` threw all of it away: a
        # trackpad's angleDelta arrives in single digits, integer-divided
        # by a 120-unit wheel notch to exactly 0, so nothing moved until
        # enough events had been discarded to cross a notch and the list
        # jumped a whole row. That is the choppiness.
        pixels = event.pixelDelta().y()
        if pixels:
            view.nodeCreationHotbox.handle_scroll_pixels(-float(pixels))
        else:
            # A real wheel (or any device without pixel resolution):
            # 120 units is one notch, three rows, as before.
            degrees = event.angleDelta().y()
            view.nodeCreationHotbox.handle_scroll_pixels(
                -float(degrees) / 120.0 * 3.0
                * view.nodeCreationHotbox.row_height())
        view.update()
        return

    mousePos = event.position()
    delta = event.angleDelta().y()
    # Use multiplicative zoom factor for smoother, bounded zooming
    # Each wheel notch (typically 120 units) zooms by this factor
    zoomFactor = 1.15  # 15% zoom per wheel notch
    steps = delta / 120.0  # Normalize to wheel notches
    newZoom = view.session.zoom * pow(zoomFactor, steps)
    SessionView(view.session).zoom_around_point(newZoom, (mousePos.x(), mousePos.y()))
    view.update()


def keyPressEvent(view, event):
    # Value interaction is checked FIRST, ahead of even the Tab/hotbox
    # branch below: Tab moves to the next editable cell while an editor is
    # open, and Esc abandons a drag. Both keys already mean something else
    # in this widget, so whoever is in the middle of an interaction has to
    # be asked before the global meanings get a turn.
    #
    # Esc during a value drag restores the value the drag started from and
    # leaves the undo stack exactly as if the drag had never happened.
    if SessionView(view.session).mung_state is not None:
        if event.key() == QtCore.Qt.Key_Escape:
            SessionView(view.session).cancel_mung()
            view.update()
            return

    # The token popup owns the keyboard while it is open.
    if view._tokenPopup:
        if event.key() in (QtCore.Qt.Key_Return, QtCore.Qt.Key_Enter):
            SessionView(view.session).commit_token_popup()
        elif event.key() == QtCore.Qt.Key_Escape:
            view._closeTokenPopup()
        elif event.key() == QtCore.Qt.Key_Up:
            view._tokenPopupList.move_selection(-1)
        elif event.key() == QtCore.Qt.Key_Down:
            view._tokenPopupList.move_selection(1)
        view.update()
        return

    # A value editor owns ALL of the keyboard, for the same reason the
    # rename below does: the shortcuts further down are single letters,
    # and typing 0.5 into a cell must not toggle link dimming.
    if SessionView(view.session).value_edit_target:
        key = event.key()
        if key in (QtCore.Qt.Key_Return, QtCore.Qt.Key_Enter):
            SessionView(view.session).commit_value_edit()
        elif key == QtCore.Qt.Key_Escape:
            SessionView(view.session).cancel_value_edit()
        elif key in (QtCore.Qt.Key_Tab, QtCore.Qt.Key_Backtab):
            backwards = key == QtCore.Qt.Key_Backtab or bool(
                event.modifiers() & QtCore.Qt.ShiftModifier
            )
            SessionView(view.session).advance_value_edit(backwards)
        else:
            if (
                SessionView(view.session).value_edit_fresh
                and event.text()
                and event.text().isprintable()
            ):
                # Emulates the select-all a real line edit does on focus.
                view._valueEditInput.clear()
            SessionView(view.session).value_edit_fresh = False
            view._valueEditInput.handle_key(event)
        view.update()
        return

    # Tab key - toggle hotbox
    if event.key() == QtCore.Qt.Key_Tab:
        if view.nodeCreationHotbox.is_showing:
            view.nodeCreationHotbox.hide()
        else:
            view.nodeCreationHotbox.show(view.lastMousePos)
        view.update()
        return

    # When hotbox is showing, delegate key handling to it
    if view.nodeCreationHotbox.is_showing:
        if view.nodeCreationHotbox.handle_key(event):
            view.update()
            return

    # A rename in progress owns the keyboard, and owns ALL of it: the
    # shortcuts below are single letters, so letting an unhandled key fall
    # through would make typing a name called Z undo the graph.
    if SessionView(view.session).renaming_node_id:
        if event.key() in (QtCore.Qt.Key_Return, QtCore.Qt.Key_Enter):
            SessionView(view.session).commit_rename()
        elif event.key() == QtCore.Qt.Key_Escape:
            SessionView(view.session).cancel_rename()
        else:
            view._renameInput.handle_key(event)
        view.update()
        return

    if event.key() == QtCore.Qt.Key_Space:
        view.session.spacePressed = True
        view.setCursor(QtCore.Qt.OpenHandCursor)
    elif event.key() == QtCore.Qt.Key_Z:
        modifiers = event.modifiers()
        if modifiers & QtCore.Qt.ControlModifier:
            if modifiers & QtCore.Qt.ShiftModifier:
                SessionView(view.session).perform_redo()
            else:
                SessionView(view.session).perform_undo()
            return
    elif event.key() == QtCore.Qt.Key_Y:
        if event.modifiers() & QtCore.Qt.ControlModifier:
            SessionView(view.session).perform_redo()
            return
    # 1-9 for selecting links by pin index
    # Shift+number reverses the direction (inputs instead of outputs, or vice versa)
    elif event.key() >= QtCore.Qt.Key_1 and event.key() <= QtCore.Qt.Key_9:
        pinIndex = event.key() - QtCore.Qt.Key_1  # 0-based index
        reverseDirection = bool(event.modifiers() & QtCore.Qt.ShiftModifier)
        view.session.selectLinkByPinIndex(pinIndex, reverseDirection)

    # Delete or Backspace: Delete all selected items at once
    elif event.key() in (QtCore.Qt.Key_Delete, QtCore.Qt.Key_Backspace):
        hasLinks = bool(SessionView(view.session).selected_links)
        hasNodes = bool(SessionView(view.session).selected_nodes)
        if hasLinks or hasNodes:
            _viewmodel.delete_selection(view.session)
        return

    # L: auto-layout the whole graph (plain key, no Ctrl/Alt/Meta).
    elif event.key() == QtCore.Qt.Key_L and not (
        event.modifiers()
        & (
            QtCore.Qt.ControlModifier
            | QtCore.Qt.AltModifier
            | QtCore.Qt.MetaModifier
        )
    ):
        SessionView(view.session).auto_layout_nodes()
        event.accept()
        return

    # Fallback: dispatch to configurable shortcut QActions.
    # _shouldInterceptShortcut intercepts ShortcutOverride for all keys
    # that match a configured shortcut, which bypasses Qt's shortcut
    # system. QAction shortcuts don't fire in that case, so we manually
    # match and trigger them here.
    if hasattr(view, "_shortcutActions"):
        event_key = int(event.key()) | (
            event.modifiers().value & ~QtCore.Qt.KeypadModifier.value
        )
        for _configKey, action in view._shortcutActions.items():
            shortcut = action.shortcut()
            if shortcut.isEmpty():
                continue
            combo = shortcut[0]
            combo_int = (
                combo.toCombined() if hasattr(combo, "toCombined") else int(combo)
            )
            if combo_int == event_key:
                action.trigger()
                event.accept()
                return


def keyReleaseEvent(view, event):
    if SessionView(view.session).renaming_node_id:
        return
    if event.key() == QtCore.Qt.Key_Space:
        view.session.spacePressed = False
        view.setCursor(QtCore.Qt.ArrowCursor)


def _shouldInterceptShortcut(view, event):
    """Check if a ShortcutOverride event should be intercepted by the graph view.

    Prevents usdview's ApplicationShortcut-scoped actions (e.g. 'J' for
    Toggle Framed View) from firing while Noodles has focus.
    """
    # When the hotbox is showing, intercept ALL keys so they reach
    # the text input instead of triggering usdview shortcuts
    if view.nodeCreationHotbox.is_showing:
        return True

    # Tab is always intercepted (toggles the hotbox). Tab is not a
    # printable character so the check below won't catch it.
    if event.key() == QtCore.Qt.Key_Tab:
        return True

    # An interaction that owns the keyboard owns its NON-PRINTABLE keys
    # too. Without this, Qt takes the ShortcutOverride we declined as
    # permission to route the key elsewhere -- Escape goes to the
    # enclosing QDockWidget and the KeyPress never reaches
    # keyPressEvent at all, so "Esc cancels" silently does nothing. The
    # printable-key branch below cannot cover these: none of them
    # produce text.
    if (
        SessionView(view.session).renaming_node_id
        or SessionView(view.session).value_edit_target
        or SessionView(view.session).mung_state is not None
        or view._tokenPopup
    ):
        if event.key() in (
            QtCore.Qt.Key_Escape,
            QtCore.Qt.Key_Return,
            QtCore.Qt.Key_Enter,
            QtCore.Qt.Key_Backtab,
            QtCore.Qt.Key_Backspace,
            QtCore.Qt.Key_Delete,
            QtCore.Qt.Key_Up,
            QtCore.Qt.Key_Down,
            QtCore.Qt.Key_Left,
            QtCore.Qt.Key_Right,
            QtCore.Qt.Key_Home,
            QtCore.Qt.Key_End,
        ):
            return True

    # Intercept unmodified (or Shift-only) printable keys to prevent
    # usdview's ApplicationShortcut-scoped actions from firing while
    # Noodles has focus. Modifier combos (Ctrl+X, Alt+X) are left
    # alone so they can still reach usdview or QAction shortcuts,
    # UNLESS they match a configured Noodles shortcut.
    modifiers = event.modifiers() & ~QtCore.Qt.KeypadModifier
    if modifiers in (QtCore.Qt.NoModifier, QtCore.Qt.ShiftModifier):
        text = event.text()
        if text and text.isprintable():
            return True

    # Intercept keys that match configurable Noodles shortcuts (including
    # Ctrl/Alt combos) so they reach keyPressEvent instead of being
    # captured by usdview's ApplicationShortcut-scoped QActions.
    if hasattr(view, "_shortcutActions"):
        event_key = int(event.key()) | (
            event.modifiers().value & ~QtCore.Qt.KeypadModifier.value
        )
        for action in view._shortcutActions.values():
            shortcut = action.shortcut()
            if shortcut.isEmpty():
                continue
            combo = shortcut[0]
            combo_int = (
                combo.toCombined() if hasattr(combo, "toCombined") else int(combo)
            )
            if combo_int == event_key:
                return True

    return False


def event(view, event):
    if event.type() == QtCore.QEvent.Paint:
        if SessionView(view.session).is_stage_view_mid_teardown():
            return True
    if event.type() == QtCore.QEvent.ShortcutOverride:
        if view._shouldInterceptShortcut(event):
            event.accept()
            return True
    if event.type() == QtCore.QEvent.HoverMove:
        view.lastMousePos = event.position().toPoint()
        SessionView(view.session).update_node_under_cursor(view.lastMousePos)
        if not view.hasFocus():
            view.setFocus()
        view.update()
    try:
        return QGLWidget.event(view, event)
    except RuntimeError as e:
        SessionView.warn(f"RuntimeError in event handling: {e}")
        return False


def _showPinSelectionMenu(view, targetNodeId, pins, targetIsOutput):
    """Show a context menu to select which pin to connect to on a collapsed node."""
    menu = QtWidgets.QMenu(view)
    menu.setTitle("Select Pin")
    for pin in pins:
        action = menu.addAction(pin)
        action.setData(pin)

    def onPinSelected(action):
        selectedPin = action.data()
        if targetIsOutput:
            outputNodeId, outputPortName = targetNodeId, selectedPin
            inputNodeId, inputPortName = (
                SessionView(view.session).drag_link_source_node,
                SessionView(view.session).drag_link_source_port,
            )
        else:
            inputNodeId, inputPortName = targetNodeId, selectedPin
            outputNodeId, outputPortName = (
                SessionView(view.session).drag_link_source_node,
                SessionView(view.session).drag_link_source_port,
            )
        if SessionView(view.session).reconnecting_link and (
            outputNodeId == SessionView(view.session).reconnect_old_source_node_id
            and outputPortName == SessionView(view.session).reconnect_old_source_port
            and inputNodeId == SessionView(view.session).reconnect_old_target_node_id
            and inputPortName == SessionView(view.session).reconnect_old_target_port
        ):
            SessionView(view.session).cancel_link_reconnect()
            return
        SessionView(view.session).create_connection(
            outputNodeId, outputPortName, inputNodeId, inputPortName
        )

    menu.triggered.connect(onPinSelected)
    if SessionView(view.session).reconnecting_link:
        from PySide6 import QtCore

        menu.aboutToHide.connect(
            lambda: QtCore.QTimer.singleShot(
                0,
                lambda: (
                    SessionView(view.session).finish_reconnect_disconnect()
                    if SessionView(view.session).reconnecting_link
                    else None
                ),
            )
        )
    menu.popup(view.mapToGlobal(view.lastMousePos))


def _onValueCellPressed(view, hit, event):
    """A left press landed on a value cell. Decide what it means."""
    row = hit.row
    if not row.editable:
        # Read-only is answered, not ignored: silence here reads as a
        # broken cell. It also must NOT fall through to a connection drag.
        view._showPopupMessage("%s: %s" % (row.property_name, row.reason))
        return
    if row.kind == noodlesValues.KIND_BOOL:
        SessionView(view.session).toggle_bool_value(hit)
        return
    if row.kind == noodlesValues.KIND_TOKEN_ENUM:
        view._openTokenPopup(hit)
        return

    # Numeric or text: nothing is authored yet. The release decides
    # whether this was a drag (mung) or a click (keyboard editor).
    mungable = bool(row.mungable)
    base = row.components[hit.comp] if mungable else 0.0
    SessionView(view.session).mung_state = {
        "nodeId": hit.nodeId,
        "primPath": hit.primPath,
        "prop": hit.propertyName,
        "comp": hit.comp,
        "baseScreenX": float(event.position().x()),
        "original": tuple(row.components),
        "current": tuple(row.components),
        "base": float(base) if mungable else 0.0,
        "step": (
            noodlesValues.ladder_step(base, row.type_name) if mungable else 0.0
        ),
        "typeName": row.type_name,
        "time": SessionView(view.session).current_time_code,
        "mungable": mungable,
    }
    SessionView(view.session).mung_active = False


def _openTokenPopup(view, hit):
    """A token with ``allowedTokens``: pick from exactly those, nothing else."""
    tokens = list(hit.row.tokens)
    if not tokens:
        SessionView(view.session).begin_value_edit(hit.nodeId, hit.propertyName, 0)
        return
    # The popup wears the node's clothes: same fill, same accent for the
    # current value, same text colours. A native menu here would be the
    # one part of the interaction that did not belong to the graph.
    theme = SessionView(view.session).cached_value_theme
    view._tokenPopupList.font_size = 15.0
    view._tokenPopupList.background_color = theme.popupBg
    view._tokenPopupList.item_color = theme.textNormal
    view._tokenPopupList.selected_color = theme.popupRow
    view._tokenPopupList.set_items(
        [SelectableListItem(token) for token in tokens]
    )
    current = hit.row.components[0] if hit.row.components else ""
    view._tokenPopupList.selected_index = (
        tokens.index(current) if current in tokens else 0
    )
    view._tokenPopupList.scroll_selection_into_view()
    view._tokenPopup = {
        "nodeId": hit.nodeId,
        "primPath": hit.primPath,
        "prop": hit.propertyName,
        "tokens": tuple(tokens),
        "rect": hit.rect,
        "time": SessionView(view.session).current_time_code,
        "original": tuple(hit.row.components),
    }
    view.update()


def _closeTokenPopup(view):
    view._tokenPopup = None
    view.update()


def _handleTokenPopupPress(view, screenPos):
    """Inside the popup picks a token; anywhere else just closes it."""
    bounds = view._tokenPopupList.bounds
    if bounds:
        x, y, width, height = bounds
        if x <= screenPos.x() <= x + width and y <= screenPos.y() <= y + height:
            index = view._tokenPopupList.item_index_at_pixel(screenPos.y() - y)
            if index is not None:
                view._tokenPopupList.selected_index = index
                SessionView(view.session).commit_token_popup()
                return
    view._closeTokenPopup()


def focusNextPrevChild(view, nextChild):
    """Let keyPressEvent use Tab for creation and inline value editing."""
    return False


def _updateValueHoverCursor(view, screenPos):
    """Track the hovered cell: its fill lifts and the cursor changes."""
    hit = None
    if not (view.session.draggingNodes or SessionView(view.session).dragging_link or view.session.spacePressed):
        world = (QtCore.QPointF(screenPos) / view.session.zoom) + QtCore.QPointF(
            view.session.panX, view.session.panY
        )
        hit = SessionView(view.session).value_cell_at_point(world)

    hover = None
    cursor = None
    if hit is not None:
        hover = (hit.nodeId, hit.propertyName, hit.comp)
        if hit.row.editable:
            cursor = view._VALUE_CURSORS.get(hit.row.kind)
    if hover != SessionView(view.session).value_hover:
        SessionView(view.session).value_hover = hover
        view.update()
    if cursor != view._valueCursorSet:
        view.setCursor(cursor if cursor is not None else QtCore.Qt.ArrowCursor)
        view._valueCursorSet = cursor


def _showPropertyTooltip(view):
    """Show the tooltip for the currently hovered property."""
    if SessionView(view.session).tooltip_property is None or view._tooltipScreenPos is None:
        return
    nodeId, pinName = SessionView(view.session).tooltip_property
    node = view.session.nodes.get(nodeId)
    if node is None:
        return
    doc = ""
    if hasattr(node, "get_pin_documentation"):
        doc = node.get_pin_documentation(pinName)
    if not doc:
        return
    QtWidgets.QToolTip.showText(view._tooltipScreenPos, doc, view)


def _updatePropertyTooltip(view, screenPos):
    """Update tooltip state based on which property row the cursor is over."""
    prop = SessionView(view.session).get_property_at_point(screenPos)
    if prop != SessionView(view.session).tooltip_property:
        view._tooltipTimer.stop()
        QtWidgets.QToolTip.hideText()
        SessionView(view.session).tooltip_property = prop
        if prop is not None:
            view._tooltipTimer.start()
    if prop is not None:
        # Track the latest cursor position so the eventual tooltip appears
        # where the user is actually pointing, not where they entered the row.
        view._tooltipScreenPos = view.mapToGlobal(screenPos)


def _clearPropertyTooltip(view):
    view._tooltipTimer.stop()
    SessionView(view.session).tooltip_property = None
    QtWidgets.QToolTip.hideText()


def start_refresh_timer(view, callback):
    """Start after usdview's zero timer; posted events can run before timers."""
    if getattr(view, "_callbacksClosed", False):
        return
    timer = QtCore.QTimer(view)
    timer.setSingleShot(True)
    timers = getattr(view, "_refreshTimers", None)
    if timers is not None:
        timers.add(timer)

    def fire():
        if timers is not None:
            timers.discard(timer)
        timer.deleteLater()
        if not getattr(view, "_callbacksClosed", False):
            callback()

    timer.timeout.connect(fire)
    timer.start(0)


def double_click_gesture(view, event):
    """Follow a link or begin a rename; False when nothing was hit."""
    worldMousePos = (
        QtCore.QPointF(event.position().toPoint()) / view.session.zoom
    ) + QtCore.QPointF(view.session.panX, view.session.panY)
    worldPos = SessionView.world_point(worldMousePos.x(), worldMousePos.y())

    # Check if we clicked on a connected port that has a dangling link.
    # _findDanglingLinkAtPort by construction only returns indices of
    # links with isDangling=True, so we don't re-check the flag here.
    portDanglingIdx = SessionView(view.session).find_dangling_link_at_port(worldPos)
    if portDanglingIdx >= 0 and portDanglingIdx < len(view.session.links):
        SessionView(view.session).add_nodes_from_dangling_link(view.session.links[portDanglingIdx])
        return True

    # Also check via curve hit-test for backward compatibility
    clickedLinkIndex = view.linkRenderer.findLinkUnderCursor(
        worldPos,
        view.session.links,
        view.session.zoom,
        SessionView(view.session).cached_link_line_width,
        spatialIndex=SessionView(view.session).spatial_index,
        debug=False,
    )

    if clickedLinkIndex >= 0 and clickedLinkIndex < len(view.session.links):
        link = view.session.links[clickedLinkIndex]
        if link.isDangling:
            SessionView(view.session).add_nodes_from_dangling_link(link)
            return True
        if getattr(link, "is_relationship_link", False):
            if SessionView(view.session).navigate_along_relationship_link(link, worldPos):
                return True

    # A node under the cursor: rename it. Last, so the link and port cases
    # above keep the meaning they already had -- they hit-test geometry
    # that sits on top of a node, and stealing their double-click would
    # cost the only way to follow a dangling link.
    nodeId = SessionView(view.session).get_node_id_at_world_pos(worldPos)
    if nodeId:
        SessionView(view.session).begin_rename(nodeId)
        return True

    return False


def press_intercept_overlays(view, event):
    """Settle open editors and route overlay presses; True stops the press."""
    view.setFocus()
    # Clicking away commits, which is what a text field everywhere else
    # does. Committing before the click is dispatched matters: the click
    # may land on another node, and that node's selection should follow
    # the rename rather than race it.
    if SessionView(view.session).renaming_node_id:
        SessionView(view.session).commit_rename()
    # An open token popup owns the click: inside it picks, outside closes.
    # Either way the press stops here, so a pick cannot also select a node.
    if view._tokenPopup:
        view._handleTokenPopupPress(event.position().toPoint())
        view.update()
        return True
    # A value editor commits on click-away, the same as the rename above
    # and as every text field everywhere else.
    if SessionView(view.session).value_edit_target:
        SessionView(view.session).commit_value_edit()
    view.lastMousePos = event.position().toPoint()
    view.session.ctrlPressedOnMouseDown = event.modifiers() & QtCore.Qt.ControlModifier
    view.mousePosOnMouseDown = event.position().toPoint()
    # Resolve any unpainted position change before hit-testing what is under
    # the cursor (e.g. a programmatic move then an immediate click). O(1) when
    # nothing moved.
    SessionView(view.session).reconcile_moved_nodes()

    # If hotbox is visible, check if click is within hotbox
    if view.nodeCreationHotbox.is_visible:
        if view.nodeCreationHotbox.handle_mouse_press(event.position().toPoint()):
            view.update()
            return True

    if event.buttons() & QtCore.Qt.LeftButton and SessionView(view.session).cached_show_minimap:
        if view.minimap.handleMousePress(event.position().toPoint()):
            return True

    SessionView(view.session).update_node_under_cursor(event.position().toPoint())
    return False


def press_title_caret_toggle(view, event):
    """Toggle title collapse on a caret press; True stops the press."""
    if view.session.nodeIdUnderCursor and view.session.nodeIdUnderCursor in view.session.nodes:
        clickedNodeForTitle = view.session.nodes[view.session.nodeIdUnderCursor]
        if clickedNodeForTitle.renderer:
            worldMousePos = (
                QtCore.QPointF(event.position().toPoint()) / view.session.zoom
            ) + QtCore.QPointF(view.session.panX, view.session.panY)
            worldPos = SessionView.world_point(worldMousePos.x(), worldMousePos.y())
            renderer = clickedNodeForTitle.renderer
            nodeMarginH = renderer.getPortMarginH()
            titleFontSize = renderer.getTitleFontSize()
            # Cached title height (includes the schema-type subtitle) so the
            # caret hit box matches the rendered title bar exactly.
            titleHeight = clickedNodeForTitle.layoutTitleHeight
            nx = clickedNodeForTitle.position[0]
            ny = clickedNodeForTitle.position[1]
            caret_size = titleFontSize * 0.5
            caret_x = nx + nodeMarginH
            caret_y_top = ny
            caret_y_bot = ny + titleHeight
            caret_x_right = caret_x + caret_size
            if (
                caret_x <= worldPos[0] <= caret_x_right
                and caret_y_top <= worldPos[1] <= caret_y_bot
            ):
                clickedNodeForTitle.toggle_title_fold()
                _viewmodel.persist_title_fold(view.session, clickedNodeForTitle)
                if view.fontAtlas:
                    view.session.nodeGraph._calculateNodeSize(
                        clickedNodeForTitle,
                        view.textRenderer.calculateTextWidth,
                        view.fontAtlas,
                    )
                view.session.textChanged = True
                view.session.linksChanged = True
                view._nodeRenderManager.invalidateAll()
                view.update()
                return True
    return False


def press_group_fold_toggle(view, event):
    """Toggle a group fold on a header press; True stops the press."""
    if view.session.nodeIdUnderCursor and view.session.nodeIdUnderCursor in view.session.nodes:
        clickedNodeForFold = view.session.nodes[view.session.nodeIdUnderCursor]
        if clickedNodeForFold.renderer:
            worldMousePos = (
                QtCore.QPointF(event.position().toPoint()) / view.session.zoom
            ) + QtCore.QPointF(view.session.panX, view.session.panY)
            worldPos = SessionView.world_point(worldMousePos.x(), worldMousePos.y())
            headerResult = clickedNodeForFold.renderer.getGroupHeaderAtPoint(
                clickedNodeForFold, worldPos, view.fontAtlas
            )
            if headerResult and headerResult["found"]:
                headerName = headerResult["portName"]
                isOutput = headerResult["isOutput"]
                clickedNodeForFold.toggle_fold(headerName, isOutput)
                if view.fontAtlas:
                    view.session.nodeGraph._calculateNodeSize(
                        clickedNodeForFold,
                        view.textRenderer.calculateTextWidth,
                        view.fontAtlas,
                    )
                view.session.textChanged = True
                view.session.linksChanged = True
                view._nodeRenderManager.invalidateAll()
                view.update()
                return True
    return False


def press_value_cell(view, event):
    """Claim the press for a value cell; True stops the press."""
    # A value cell claims the press before anything else on the node.
    #
    # It is checked ahead of the hovered-port branch and well ahead of
    # _findRowEdgeDragStart, but the ordering is belt and braces: the
    # cell rect stops a full PAD short of the connection gutter
    # (the model's value_cell.cell_rect), so the two regions cannot both
    # contain one point. Returning here is what guarantees a press on
    # a value never degenerates into a connection drag even if a future
    # layout change broke that inequality.
    valueHit = SessionView(view.session).value_cell_at_point(
        (
            QtCore.QPointF(event.position().toPoint()) / view.session.zoom
        )
        + QtCore.QPointF(view.session.panX, view.session.panY)
    )
    if valueHit is not None:
        view._onValueCellPressed(valueHit, event)
        view.update()
        return True
    return False


def press_hovered_port_link_start(view, event):
    """Start a link drag from the hovered port; True stops the press."""
    # Check if clicking on a port to start link creation
    if SessionView(view.session).hovered_port:
        nodeId, portName, isOutput = SessionView(view.session).hovered_port
        # Start link drag
        SessionView(view.session).start_link_drag(nodeId, portName, isOutput)
        view.update()
        return True
    return False


def press_arrowhead_reconnect(view, event):
    """Grab a relationship arrowhead to reconnect; True stops the press."""
    worldMousePosForLink = (
        QtCore.QPointF(event.position().toPoint()) / view.session.zoom
    ) + QtCore.QPointF(view.session.panX, view.session.panY)
    worldPosForLink = SessionView.world_point(
        worldMousePosForLink.x(), worldMousePosForLink.y()
    )

    # Grab a relationship arrowhead to reconnect it (or drop on empty to
    # disconnect). Checked before node selection so an arrowhead that
    # overlaps its target node is still grabbable.
    arrowheadLinkIndex = SessionView(view.session).find_arrowhead_under_cursor(worldPosForLink)
    if arrowheadLinkIndex >= 0:
        view.session.clearSelection()
        view.session.clearLinkSelection()
        SessionView(view.session).start_link_reconnect(arrowheadLinkIndex, worldPosForLink)
        view.update()
        return True
    return False


def press_row_edge_link_start(view, event):
    """Start a link drag from a row edge band; True stops the press."""
    # Start a new connection by dragging from a row's left/right edge
    # band (the outer tenth of each side), even with no visible pin.
    # Presses in the middle of the row, on the title, or below the last
    # row fall through to node selection/drag.
    if view.session.nodeIdUnderCursor and view.session.nodeIdUnderCursor in view.session.nodes:
        worldMousePosForLink = (
            QtCore.QPointF(event.position().toPoint()) / view.session.zoom
        ) + QtCore.QPointF(view.session.panX, view.session.panY)
        worldPosForLink = SessionView.world_point(
            worldMousePosForLink.x(), worldMousePosForLink.y()
        )
        edgeNode = view.session.nodes[view.session.nodeIdUnderCursor]
        edgeHit = SessionView(view.session).find_row_edge_drag_start(edgeNode, worldPosForLink)
        if edgeHit:
            SessionView(view.session).start_link_drag(view.session.nodeIdUnderCursor, edgeHit[0], edgeHit[1])
            view.update()
            return True
    return False


def press_node_or_empty(view, event):
    """Select and begin a node drag, or dispatch a link click or marquee."""
    clickedNode = None
    if view.session.nodeIdUnderCursor and view.session.nodeIdUnderCursor in view.session.nodes:
        clickedNode = view.session.nodes[view.session.nodeIdUnderCursor]

    if clickedNode:
        toggle = bool(view.session.ctrlPressedOnMouseDown)
        _viewmodel.gesture_begin_node_drag(view.session, clickedNode.id, toggle)
    else:
        worldMousePos = (
            QtCore.QPointF(event.position().toPoint()) / view.session.zoom
        ) + QtCore.QPointF(view.session.panX, view.session.panY)
        worldPos = SessionView.world_point(worldMousePos.x(), worldMousePos.y())

        clickedLinkIndex = view.linkRenderer.findLinkUnderCursor(
            worldPos,
            view.session.links,
            view.session.zoom,
            SessionView(view.session).cached_link_line_width,
            spatialIndex=SessionView(view.session).spatial_index,
            debug=False,
        )

        if clickedLinkIndex >= 0:
            if view.session.ctrlPressedOnMouseDown:
                SessionView(view.session).toggle_link_selection(clickedLinkIndex)
            else:
                clickedLink = view.session.links[clickedLinkIndex]
                # Dangling links are selectable on click
                # Regular and relationship links start reconnect on click
                if clickedLink.isDangling:
                    view.session.clearSelection()
                    SessionView(view.session).select_link(clickedLinkIndex, addToSelection=False)
                else:
                    view.session.clearSelection()
                    view.session.clearLinkSelection()
                    SessionView(view.session).start_link_reconnect(clickedLinkIndex, worldPos)
        else:
            if not view.session.ctrlPressedOnMouseDown:
                view.session.clearSelection()
                view.session.clearLinkSelection()
                # Do not sync empty selection back to prim tree — the user
                # may press A next to add the still-selected prim(s).
            origin = (worldMousePos.x(), worldMousePos.y())
            mode = "union" if view.session.ctrlPressedOnMouseDown else "replace"
            _viewmodel.gesture_begin_marquee(view.session, origin, mode)


def move_intercept_overlays(view, event):
    """Route hotbox and minimap moves; True stops the move."""
    # If hotbox is visible, update hover state
    if view.nodeCreationHotbox.is_visible:
        if view.nodeCreationHotbox.handle_mouse_move(event.position().toPoint()):
            view.update()
            return True

    if SessionView(view.session).cached_show_minimap:
        view.minimap.updateHoverState(event.position().toPoint())

        if view.minimap.handleMouseMove(event.position().toPoint()):
            view.lastMousePos = event.position().toPoint()
            return True

    return False


def move_value_drag(view, event):
    """Feed a move to the in-progress value drag; True stops the move."""
    # A value drag owns the pointer: no hover work, no node drag, no link
    # drag. Checked first so none of the scans below run per sample.
    if SessionView(view.session).mung_state is not None and (event.buttons() & QtCore.Qt.LeftButton):
        mods = event.modifiers()
        SessionView(view.session).update_mung(
            event,
            bool(mods & QtCore.Qt.ShiftModifier),
            bool(mods & QtCore.Qt.ControlModifier),
        )
        view.lastMousePos = event.position().toPoint()
        view.update()
        return True
    return False


def move_update_hover(view, event, is_viewport_drag):
    """Refresh hover state unless a viewport drag bypasses it."""
    if not is_viewport_drag:
        SessionView(view.session).update_node_under_cursor(event.position().toPoint())
        view._updateValueHoverCursor(event.position().toPoint())

        if not view.session.draggingNodes:
            if SessionView(view.session).update_hovered_port(event.position().toPoint()):
                view.update()

        if not view.session.draggingNodes and not SessionView(view.session).dragging_link:
            # Update property tooltip on hover
            view._updatePropertyTooltip(event.position().toPoint())

            # Update link under cursor for hover highlighting
            worldMousePos = (
                QtCore.QPointF(event.position().toPoint()) / view.session.zoom
            ) + QtCore.QPointF(view.session.panX, view.session.panY)
            worldPos = SessionView.world_point(worldMousePos.x(), worldMousePos.y())

            newLinkUnderCursor = view.linkRenderer.findLinkUnderCursor(
                worldPos,
                view.session.links,
                view.session.zoom,
                SessionView(view.session).cached_link_line_width,
                spatialIndex=SessionView(view.session).spatial_index,
            )
            if newLinkUnderCursor != SessionView(view.session).link_under_cursor:
                SessionView(view.session).link_under_cursor = newLinkUnderCursor
                view.update()


def move_link_drag(view, event):
    """Advance the in-progress link drag; True stops the move."""
    # Handle link dragging
    if SessionView(view.session).dragging_link:
        SessionView(view.session).update_link_drag(event.position().toPoint())
        view.update()
        return True
    return False


def move_viewport_drag(view, event):
    """Pan or pan-zoom the viewport; True stops the move."""
    if event.buttons() & QtCore.Qt.MiddleButton or (
        view.session.spacePressed and event.buttons() & QtCore.Qt.LeftButton
    ):
        if view.session.ctrlPressedOnMouseDown:
            newZoom = view.session.zoom * (
                1.0
                + (event.position().toPoint().x() - view.lastMousePos.x()) / 120.0
            )
            focus = (view.mousePosOnMouseDown.x(), view.mousePosOnMouseDown.y())
            _viewmodel.gesture_zoom(view.session, focus, newZoom)
        else:
            dx = event.position().toPoint().x() - view.lastMousePos.x()
            dy = event.position().toPoint().y() - view.lastMousePos.y()
            _viewmodel.gesture_pan(view.session, dx, dy)
        view.update()
        view.lastMousePos = event.position().toPoint()
        return True
    return False


def move_left_drag(view, event):
    """Extend the marquee or move dragged nodes; True skips the tail."""
    if event.buttons() & QtCore.Qt.LeftButton:
        if view.session.marqueeActive:
            worldMousePos = (
                QtCore.QPointF(event.position().toPoint()) / view.session.zoom
            ) + QtCore.QPointF(view.session.panX, view.session.panY)
            current = (worldMousePos.x(), worldMousePos.y())
            _viewmodel.gesture_update_marquee(view.session, current)
            view.update()
            return True

        if view.session.draggingNodes:
            dx = (
                event.position().toPoint().x() - view.lastMousePos.x()
            ) / view.session.zoom
            dy = (
                event.position().toPoint().y() - view.lastMousePos.y()
            ) / view.session.zoom

            _viewmodel.gesture_update_node_drag(view.session, dx, dy)

    return False


def release_intercept_overlays(view, event):
    """Route hotbox and value-drag releases; True stops the release."""
    # Release the hotbox scrollbar first. It is the only overlay that
    # takes a press-drag-release, and the handlers below would otherwise
    # treat the release as ending a marquee or a link drag that never
    # started.
    if view.nodeCreationHotbox.is_visible:
        if view.nodeCreationHotbox.handle_mouse_release(
                event.position().toPoint()):
            view.update()
            return True
    # Finish a value press: a drag commits as ONE undo entry, a click with
    # no motion opens the keyboard editor instead. Before the link-drag
    # branch because a value press never started one.
    if SessionView(view.session).mung_state is not None:
        SessionView(view.session).finish_mung()
        view.update()
        return True
    return False


def release_link_drag(view, event):
    """Complete the in-progress link drag; True stops the release."""
    # Handle link drag completion
    if SessionView(view.session).dragging_link:
        # Refresh hover state at the release position so that
        # _completeLinkDrag sees the actual cursor location.  On Windows,
        # Qt may not emit a final mouseMoveEvent before the release,
        # leaving _hoveredPort / _dragLinkValidTarget stale from a
        # previous frame — which prevents _finishReconnectDisconnect
        # from running and skips the "Disconnect" undo entry.
        releasePos = event.position().toPoint()
        SessionView(view.session).update_hovered_port(releasePos)
        SessionView(view.session).update_link_drag(releasePos)
        SessionView(view.session).complete_link_drag()
        SessionView(view.session).dragging_link = False
        SessionView(view.session).drag_link_synthetic_target = None
        SessionView(view.session).drag_link_resolved_target = None
        view.update()
        return True
    return False


def release_minimap(view, event):
    """Release a minimap viewport drag; True stops the release."""
    # Always release a minimap viewport drag, even if the minimap was hidden
    # mid-drag: handleMouseRelease() is a no-op when no drag is in progress,
    # but if "Show Minimap" is toggled off after a drag starts, gating this on
    # _cachedShowMinimap would strand _viewportDragging=True and let a later
    # move hijack a pan once the minimap is shown again.
    if view.minimap.handleMouseRelease():
        return True
    return False


def release_node_drag_and_marquee(view, event):
    """Commit a node drag and a marquee, then sync the selection."""
    # End drag on all selected nodes - writes final positions to USD session layer
    if view.session.draggingNodes:
        _viewmodel.gesture_finish_node_drag(view.session)
        # Final node positions were just baked into the snapshot; rebuild the
        # port highlights once so the circles match (the drag itself kept them
        # live via the geometryChanged signal while draggingNodes was True).
        SessionView(view.session).port_highlights_dirty = True

    view.session.draggingNodes = False

    if view.session.marqueeActive:
        _viewmodel.gesture_finish_marquee(view.session)
        view.update()

    hasSelectedNodes = any(node.selected for node in view.session.nodes.values())

    if hasSelectedNodes:
        SessionView(view.session).sync_selection_to_primtree()


def mouseDoubleClickEvent(self, event):
    """Handle double-click events.

    Double-clicking on a dangling link or on a connected port whose
    connected node is missing adds the missing node to the graph.
    Double-clicking a non-dangling relationship link jumps to the
    endpoint farthest from the cursor so users can follow links to
    connected nodes that lie outside the current viewport.
    """
    if event.button() != QtCore.Qt.LeftButton:
        return
    if double_click_gesture(self, event):
        return
    # Default behavior for double-click on non-dangling elements
    QGLWidget.mouseDoubleClickEvent(self, event)


def mousePressEvent(self, event):
    if press_intercept_overlays(self, event):
        return

    if event.buttons() & QtCore.Qt.LeftButton and not self.session.spacePressed:
        if press_title_caret_toggle(self, event):
            return
        if press_group_fold_toggle(self, event):
            return
        if press_value_cell(self, event):
            return
        if press_hovered_port_link_start(self, event):
            return
        if press_arrowhead_reconnect(self, event):
            return
        if press_row_edge_link_start(self, event):
            return
        press_node_or_empty(self, event)

    self.update()


def mouseMoveEvent(self, event):
    if move_intercept_overlays(self, event):
        return

    # During an interactive pan or pan-zoom drag (middle-button, or
    # space + left-button), skip all hover/hit-testing entirely. The cursor
    # is not hovering content during a viewport drag, and these per-move
    # scans (node-under-cursor, hovered port, property tooltip, and link
    # hit-testing) are the dominant cost on large scenes -- they are why
    # panning feels heavier than zooming. The pan/zoom itself is handled
    # below; this mirrors the node-drag and link-drag branches, which also
    # bypass hover updates.
    isViewportDrag = bool(event.buttons() & QtCore.Qt.MiddleButton) or (
        self.session.spacePressed and bool(event.buttons() & QtCore.Qt.LeftButton)
    )

    if move_value_drag(self, event):
        return

    move_update_hover(self, event, isViewportDrag)
    if move_link_drag(self, event):
        return
    if move_viewport_drag(self, event):
        return
    if move_left_drag(self, event):
        return

    self.lastMousePos = event.position().toPoint()
    self.update()


def mouseReleaseEvent(self, event):
    if release_intercept_overlays(self, event):
        return
    if release_link_drag(self, event):
        return
    if release_minimap(self, event):
        return
    release_node_drag_and_marquee(self, event)


def guards_qt_boundary(handler):
    """Stop a Python exception escaping into Qt's virtual dispatch.

    These handlers override C++ virtuals, so an exception raised inside one has
    to be carried back out through shiboken. That path is not robust in this
    PySide build: a mouse release whose handler raised took the process down
    with SIGSEGV inside PepException_GetArgs, reading 0xffffffffffffffff, with
    no traceback -- so the Python bug that started it was invisible, which is
    the worst part.

    event()'s own `except RuntimeError` cannot cover this. It wraps
    super().event(), and super().event() is where the boundary crash happens,
    so it only ever sees the failures shiboken survived long enough to report.
    Catching here, before the exception is handed back to C++, is what keeps
    the process alive AND produces a traceback to act on.

    The event is dropped, which for a mouse or key handler means one lost
    interaction rather than a lost session.
    """
    @functools.wraps(handler)
    def guarded(self, event):
        try:
            return handler(self, event)
        except Exception:
            SessionView.warn("%s.%s raised; the event was dropped. This is a bug -- "
                    "please report the traceback:\n%s"
                    % (type(self).__name__, handler.__name__,
                       traceback.format_exc()))
            return None

    return guarded


class GraphWidgetBase(QGLWidget):
    """Qt base for the noodle graph view: signals, guards, event overrides.

    ``GraphCanvas`` derives this and inherits every binding below, so
    ``GraphCanvas.<name>(duck_self, ...)`` unbound calls keep working with
    their original signatures (a duck canvas carries ``session``). Each right-hand side is the
    module function above; overrides that
    originally had ``_guardsQtBoundary`` keep it, and the static hotbox
    helper keeps its descriptor. ``nodeGraphReplaced`` moved here with
    its contract: it is emitted whenever ``nodeGraph`` is reassigned.
    """

    # Emitted whenever ``nodeGraph`` is reassigned (e.g. when a new stage
    # or blueprint is loaded and the underlying NodeGraph instance is swapped).
    # Listeners that subscribed to NodeGraph callbacks need this so they can
    # re-register on the new instance.
    nodeGraphReplaced = QtCore.Signal()

    _VALUE_CURSORS = {
        noodlesValues.KIND_FLOAT: QtCore.Qt.SizeHorCursor,
        noodlesValues.KIND_INT: QtCore.Qt.SizeHorCursor,
        noodlesValues.KIND_TEXT: QtCore.Qt.IBeamCursor,
        noodlesValues.KIND_TOKEN_ENUM: QtCore.Qt.PointingHandCursor,
        noodlesValues.KIND_BOOL: QtCore.Qt.PointingHandCursor,
    }


    _ownerCallback = QtCore.Signal(object)
    _widgetPoint = staticmethod(QtCore.QPoint)
    _widgetPointF = staticmethod(QtCore.QPointF)
    _widgetElapsedTimer = staticmethod(QtCore.QElapsedTimer)

    def _configureWidgetFormat(self):
        glFormat = QGLFormat()
        glFormat.setVersion(3, 2)
        glFormat.setProfile(QGLFormat.OpenGLContextProfile.CoreProfile)
        glFormat.setSamples(4)
        QGLFormat.setDefaultFormat(glFormat)
        self.setFormat(glFormat)

    def _configureWidgetInput(self):
        self.setAttribute(QtCore.Qt.WA_Hover, True)
        self.setFocusPolicy(QtCore.Qt.StrongFocus)
        self.setMouseTracking(True)
        self.setMinimumSize(400, 300)

    def _createTooltipTimer(self):
        timer = QtCore.QTimer(self)
        timer.setSingleShot(True)
        timer.setInterval(500)
        timer.timeout.connect(self._showPropertyTooltip)
        return timer

    def _initOwnerCallbacks(self):
        self._ownerThread = get_ident()
        self._callbacksClosed = False
        self._refreshTimers = set()
        self._ownerCallback.connect(self._runOwnerCallback, QtCore.Qt.QueuedConnection)

    def _isOwnerThread(self):
        return self._ownerThread == get_ident()

    def _postDeferred(self, callback, delay_ms=0):
        """Run *callback* once from the event loop, after *delay_ms*."""
        QtCore.QTimer.singleShot(delay_ms, callback)

    def _resetCursor(self):
        """Put the arrow cursor back (a value-cell drag cursor ends)."""
        self.setCursor(QtCore.Qt.ArrowCursor)

    def _postOwnerCallback(self, callback):
        if not self._callbacksClosed:
            self._ownerCallback.emit(callback)

    @QtCore.Slot(object)
    def _runOwnerCallback(self, callback):
        if not self._callbacksClosed:
            callback()

    def _disposeOwnerCallbacks(self):
        self._callbacksClosed = True
        self._tooltipTimer.stop()
        self._tooltipTimer.timeout.disconnect(self._showPropertyTooltip)
        for timer in self._refreshTimers:
            timer.stop()
            timer.deleteLater()
        self._refreshTimers.clear()

    # Raw Qt event dispatch and the keyboard/mouse-wheel overrides.
    event = event
    keyPressEvent = guards_qt_boundary(keyPressEvent)
    keyReleaseEvent = guards_qt_boundary(keyReleaseEvent)
    wheelEvent = guards_qt_boundary(wheelEvent)
    enterEvent = enterEvent
    leaveEvent = leaveEvent
    contextMenuEvent = contextMenuEvent
    closeEvent = closeEvent
    timerEvent = timerEvent
    focusNextPrevChild = focusNextPrevChild

    # Shortcuts: conflict migration, widget actions, live updates.
    _shouldInterceptShortcut = _shouldInterceptShortcut
    _setupShortcuts = _setupShortcuts
    _resolveShortcutConflicts = _resolveShortcutConflicts
    updateShortcuts = updateShortcuts

    # Context menu, container opening, preferences dialog.
    _getContextMenuConf = _getContextMenuConf
    _initContextMenu = _initContextMenu
    _updateContextMenuState = _updateContextMenuState
    _showPinSelectionMenu = _showPinSelectionMenu
    _openPreferences = _openPreferences
    _onPreferencesClosed = _onPreferencesClosed

    # Node-creation hotbox content.
    _updateNodeCreationHotbox = _updateNodeCreationHotbox
    _apiSchemaHotboxItems = staticmethod(_apiSchemaHotboxItems)

    # Hotkey, toast and warning popups.
    _showHotkeyPopup = _showHotkeyPopup
    _showPopupMessage = _showPopupMessage
    _showWarningPopup = _showWarningPopup

    # Value-cell press dispatch and the token popup it opens.
    _onValueCellPressed = _onValueCellPressed
    _openTokenPopup = _openTokenPopup
    _closeTokenPopup = _closeTokenPopup
    _handleTokenPopupPress = _handleTokenPopupPress
