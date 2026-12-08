import time

from pxr import Sdf, Usd


def _Check(condition, message):
    if not condition:
        raise AssertionError(message)


def _Pump(QtWidgets, seconds):
    end = time.time() + seconds
    while time.time() < end:
        QtWidgets.QApplication.processEvents()
        time.sleep(0.01)


def _Shot(api, QtWidgets):
    api.UpdateViewport()
    _Pump(QtWidgets, 0.3)
    image = api.GrabViewportShot()
    _Check(image is not None and not image.isNull(), "a viewport picture")
    for _ in range(5):
        _Pump(QtWidgets, 0.05)
        again = api.GrabViewportShot()
        if (again is not None and again.size() == image.size() and
                _Difference(image, again) < 300):
            return again
        image = again
    return image


def _Difference(a, b, step=4):
    _Check(a.size() == b.size(), "pictures of one size")
    count = 0
    for y in range(0, a.height(), step):
        for x in range(0, a.width(), step):
            if a.pixel(x, y) != b.pixel(x, y):
                count += 1
    return count


def _TestOnionSkin(appController, api, container, QtWidgets):
    import onionSkinUI
    settings = container._OnionSkinSettings()
    _Check(not settings.enabled, "off to start with")
    appController._dataModel.currentFrame = Usd.TimeCode(1012)
    _Pump(QtWidgets, 1.0)
    plain = _Shot(api, QtWidgets)
    noise = max(_Difference(plain, _Shot(api, QtWidgets)) for _ in range(4))
    _Check(noise < 150, "the plain viewport is steady: %d" % noise)
    drawn = noise + 120
    import os
    out = os.environ.get("RIGEXEC_ONION_SKIN_KEEP")
    if out:
        plain.save(os.path.join(out, "plain.png"))

    settings.framesBefore = 3
    settings.framesAfter = 3
    settings.frameStep = 6
    settings.opacity = 1.0
    container._ToggleOnionSkin()
    _Check(settings.enabled, "the menu item turns it on")
    ghosted = plain
    changed = 0
    for _ in range(40):
        _Pump(QtWidgets, 0.25)
        ghosted = _Shot(api, QtWidgets)
        changed = _Difference(plain, ghosted)
        if changed > drawn:
            break
    if out:
        ghosted.save(os.path.join(out, "ghosted.png"))
    _Check(changed > drawn, "ghosts are drawn: %d samples changed" % changed)

    appController._dataModel.currentFrame = Usd.TimeCode(1030)
    moved = ghosted
    for _ in range(40):
        _Pump(QtWidgets, 0.25)
        moved = _Shot(api, QtWidgets)
        if _Difference(ghosted, moved) > drawn:
            break
    _Check(_Difference(ghosted, moved) > drawn, "ghosts follow the frame")
    appController._dataModel.currentFrame = Usd.TimeCode(1012)
    _Pump(QtWidgets, 1.0)

    panel = container._OpenOnionSkinPanel(api)
    _Check(container._OpenOnionSkinPanel(api) is panel, "one panel")
    _Check(panel._spins["framesBefore"].value() == 3 and
           panel._enabled.isChecked(), "the panel shows the settings")
    panel._spins["framesAfter"].setValue(1)
    _Check(settings.framesAfter == 1, "the panel edits the settings")
    panel._enabled.setChecked(False)
    _Check(not settings.enabled, "the panel turns it off")
    restored = plain
    for _ in range(20):
        _Pump(QtWidgets, 0.2)
        restored = _Shot(api, QtWidgets)
        if _Difference(plain, restored) <= noise * 2 + 20:
            break
    if out and _Difference(plain, restored) > noise * 2 + 20:
        restored.save(os.path.join(out, "restored.png"))
    _Check(_Difference(plain, restored) <= noise * 2 + 20,
           "off draws the viewport as it was: %d"
           % _Difference(plain, restored))
    panel.close()
    _Check(isinstance(panel, onionSkinUI.OnionSkinPanel), "the panel type")


def _Mouse(QtCore, QtGui, kind, widget, x, y, button, buttons,
           modifiers=None):
    point = QtCore.QPointF(float(x), float(y))
    glob = widget.mapToGlobal(QtCore.QPoint(int(x), int(y)))
    return QtGui.QMouseEvent(
        kind, point, QtCore.QPointF(float(glob.x()), float(glob.y())),
        button, buttons,
        QtCore.Qt.NoModifier if modifiers is None else modifiers)


def _WaitChange(api, QtWidgets, reference, threshold, rounds=40):
    image = reference
    for _ in range(rounds):
        _Pump(QtWidgets, 0.15)
        image = _Shot(api, QtWidgets)
        if _Difference(reference, image) > threshold:
            break
    return image


def _TestToolbarButton(container, QtCore, QtWidgets):
    import gizmoUI
    bar = gizmoUI.GetController().toolbar
    action = getattr(bar, "onionSkinAction", None)
    _Check(action is not None and action.isCheckable() and
           not action.icon().isNull() and action.toolTip(),
           "the viewport toolbar has an onion skin button")
    settings = container._OnionSkinSettings()
    was = settings.enabled
    action.trigger()
    _Check(settings.enabled != was, "the button switches the ghosts")
    settings.enabled = was
    _Check(action.isChecked() == was, "and follows the setting")
    button = bar.widgetForAction(action)
    button.customContextMenuRequested.emit(QtCore.QPoint(2, 2))
    _Pump(QtWidgets, 0.2)
    panel = getattr(container, "_onionSkinPanel", None)
    _Check(panel is not None and panel.isVisible(),
           "right-clicking the button opens the options")
    panel.close()


def _TestMung(container, QtCore, QtGui, QtWidgets):
    settings = container._OnionSkinSettings()
    panel = container._OpenOnionSkinPanel()
    settings.framesAfter = 2
    edit = panel._spins["framesAfter"].lineEdit()
    left = QtCore.Qt.LeftButton
    y = edit.height() / 2.0
    QtWidgets.QApplication.sendEvent(edit, _Mouse(
        QtCore, QtGui, QtCore.QEvent.MouseButtonPress, edit, 10, y, left,
        left))
    for x in (12, 20, 30):
        QtWidgets.QApplication.sendEvent(edit, _Mouse(
            QtCore, QtGui, QtCore.QEvent.MouseMove, edit, x, y,
            QtCore.Qt.NoButton, left))
    _Check(settings.framesAfter == 10,
           "dragging sideways in the field munges it: %d"
           % settings.framesAfter)
    QtWidgets.QApplication.sendEvent(edit, _Mouse(
        QtCore, QtGui, QtCore.QEvent.MouseMove, edit, 4, y,
        QtCore.Qt.NoButton, left))
    _Check(settings.framesAfter == 0, "and back down, clamped: %d"
           % settings.framesAfter)
    QtWidgets.QApplication.sendEvent(edit, _Mouse(
        QtCore, QtGui, QtCore.QEvent.MouseButtonRelease, edit, 4, y, left,
        QtCore.Qt.NoButton))
    settings.framesAfter = 2
    panel.close()


def _TestDragGhosts(appController, api, container, QtCore, QtGui,
                    QtWidgets):
    import gizmoPreview
    import gizmoUI
    import graphEditorUI
    settings = container._OnionSkinSettings()
    settings.framesBefore = 0
    settings.framesAfter = 2
    settings.frameStep = 8
    settings.opacity = 1.0
    settings.enabled = True
    appController._dataModel.currentFrame = Usd.TimeCode(1024)
    _Pump(QtWidgets, 1.0)
    imaging = container._Imaging()
    before = _Shot(api, QtWidgets)
    for _ in range(60):
        _Pump(QtWidgets, 0.25)
        shot = _Shot(api, QtWidgets)
        settled = (imaging.HasFrameDemand() == 0 and
                   _Difference(before, shot) < 120)
        before = shot
        if settled:
            break
    noise = max(_Difference(before, _Shot(api, QtWidgets)) for _ in range(3))
    drawn = noise + 120

    stage = api.stage
    hand = "/Shot/HeroArm/Rig/Controls/HandIK"
    ty = Sdf.Path(hand + ".avars:ty")
    gizmoPreview.Push({ty: 3.0 + 4.0}, session=api, stage=stage)
    gizmoPreview.Push({ty: 3.0 + 8.0}, session=api, stage=stage)
    dragged = _WaitChange(api, QtWidgets, before, drawn)
    _Check(_Difference(before, dragged) > drawn,
           "ghosts follow a gizmo drag before it is released: %d"
           % _Difference(before, dragged))
    gizmoPreview.End(session=api, stage=stage, publish=True)
    back = before
    for _ in range(40):
        _Pump(QtWidgets, 0.15)
        back = _Shot(api, QtWidgets)
        if _Difference(before, back) <= noise * 2 + 20:
            break
    _Check(_Difference(before, back) <= noise * 2 + 20,
           "an aborted drag puts the ghosts back: %d"
           % _Difference(before, back))

    prim = stage.GetPrimAtPath(hand)
    api.ClearPrimSelection()
    api.AddPrimToSelection(prim)
    _Pump(QtWidgets, 0.3)
    controller = gizmoUI.GetController()
    panel = graphEditorUI.OpenGraphEditor(api, controller.undoStack)
    panel.resize(1200, 720)
    panel.FrameAll()
    _Pump(QtWidgets, 0.3)
    canvas = panel.canvas
    keys = [k for k in canvas.KeyPixels().get("HandIK.avars:ty") or []
            if abs(k[2] - 1048.0) < 1e-9]
    _Check(keys, "the graph editor draws the 1048 key")
    x, y = keys[0][0], keys[0][1]
    left = QtCore.Qt.LeftButton
    _Pump(QtWidgets, 0.2)
    QtWidgets.QApplication.sendEvent(canvas, _Mouse(
        QtCore, QtGui, QtCore.QEvent.MouseButtonPress, canvas, x, y, left,
        left))
    for step in range(1, 5):
        QtWidgets.QApplication.sendEvent(canvas, _Mouse(
            QtCore, QtGui, QtCore.QEvent.MouseMove, canvas, x,
            y - 40.0 * step, QtCore.Qt.NoButton, left))
        _Pump(QtWidgets, 0.1)
    sample = gizmoPreview.LastSample(api)
    _Check(sample is not None and sample.curves and
           set(sample.curves) <= set(path for path, _ in sample.slots),
           "the curve drag shares its curves")
    curving = _WaitChange(api, QtWidgets, before, drawn)
    _Check(_Difference(before, curving) > drawn,
           "ghosts follow a curve drag before it is released: %d"
           % _Difference(before, curving))
    QtWidgets.QApplication.sendEvent(canvas, _Mouse(
        QtCore, QtGui, QtCore.QEvent.MouseButtonRelease, canvas, x,
        y - 160.0, left, QtCore.Qt.NoButton))
    for _ in range(100):
        if not panel.HasPendingCommit():
            break
        _Pump(QtWidgets, 0.02)
    committed = _Shot(api, QtWidgets)
    _Check(_Difference(before, committed) > drawn,
           "ghosts stay on the dragged pose while the commit warms")
    settled = committed
    for _ in range(30):
        _Pump(QtWidgets, 0.2)
        settled = _Shot(api, QtWidgets)
    import os
    keep = os.environ.get("RIGEXEC_ONION_SKIN_KEEP")
    if keep and _Difference(curving, settled) > drawn:
        before.save(os.path.join(keep, "drag_before.png"))
        curving.save(os.path.join(keep, "drag_curving.png"))
        committed.save(os.path.join(keep, "drag_committed.png"))
        settled.save(os.path.join(keep, "drag_settled.png"))
    _Check(_Difference(curving, settled) <= drawn,
           "the committed ghosts match what the drag showed: %d"
           % _Difference(curving, settled))
    controller.undoStack.Undo()
    panel.close()
    settings.enabled = False
    _Pump(QtWidgets, 1.0)


def _Drag(QtCore, QtGui, QtWidgets, tree, start, end):
    viewport = tree.viewport()

    def send(kind, pos, button, buttons):
        event = QtGui.QMouseEvent(
            kind, QtCore.QPointF(pos), QtCore.QPointF(
                viewport.mapToGlobal(pos)), button, buttons,
            QtCore.Qt.NoModifier)
        QtWidgets.QApplication.sendEvent(viewport, event)

    middle = QtCore.Qt.MiddleButton
    send(QtCore.QEvent.MouseButtonPress, start, middle, middle)
    steps = 6
    for i in range(1, steps + 1):
        pos = QtCore.QPoint(
            start.x() + (end.x() - start.x()) * i // steps,
            start.y() + (end.y() - start.y()) * i // steps)
        send(QtCore.QEvent.MouseMove, pos, QtCore.Qt.NoButton, middle)
    send(QtCore.QEvent.MouseButtonRelease, end, middle, QtCore.Qt.NoButton)
    _Pump(QtWidgets, 0.4)


def _Center(appController, tree, path):
    item = appController._getItemAtPath(Sdf.Path(path), ensureExpanded=True)
    tree.scrollToItem(item)
    QtWidgets = __import__("pxr.Usdviewq.qt", fromlist=["QtWidgets"]).QtWidgets
    QtWidgets.QApplication.processEvents()
    rect = tree.visualItemRect(item)
    _Check(rect.isValid(), "a row for %s" % path)
    return rect.center()


def _TestReparent(appController, api, container, QtCore, QtGui, QtWidgets):
    stage = appController._dataModel.stage
    tree = appController._ui.primView
    _Check(getattr(container, "_outlinerReparent", None) is not None,
           "the hierarchy drag is installed")
    undo = container._UndoStack()
    stage.DefinePrim("/DragParent", "Xform")
    stage.DefinePrim("/DragChild", "Xform")
    stage.DefinePrim("/DragOther", "Xform")
    _Pump(QtWidgets, 0.5)

    _Drag(QtCore, QtGui, QtWidgets, tree,
          _Center(appController, tree, "/DragChild"),
          _Center(appController, tree, "/DragParent"))
    _Check(stage.GetPrimAtPath("/DragParent/DragChild") and
           not stage.GetPrimAtPath("/DragChild"),
           "a middle drag moves the prim under the row it is dropped on")
    _Check(undo.UndoText() == "Move DragChild under /DragParent",
           "one undo step: %r" % undo.UndoText())
    _Check([str(p) for p in api.dataModel.selection.getPrimPaths()] ==
           ["/DragParent/DragChild"], "the moved prim is selected")

    undo.Undo()
    _Pump(QtWidgets, 0.4)
    _Check(stage.GetPrimAtPath("/DragChild") and
           not stage.GetPrimAtPath("/DragParent/DragChild"), "undo")
    undo.Redo()
    _Pump(QtWidgets, 0.4)

    root = tree.invisibleRootItem().child(0)
    _Drag(QtCore, QtGui, QtWidgets, tree,
          _Center(appController, tree, "/DragParent/DragChild"),
          tree.visualItemRect(root).center())
    _Check(stage.GetPrimAtPath("/DragChild") and
           not stage.GetPrimAtPath("/DragParent/DragChild"),
           "a drop on the root row moves the prim into the root")

    before = undo.UndoText()
    _Drag(QtCore, QtGui, QtWidgets, tree,
          _Center(appController, tree, "/DragParent"),
          _Center(appController, tree, "/DragParent"))
    _Check(undo.UndoText() == before and stage.GetPrimAtPath("/DragParent"),
           "a drop on itself does nothing")

    api.dataModel.selection.setPrimPath(Sdf.Path("/DragChild"))
    api.dataModel.selection.addPrimPath(Sdf.Path("/DragOther"))
    _Pump(QtWidgets, 0.3)
    _Drag(QtCore, QtGui, QtWidgets, tree,
          _Center(appController, tree, "/DragOther"),
          _Center(appController, tree, "/DragParent"))
    _Check(stage.GetPrimAtPath("/DragParent/DragChild") and
           stage.GetPrimAtPath("/DragParent/DragOther"),
           "dragging a selected row moves the whole selection")
    _Check(undo.UndoText() == "Move 2 prims under /DragParent",
           undo.UndoText())
    undo.Undo()
    _Pump(QtWidgets, 0.4)
    _Check(stage.GetPrimAtPath("/DragChild") and
           stage.GetPrimAtPath("/DragOther"), "one undo for the selection")


def testUsdviewInputFunction(appController):
    from pxr.Usdviewq.qt import QtCore, QtGui, QtWidgets
    import rigExecUsdview

    api = appController._usdviewApi
    container = rigExecUsdview.ContainerFor(api)
    _Check(container is not None, "the RigExec container is loaded")
    _Pump(QtWidgets, 1.0)
    viewSettings = appController._dataModel.viewSettings
    showGuides = viewSettings.displayGuide
    viewSettings.displayGuide = False
    _TestOnionSkin(appController, api, container, QtWidgets)
    _TestToolbarButton(container, QtCore, QtWidgets)
    _TestMung(container, QtCore, QtGui, QtWidgets)
    _TestDragGhosts(appController, api, container, QtCore, QtGui, QtWidgets)
    viewSettings.displayGuide = showGuides
    _TestReparent(appController, api, container, QtCore, QtGui, QtWidgets)
    print("RIGEXEC_ONION_SKIN_OK ghosts drawn, follow the frame, panel, "
          "mung, follow gizmo and curve drags; hierarchy middle drag, root "
          "drop, selection, undo")
