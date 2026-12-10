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


def _TestMotionTrails(appController, api, container, QtCore, QtGui,
                      QtWidgets):
    import gizmoPreview
    import gizmoUI
    import motionTrailModel
    import timelineKeysModel
    settings = container._OnionSkinSettings()
    settings.enabled = False
    settings.framesBefore = 1
    settings.framesAfter = 2
    settings.frameStep = 8
    settings.opacity = 0.5
    appController._dataModel.currentFrame = Usd.TimeCode(1024)
    stage = api.stage
    hand = "/Shot/HeroArm/Rig/Controls/HandIK"
    api.ClearPrimSelection()
    api.AddPrimToSelection(stage.GetPrimAtPath(hand))
    settings.trails = True
    trails = container._motionTrails
    _Check(trails is not None, "the motion trails are installed")
    for _ in range(80):
        _Pump(QtWidgets, 0.15)
        drawn = trails.Trails()
        if drawn and drawn[0].Complete():
            break
    drawn = trails.Trails()
    _Check(len(drawn) == 1 and drawn[0].Complete(),
           "the selected control's trail fills from frames on demand")
    samples = drawn[0].samples
    _Check([s.time for s in samples] ==
           [float(t) for t in range(1016, 1041)] or
           all(1016 <= s.time <= 1040 for s in samples),
           "the trail spans the onion range")
    spread = max((s.world - samples[0].world).GetLength() for s in samples)
    _Check(spread > 1e-3, "the pivot moves over the range: %g" % spread)
    _Check(all(abs(s.alpha - motionTrailModel.Fade(s.offset, settings))
               < 1e-9 for s in samples), "trail fades like the ghosts")
    _Check(all(s.screen is not None for s in samples), "projected")

    controller = gizmoUI.GetController()
    view = controller._view
    ratio = float(view.devicePixelRatioF())
    left = QtCore.Qt.LeftButton
    keyed = set(timelineKeysModel.KeyFrames(
        stage, timelineKeysModel.KeyedCurves(stage, [], [Sdf.Path(hand)])))
    pick = next(s for s in samples if s.time == 1032.0)
    x, y = pick.screen[0] / ratio, pick.screen[1] / ratio
    QtWidgets.QApplication.sendEvent(view, _Mouse(
        QtCore, QtGui, QtCore.QEvent.MouseButtonPress, view, x, y, left,
        left))
    QtWidgets.QApplication.sendEvent(view, _Mouse(
        QtCore, QtGui, QtCore.QEvent.MouseButtonRelease, view, x, y, left,
        QtCore.Qt.NoButton))
    _Pump(QtWidgets, 0.3)
    _Check(controller.EditFrame() == 1032.0,
           "a click on the trail puts the gizmo at that frame")
    _Check(api.frame.GetValue() == 1024.0, "without moving the time")

    target = next(s.time for s in samples
                  if s.time not in keyed and s.offset > 0 and
                  s.time != 1032.0)
    pick = next(s for s in trails.Trails()[0].samples if s.time == target)
    start = pick.world
    x, y = pick.screen[0] / ratio, pick.screen[1] / ratio
    QtWidgets.QApplication.sendEvent(view, _Mouse(
        QtCore, QtGui, QtCore.QEvent.MouseButtonPress, view, x, y, left,
        left))
    for step in range(1, 6):
        QtWidgets.QApplication.sendEvent(view, _Mouse(
            QtCore, QtGui, QtCore.QEvent.MouseMove, view, x + 12.0 * step,
            y, QtCore.Qt.NoButton, left))
        _Pump(QtWidgets, 0.1)
    sample = gizmoPreview.LastSample(api)
    _Check(sample is not None and sample.editTime == target,
           "dragging an in-between edits that frame")
    _Check(controller.EditFrame() == target, "the gizmo follows to it")
    moved = None
    for _ in range(40):
        _Pump(QtWidgets, 0.1)
        moved = next((s for s in trails.Trails()[0].samples
                      if s.time == target and s.world is not None), None)
        if moved is not None and (moved.world - start).GetLength() > 1e-3:
            break
    _Check(moved is not None and (moved.world - start).GetLength() > 1e-3,
           "the trail follows the drag")
    QtWidgets.QApplication.sendEvent(view, _Mouse(
        QtCore, QtGui, QtCore.QEvent.MouseButtonRelease, view,
        x + 60.0, y, left, QtCore.Qt.NoButton))
    _Pump(QtWidgets, 1.0)
    after = set(timelineKeysModel.KeyFrames(
        stage, timelineKeysModel.KeyedCurves(stage, [], [Sdf.Path(hand)])))
    _Check(target in after and target not in keyed,
           "releasing keys the in-between frame: %r" % sorted(after))
    _Check(api.frame.GetValue() == 1024.0, "the time never moved")
    controller.undoStack.Undo()
    _Pump(QtWidgets, 0.5)
    restored = set(timelineKeysModel.KeyFrames(
        stage, timelineKeysModel.KeyedCurves(stage, [], [Sdf.Path(hand)])))
    _Check(restored == keyed, "undo removes the key")
    _TestTrailTangents(api, controller, trails, QtCore, QtGui, QtWidgets)

    settings.trailsWholeTimeline = True
    _Pump(QtWidgets, 0.5)
    dataModel = appController._dataModel
    spanned = [s.time for s in trails.Trails()[0].samples]
    _Check(spanned[0] == float(dataModel.frameRangeBegin) and
           spanned[-1] == float(dataModel.frameRangeEnd),
           "the whole-timeline trail spans the playback range: %r..%r"
           % (spanned[0], spanned[-1]))
    settings.trailsWholeTimeline = False
    settings.trails = False
    _Pump(QtWidgets, 0.3)
    _Check(not trails.Trails(), "trails off")


def _TestPlainPrims(appController, api, container, QtWidgets):
    from pxr import Gf, UsdGeom
    stage = api.stage
    settings = container._OnionSkinSettings()
    settings.framesBefore = 2
    settings.framesAfter = 2
    settings.frameStep = 6
    settings.opacity = 1.0
    settings.enabled = False
    appController._dataModel.currentFrame = Usd.TimeCode(1024)
    box = UsdGeom.BBoxCache(Usd.TimeCode(1024), [UsdGeom.Tokens.default_])
    bounds = box.ComputeWorldBound(stage.GetPseudoRoot()).ComputeAlignedRange()
    center = bounds.GetMidpoint()
    size = max(bounds.GetSize())
    layer = stage.GetSessionLayer()
    with Usd.EditContext(stage, layer):
        prop = UsdGeom.Xform.Define(stage, "/PlainProp")
        cube = UsdGeom.Cube.Define(stage, "/PlainProp/Box")
        cube.CreateSizeAttr(size * 0.08)
        move = prop.AddTranslateOp()
        for frame, side in ((1000, -0.3), (1048, 0.3)):
            move.Set(Gf.Vec3d(center) + Gf.Vec3d(side * size, 0, 0),
                     Usd.TimeCode(frame))
    settings.enabled = True
    _Pump(QtWidgets, 1.0)
    animated = _Shot(api, QtWidgets)
    with Usd.EditContext(stage, layer):
        held = move.Get(Usd.TimeCode(1024))
        move.GetAttr().Clear()
        move.Set(held)
    still = animated
    changed = 0
    for _ in range(20):
        _Pump(QtWidgets, 0.25)
        still = _Shot(api, QtWidgets)
        changed = _Difference(animated, still)
        if changed > 60:
            break
    _Check(changed > 60, "an animated prop outside any rig has ghosts, and "
           "they go when its animation does: %d" % changed)
    with Usd.EditContext(stage, layer):
        for frame, side in ((1000, -0.3), (1048, 0.3)):
            move.Set(Gf.Vec3d(center) + Gf.Vec3d(side * size, 0, 0),
                     Usd.TimeCode(frame))
    settings.enabled = False
    settings.trails = True
    api.ClearPrimSelection()
    api.AddPrimToSelection(stage.GetPrimAtPath("/PlainProp"))
    trails = container._motionTrails
    for _ in range(40):
        _Pump(QtWidgets, 0.15)
        drawn = trails.Trails()
        if drawn and drawn[0].Complete():
            break
    drawn = trails.Trails()
    _Check(len(drawn) == 1 and drawn[0].Complete(),
           "a plain Xform has a trail")
    samples = drawn[0].samples
    spread = max((s.world - samples[0].world).GetLength() for s in samples)
    _Check(spread > size * 0.05, "the plain trail follows the Xform: %g"
           % spread)
    settings.trails = False
    api.ClearPrimSelection()
    stage.RemovePrim("/PlainProp")
    _Pump(QtWidgets, 0.5)


def _Key(QtCore, QtGui, QtWidgets, view, key):
    for kind in (QtCore.QEvent.KeyPress, QtCore.QEvent.KeyRelease):
        QtWidgets.QApplication.sendEvent(view, QtGui.QKeyEvent(
            kind, key, QtCore.Qt.NoModifier))
    _Pump(QtWidgets, 0.3)


def _TestTrailTangents(api, controller, trails, QtCore, QtGui, QtWidgets):
    import graphModel
    import motionTrailTangents
    stage = api.stage
    hand = "/Shot/HeroArm/Rig/Controls/HandIK"
    prim = stage.GetPrimAtPath(hand)
    splineTimes = set()
    for name in motionTrailTangents.AVAR_T:
        attr = prim.GetAttribute(name)
        if attr and attr.HasSpline():
            splineTimes.update(attr.GetSpline().GetKnots().keys())
    shown = [s.time for s in trails.Trails()[0].samples]
    times = sorted(t for t in splineTimes if shown[0] <= t <= shown[-1])
    _Check(times, "a translate key inside the trail: %r" % sorted(splineTimes))
    time = times[0]
    controller.SetEditFrame(time)
    for _ in range(30):
        _Pump(QtWidgets, 0.1)
        if trails.Tangents():
            break
    _Check(trails.Tangents(), "the selected key draws tangent handles")
    view = controller._view
    paths = [prim.GetAttribute(n).GetPath()
             for n in motionTrailTangents.AVAR_T
             if prim.GetAttribute(n).HasSpline() and
             prim.GetAttribute(n).GetSpline().GetKnot(time) is not None]

    def Knots():
        return [stage.GetAttributeAtPath(p).GetSpline().GetKnot(time)
                for p in paths]

    depth = len(controller.undoStack._undo) if hasattr(
        controller.undoStack, "_undo") else None
    _Key(QtCore, QtGui, QtWidgets, view, QtCore.Qt.Key_4)
    _Check(all(k.GetPostTanSlope() == 0.0 for k in Knots()),
           "4 flattens the key's tangents")
    _Key(QtCore, QtGui, QtWidgets, view, QtCore.Qt.Key_T)
    _Check(not any(graphModel.IsUnified(k) for k in Knots()),
           "T breaks them")
    _Key(QtCore, QtGui, QtWidgets, view, QtCore.Qt.Key_T)
    _Check(all(graphModel.IsUnified(k) for k in Knots()), "T again unifies")
    _Pump(QtWidgets, 0.5)
    key = trails.Tangents()[0]
    end = key.screen.get(graphModel.SIDE_OUT)
    _Check(end is not None, "the out handle is on screen")
    ratio = float(view.devicePixelRatioF())
    x, y = end[0] / ratio, end[1] / ratio
    left = QtCore.Qt.LeftButton
    before = [k.GetPostTanSlope() for k in Knots()]
    QtWidgets.QApplication.sendEvent(view, _Mouse(
        QtCore, QtGui, QtCore.QEvent.MouseButtonPress, view, x, y, left,
        left))
    for step in range(1, 5):
        QtWidgets.QApplication.sendEvent(view, _Mouse(
            QtCore, QtGui, QtCore.QEvent.MouseMove, view, x + 10.0 * step,
            y - 10.0 * step, QtCore.Qt.NoButton, left))
        _Pump(QtWidgets, 0.1)
    import gizmoPreview
    sample = gizmoPreview.LastSample(api)
    _Check(sample is not None and sample.curves,
           "a tangent drag previews its curves")
    QtWidgets.QApplication.sendEvent(view, _Mouse(
        QtCore, QtGui, QtCore.QEvent.MouseButtonRelease, view, x + 40.0,
        y - 40.0, left, QtCore.Qt.NoButton))
    _Pump(QtWidgets, 0.8)
    after = [k.GetPostTanSlope() for k in Knots()]
    _Check(after != before, "dragging the handle changes the slopes: %r -> %r"
           % (before, after))
    _Check(all(graphModel.IsUnified(k) for k in Knots()),
           "a unified key stays unified")
    for _ in range(4):
        controller.undoStack.Undo()
    _Pump(QtWidgets, 0.5)
    controller.SetEditFrame(None)
    _Pump(QtWidgets, 0.3)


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

    def rowNames(path):
        item = appController._getItemAtPath(Sdf.Path(path),
                                            ensureExpanded=True)
        return [item.child(i).prim.GetName()
                for i in range(item.childCount())]

    def edge(path, top):
        item = appController._getItemAtPath(Sdf.Path(path),
                                            ensureExpanded=True)
        tree.scrollToItem(item)
        QtWidgets.QApplication.processEvents()
        rect = tree.visualItemRect(item)
        return QtCore.QPoint(rect.center().x(),
                             rect.top() + 1 if top else rect.bottom() - 1)

    names = [n for n in stage.GetPseudoRoot().GetAllChildrenNames()]
    _Check(names.index("DragOther") > names.index("DragParent"), names)
    _Drag(QtCore, QtGui, QtWidgets, tree,
          _Center(appController, tree, "/DragOther"),
          edge("/DragParent", True))
    names = list(stage.GetPseudoRoot().GetAllChildrenNames())
    _Check(names.index("DragOther") == names.index("DragParent") - 1,
           "a drop on a row's top edge puts the prim before it: %r" % names)
    _Check(undo.UndoText() == "Move DragOther before DragParent",
           undo.UndoText())
    shown = rowNames("/")
    _Check(shown.index("DragOther") == shown.index("DragParent") - 1,
           "the hierarchy shows the new order: %r" % shown)

    _Drag(QtCore, QtGui, QtWidgets, tree,
          _Center(appController, tree, "/DragOther"),
          edge("/DragChild", False))
    names = list(stage.GetPseudoRoot().GetAllChildrenNames())
    _Check(names[-3:] == ["DragParent", "DragChild", "DragOther"],
           "a bottom-edge drop puts it after: %r" % names)

    handler = container._outlinerReparent
    action = getattr(handler, "orderAction", None)
    _Check(action is not None and action.isChecked(),
           "the primOrder toggle is in the Show menu, on")
    action.setChecked(False)
    _Pump(QtWidgets, 0.4)
    unordered = rowNames("/")
    _Check(unordered.index("DragOther") < unordered.index("DragChild"),
           "off shows the order without primOrder: %r" % unordered)
    action.setChecked(True)
    _Pump(QtWidgets, 0.4)
    shown = rowNames("/")
    _Check(shown.index("DragOther") > shown.index("DragChild"),
           "on again: %r" % shown)
    undo.Undo()
    undo.Undo()
    _Pump(QtWidgets, 0.4)
    names = list(stage.GetPseudoRoot().GetAllChildrenNames())
    _Check(names.index("DragOther") > names.index("DragParent"),
           "undo restores the order: %r" % names)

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
    _TestMotionTrails(appController, api, container, QtCore, QtGui,
                      QtWidgets)
    _TestPlainPrims(appController, api, container, QtWidgets)
    viewSettings.displayGuide = showGuides
    _TestReparent(appController, api, container, QtCore, QtGui, QtWidgets)
    print("RIGEXEC_ONION_SKIN_OK ghosts drawn, follow the frame, panel, "
          "mung, follow gizmo and curve drags; motion trails; plain prims; "
          "hierarchy middle drag, reorder, primOrder toggle, root "
          "drop, selection, undo")
