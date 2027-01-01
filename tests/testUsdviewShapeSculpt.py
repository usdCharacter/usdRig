#!/usr/bin/env python
"""testusdview: the Shape Editor's Shapes tab and its brush, live.

shapeSculptModel is pinned headlessly by
tests/python/test_shape_sculpt_model.py; this proves the Qt half in a real
usdview -- the listing, the buttons, a refusal in the engine's words, and
strokes painted by real mouse events in the viewport, on a sample and on a
joint, each one step of the undo the viewport's Ctrl+Z walks -- and that a
saved stroke replays from its file.

Edits go to the session layer, so the stage's own files are not touched.

Set RIGEXEC_SHAPE_SHOT_DIR=/dir to save window and panel grabs.
RIGEXEC_SHAPE_SHAPE, _CONTROL, _CHANNEL, _DEGREES and _JOINT name, for another
stage, a shape with a pose, a control to turn to a pose that is not there yet
and by how much, and a joint that holds what the shape moves.

Usage (see bin/test/run_testusdview_shapes.*):
    testusdview --testScript tests/testUsdviewShapeSculpt.py \
        examples/posed_shapes/PosedShapes.usda
"""
import os
import sys
import tempfile
import time

from pxr import Gf, Usd

_FAILURES = []

CONTROL = os.environ.get("RIGEXEC_SHAPE_CONTROL",
                         "/ArmAsset/Rig/Controls/Elbow")
CHANNEL = os.environ.get("RIGEXEC_SHAPE_CHANNEL", "avars:rz")
DEGREES = float(os.environ.get("RIGEXEC_SHAPE_DEGREES", "45"))
SHAPE = os.environ.get("RIGEXEC_SHAPE_SHAPE", "ElbowBend")
JOINT = os.environ.get("RIGEXEC_SHAPE_JOINT", "Fore")


def _Check(condition, message):
    if not condition:
        _FAILURES.append(message)
        print("FAIL: %s" % message)
    else:
        print("ok: %s" % message)


def _Shot(app, panel, name):
    folder = os.environ.get("RIGEXEC_SHAPE_SHOT_DIR")
    if not folder:
        return
    for _ in range(5):
        app._processEvents()
    app._mainWindow.grab().save(os.path.join(folder, name + "_window.png"))
    panel.grab().save(os.path.join(folder, name + "_panel.png"))


def _LookAt(api, tab, points, weights):
    """Turns the camera to a point the joint holds about three quarters of,
    on a side that faces it, and returns the point."""
    import numpy as np
    camera = api.dataModel.viewSettings.freeCamera
    camera.dist = 20.0 * tab.radius.value()
    surface = tab.rigged.Surface(points)
    for turn in (0, 45, -45, 90, -90, 180):
        camera.rotTheta = turn
        for index in np.argsort(abs(weights - 0.75))[:200]:
            camera.center = Gf.Vec3d(*map(float, points[index]))
            now, _, world = tab.brush._Camera()
            eye = np.array(world.GetInverse().Transform(now.frustum.position),
                           np.float32)
            hit = surface.raycast(eye, points[index] - eye)
            if hit is not None and np.linalg.norm(
                    np.subtract(hit["position"], points[index])) < \
                    0.1 * tab.radius.value() and \
                    np.dot(hit["normal"], (eye - points[index]) /
                           np.linalg.norm(eye - points[index])) > 0.7:
                return int(index)
    raise RuntimeError("the camera sees nothing of the joint")


def testUsdviewInputFunction(app):
    app._processEvents()
    api = app._usdviewApi
    stage = api.stage
    session = stage.GetSessionLayer()
    stage.SetEditTarget(Usd.EditTarget(session))

    import numpy as np
    import shapeEditorUI
    import shapeSculptModel
    from shapeEditorUI import QtCore, QtGui, QtWidgets

    panel = shapeEditorUI.ShapeEditorPanel.GetInstance(api)
    panel.show()
    tab = panel.shapes
    _Check(tab.rigged is None, "nothing is evaluated before the tab is shown")
    panel._tabs.setCurrentWidget(tab)
    app._processEvents()
    _Check(tab.rigged is not None and tab.tree.topLevelItemCount() > 0,
           "the tab lists the shapes of %s" %
           (tab.rigged and tab.rigged.mesh))

    def Row(name):
        return next((tab.tree.topLevelItem(i) for i in
                     range(tab.tree.topLevelItemCount())
                     if tab.tree.topLevelItem(i).text(0) == name), None)

    def Pick(name):
        tab.tree.clearSelection()
        Row(name).setSelected(True)

    # --- 1. go to a pose, and what fires there ----------------------------
    before = session.ExportToString()
    Pick(SHAPE)
    began = time.perf_counter()
    tab.goButton.click()
    print("go to pose: %.0f ms" % ((time.perf_counter() - began) * 1e3))
    app._processEvents()
    _Check(Row(SHAPE).text(1).startswith(("1.0", "0.9")),
           "Go to pose fires %s: %s" % (SHAPE, tab.status.text()))
    api.dataModel.selection.setPrimPath(tab.rigged.mesh)
    app._processEvents()
    api.dataModel.selection.clearPrims()
    app._processEvents()

    # --- 2. a stroke with the mouse ----------------------------------------
    view = app._stageView
    app._processEvents()

    def Aim(index):
        """The view position of one deformed point."""
        camera, viewport, world = tab.brush._Camera()
        import gizmoScreen
        at = world.Transform(Gf.Vec3d(*map(float, points[index])))
        x, y = gizmoScreen.ProjectPoint(
            gizmoScreen.ViewProjection(camera), viewport, at)
        ratio = view.devicePixelRatioF()
        return QtCore.QPointF(x / ratio, y / ratio)

    def Send(kind, position, button, buttons,
             modifiers=QtCore.Qt.NoModifier):
        event = QtGui.QMouseEvent(
            kind, position, QtCore.QPointF(view.mapToGlobal(
                position.toPoint())), button, buttons, modifiers)
        QtWidgets.QApplication.sendEvent(view, event)

    def Drag(start, travel, steps=12, release=True):
        left, none = QtCore.Qt.LeftButton, QtCore.Qt.NoButton
        Send(QtCore.QEvent.MouseButtonPress, start, left, left)
        slowest = 0.0
        for i in range(1, steps + 1):
            began = time.perf_counter()
            Send(QtCore.QEvent.MouseMove, start + travel * (i / steps), none,
                 left)
            app._processEvents()
            slowest = max(slowest, time.perf_counter() - began)
        if release:
            began = time.perf_counter()
            Send(QtCore.QEvent.MouseButtonRelease, start + travel, left, none)
            app._processEvents()
            print("slowest step %.0f ms, release %.0f ms" % (
                slowest * 1e3, (time.perf_counter() - began) * 1e3))

    tab.paint.setChecked(True)
    app._processEvents()
    _Check(tab.brush.overlay is not None and tab.brush.overlay.isVisible(),
           "Paint puts the brush over the viewport")
    points = tab.rigged.Points(tab.Time())
    joint = next(j for j in tab.rigged.Joints() if j.name == JOINT)
    tab.radius.setValue(tab.radius.value() * 0.6)
    chosen = _LookAt(api, tab, points,
                     shapeSculptModel.JointWeights(tab.rigged, joint))
    app._processEvents()
    start = Aim(chosen)
    across = QtCore.QPointF(40, 0)
    Pick(SHAPE)
    tab.kind.setCurrentText("draw")
    tab.strength.setValue(1.0)
    posed = session.ExportToString()
    Drag(start, across)
    after = tab.rigged.Points(tab.Time())
    moved = np.linalg.norm(after - points, axis=1)
    _Check(tab._record is not None and moved.max() > 0.05 * tab.radius.value(),
           "a drag sculpts the posed mesh, %.3g at most, %d points: %s"
           % (moved.max(), (moved > 1e-6).sum(), tab.status.text()))
    _Check(session.ExportToString() != posed, "into the edit target")
    _Shot(app, panel, "sculpt")
    drawn = session.ExportToString()
    import gizmoUI
    _Check(gizmoUI.GetController(api).undoStack is tab.undo,
           "the viewport's undo stack is the brush's")
    tab.undoButton.click()
    app._processEvents()
    _Check(session.ExportToString() == posed, "one undo takes it all back")

    # Two shapes at once, and Clear on both.
    other = next(name for name in (
        tab.tree.topLevelItem(i).text(0) for i in
        range(tab.tree.topLevelItemCount())) if name != SHAPE)

    def Offsets(name):
        from rigexec import shapes
        shape = next(s for s in tab.rigged.Shapes(tab.Time())
                     if s.name == name)
        dense = np.zeros_like(points)
        indices, offsets = shapes.read_deltas(stage,
                                              shape.samples[-1]["path"])
        dense[indices] = offsets
        return dense
    first = [Offsets(name) for name in (SHAPE, other)]
    Pick(SHAPE)
    Row(other).setSelected(True)
    Drag(start, across)
    given = [Offsets(name) - then for name, then in zip((SHAPE, other), first)]
    _Check(np.abs(given[0]).max() > 0.01 * tab.radius.value() and
           np.abs(given[0] - given[1]).max() <
           1e-4 * tab.radius.value(),
           "a drag on two shapes gives both the same: %s" % tab.status.text())
    _Shot(app, panel, "several")
    tab.undoButton.click()
    app._processEvents()
    _Check(session.ExportToString() == posed, "as one undo step")
    Row(SHAPE).setSelected(True)
    Row(other).setSelected(True)
    tab.clearButton.click()
    app._processEvents()
    _Check(not Offsets(SHAPE).any() and not Offsets(other).any() and
           "cleared 2 samples" in tab.status.text(),
           "Clear empties both: %s" % tab.status.text())
    if session.ExportToString() != posed:
        tab.undoButton.click()
        app._processEvents()
    _Check(session.ExportToString() == posed, "as one undo step")
    Pick(SHAPE)

    # Esc half way, and a press beside the mesh.
    Drag(start, across, release=False)
    _Check(tab.brush.stroke is not None and
           session.ExportToString() != posed, "a stroke shows as it goes")
    QtWidgets.QApplication.sendEvent(view, QtGui.QKeyEvent(
        QtCore.QEvent.KeyPress, QtCore.Qt.Key_Escape, QtCore.Qt.NoModifier))
    _Check(tab.brush.stroke is None and session.ExportToString() == posed,
           "and Esc drops it")
    Send(QtCore.QEvent.MouseButtonRelease, start, QtCore.Qt.LeftButton,
         QtCore.Qt.NoButton)
    Drag(start, across, release=False)
    tab.undo.Undo()
    _Check(tab.brush.stroke is None and session.ExportToString() == posed,
           "undo with the button held takes back that stroke only")
    Send(QtCore.QEvent.MouseButtonRelease, start, QtCore.Qt.LeftButton,
         QtCore.Qt.NoButton)
    Drag(QtCore.QPointF(3, 3), QtCore.QPointF(5, 5))
    _Check(tab.brush.stroke is None and session.ExportToString() == posed,
           "a press beside the mesh is not the brush's")

    # --- 3. the record -----------------------------------------------------
    with tempfile.TemporaryDirectory() as folder:
        path = os.path.join(folder, "stroke.json")
        tab.SaveRecord(path)
        done = tab.ReplayRecord(path)
        app._processEvents()
        _Check(done["same_start"] and done["same_result"] and
               session.ExportToString() == drawn,
               "the saved stroke replays to the same layer: %s"
               % tab.status.text())
        folder = os.environ.get("RIGEXEC_SHAPE_SHOT_DIR")
        if folder:
            tab.SaveRecord(os.path.join(folder, "stroke.json"))
        tab.undoButton.click()
        app._processEvents()
        _Check(session.ExportToString() == posed, "as one undo step")

    # --- 4. a joint's weights ----------------------------------------------
    tab.target.setCurrentText("joint weights")
    index = next((i for i in range(tab.joint.count())
                  if tab.joint.itemText(i).split(" ")[0] == JOINT), -1)
    tab.joint.setCurrentIndex(index)
    app._processEvents()
    _Check(index >= 0 and tab.brush.Dots(), "the joint's weights are drawn")
    tab.kind.setCurrentText("replace")
    tab.value.setValue(0.0)
    held = shapeSculptModel.JointWeights(tab.rigged, tab.Joint())
    Drag(start, across)
    now = shapeSculptModel.JointWeights(tab.rigged, tab.Joint())
    _Check((now < held - 0.05).any() and (now - held).max() < 1e-3,
           "a drag paints them, by %.3g to %.3g: %s" % (
               (now - held).min(), (now - held).max(), tab.status.text()))
    _Shot(app, panel, "weights")
    tab.undoButton.click()
    app._processEvents()
    _Check(session.ExportToString() == posed, "one undo takes it all back")
    tab.paint.setChecked(False)
    _Check(tab.brush.view is None, "Paint lets go of the viewport")

    # --- 5. a new shape here, and a refusal --------------------------------
    control = stage.GetPrimAtPath(CONTROL)
    api.dataModel.selection.setPrim(control)
    control.GetAttribute(CHANNEL).Set(DEGREES)
    app._processEvents()
    here = session.ExportToString()
    tab.name.setText("MadeHere")
    began = time.perf_counter()
    tab.newButton.click()
    took = time.perf_counter() - began
    _Check(took < 30.0, "a new shape compiles the rig a few times and not "
           "once a change: %.1f s" % took)
    app._processEvents()
    row = Row("MadeHere")
    _Check(row is not None and float(row.text(1)) > 0.99,
           "New shape here fires where it was made: %s" % tab.status.text())
    _Shot(app, panel, "newshape")
    made = session.ExportToString()
    tab.newButton.click()
    app._processEvents()
    _Check(session.ExportToString() == made and
           "MadeHere" in tab.status.text(),
           "a second one there is refused in the engine's words: %s"
           % tab.status.text())
    _Shot(app, panel, "refusal")
    tab.undoButton.click()
    app._processEvents()
    _Check(session.ExportToString() == here and Row("MadeHere") is None,
           "undo removes the shape and its pose")

    # --- 6. in-between, mirror and combine ---------------------------------
    second = next(name for name in (
        tab.tree.topLevelItem(i).text(0) for i in
        range(tab.tree.topLevelItemCount())) if name != SHAPE)
    for button, picks in ((tab.betweenButton, (SHAPE,)),
                          (tab.mirrorButton, (SHAPE,)),
                          (tab.combineButton, (SHAPE, second))):
        Pick(SHAPE)
        for name in picks:
            Row(name).setSelected(True)
        tab.how.setCurrentIndex(1)
        button.click()
        app._processEvents()
        changed = session.ExportToString() != here
        # The example's shapes are empty: there is nothing to swap.
        _Check(changed or (button is tab.mirrorButton and
                           "moves 0 points" in tab.status.text()),
               "%s: %s" % (button.text(), tab.status.text()))
        if changed:
            tab.undoButton.click()
            app._processEvents()
        _Check(session.ExportToString() == here, "and one undo step")
    tab.tree.clearSelection()
    tab.betweenButton.click()
    _Check("pick a shape" in tab.status.text(), "nothing picked is said")

    while tab.undo.Undo():
        pass
    _Check(tab.undo.CanRedo(), "everything went over the one stack")
    panel.close()
    app._processEvents()
    if _FAILURES:
        print("%d FAILURE(S)" % len(_FAILURES))
        sys.exit(1)
    print("RIGEXEC_USDVIEW_SHAPE_SCULPT_OK")
    app._mainWindow.close()
