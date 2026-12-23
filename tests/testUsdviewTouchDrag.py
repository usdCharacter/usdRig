#
# DRAGGING THE SKIN, end to end, in a real usdview.
#
# tests/python/test_touch_drag_model.py has the arithmetic of a drag on made
# up numbers. This has what only the running app can answer, on the biped:
#
#   * a hover or a press lights the region it would take hold of, the region
#     stays lit while it is held, nothing else is ever drawn over the view,
#     and none of it authors anything;
#   * a pull moves the avars the region names, live, with nothing authored,
#     nothing selected and no undo entry until the release;
#   * THE SKIN STAYS UNDER THE POINTER. The pressed face is found again on
#     the deformed mesh and projected, so the prims, the frames, the camera
#     and the solve have to agree, from the front and from an orbited camera;
#   * the release is one key and one undo entry, and undo puts it back;
#   * Escape puts it back with nothing authored;
#   * the default write mode writes the default;
#   * a blend shape avar is driven the same way, and a pull past its range
#     stops at the end of it;
#   * it is what a plain pull does as soon as TouchPose is on: No manip is
#     the mode it comes on in, every time;
#   * a press that goes nowhere still selects the control, with no
#     manipulator on it, and Shift still boxes. A control picked anywhere
#     but on the skin has its manipulator, and a handle of that drawn over
#     the skin keeps its press;
#   * a region that describes no drag picks, boxes and gets its manipulator
#     as it always did, and off the character the press is usdview's;
#   * in Manip a click brings the manipulator up, a plain drag boxes and
#     nothing is pulled, and the panel and its D key go between the two with
#     the selection kept.
#
# Run with bin/test/run_testusdview_touch_drag.sh (or .bat).
# Set TOUCHDRAG_SHOTS to a folder to keep frame grabs.
#
import math
import os
import sys

from pxr import Gf, Sdf, Usd
from pxr.Usdviewq.qt import QtCore, QtGui, QtWidgets

ARM = "L_LoArm_touch"
UPPER = "L_UpArm_touch"
BODY = "M_Body_touch"
# Moves blend shape avars, not a joint.
FACE = "M_Nose_touch"

_PLUGIN = os.environ.get("TOUCHPOSE_PLUGIN_DIR")
if _PLUGIN and _PLUGIN not in sys.path:
    sys.path.insert(0, _PLUGIN)


def _Check(condition, message):
    if not condition:
        raise AssertionError(message)


class _Session(object):
    """The app, its viewport in PHYSICAL pixels, and a mouse to press."""

    def __init__(self, appController):
        self.app = appController
        self.api = appController._usdviewApi
        self.stage = self.api.stage
        self.view = appController._stageView
        self.controller = None
        self.widgets = []
        self.shots = os.environ.get("TOUCHDRAG_SHOTS")

    def Settle(self):
        self.app._processEvents()
        self.view.updateGL()
        QtWidgets.QApplication.processEvents()

    def Shot(self, name):
        if not self.shots:
            return
        self.Settle()
        path = os.path.join(self.shots, name + ".png")
        image = self.view.grabFrameBuffer()
        painter = QtGui.QPainter(image)
        for child in self.Widgets():
            child.render(painter, child.pos(), QtGui.QRegion(),
                         QtWidgets.QWidget.DrawChildren)
        painter.end()
        image.save(path)
        print("TOUCHDRAG_SHOT %s" % path)

    def Widgets(self):
        """Every widget drawn over the view: the axis, the cube, the gizmo."""
        return [child for child in self.view.children()
                if isinstance(child, QtWidgets.QWidget) and child.isVisible()]

    def Added(self):
        """The widgets that were not over the view before TouchPose was."""
        return [w for w in self.Widgets() if w not in self.widgets]

    def Lit(self):
        """The names of the regions wearing the hover highlight."""
        return [region.name
                for model, highlight in zip(self.controller.models,
                                            self.controller._highlights)
                if highlight.enabled
                for region in model.regions if region.index == highlight.key]

    @property
    def ratio(self):
        try:
            return float(self.view.devicePixelRatioF())
        except AttributeError:
            return 1.0

    def Project(self, point):
        viewport = self.view.computeWindowViewport()
        frustum = self.view.resolveCamera()[0].frustum
        ndc = (frustum.ComputeViewMatrix()
               * frustum.ComputeProjectionMatrix()).Transform(
                   Gf.Vec3d(*[float(c) for c in point]))
        return ((ndc[0] * 0.5 + 0.5) * viewport[2] - 0.5,
                (0.5 - ndc[1] * 0.5) * viewport[3] - 0.5)

    def Region(self, name):
        for model in self.controller.models:
            for region in model.regions:
                if region.name == name:
                    return model, region
        raise AssertionError("no region named %s" % name)

    def On(self, name):
        """(model, face, pixel): the face of a region nearest the middle of
        what is visible of it."""
        self.controller.SyncPose()
        model, region = self.Region(name)
        seen = []
        for face in region.faces[::max(1, len(region.faces) // 60)]:
            x, y = self.Project(model.FaceCentroid(int(face)))
            got, hit = self.controller.RegionAt(x, y)
            if got is region and hit == int(face):
                seen.append((int(face), x, y))
        _Check(seen, "%s is visible from this camera" % name)
        cx = sum(s[1] for s in seen) / len(seen)
        cy = sum(s[2] for s in seen) / len(seen)
        face, x, y = min(seen, key=lambda s: math.hypot(s[1] - cx,
                                                        s[2] - cy))
        return model, face, (x, y)

    def Where(self, model, face):
        """The pixel a face of the deformed skin is at now."""
        self.Settle()
        self.controller.SyncPose()
        return self.Project(model.FaceCentroid(face))

    def _Mouse(self, kind, x, y, button, buttons, modifiers):
        local = QtCore.QPointF(x / self.ratio, y / self.ratio)
        event = QtGui.QMouseEvent(
            kind, local,
            QtCore.QPointF(self.view.mapToGlobal(local.toPoint())),
            button, buttons, modifiers or QtCore.Qt.NoModifier)
        QtWidgets.QApplication.sendEvent(self.view, event)

    def Press(self, x, y, modifiers=None):
        """True when the press never reached usdview's own handler."""
        self.view._cameraMode = "none"
        self.view._dragActive = False
        self._Mouse(QtCore.QEvent.MouseButtonPress, x, y,
                    QtCore.Qt.LeftButton, QtCore.Qt.LeftButton, modifiers)
        return self.view._cameraMode == "none"

    def Move(self, x, y, modifiers=None):
        self._Mouse(QtCore.QEvent.MouseMove, x, y, QtCore.Qt.NoButton,
                    QtCore.Qt.LeftButton, modifiers)

    def Pull(self, start, by, steps=6, modifiers=None):
        """A held pull from `start`, in steps, still down at the end."""
        _Check(self.Press(start[0], start[1], modifiers),
               "the press on the skin was taken")
        for i in range(1, steps + 1):
            self.Move(start[0] + by[0] * i / float(steps),
                      start[1] + by[1] * i / float(steps), modifiers)

    def Release(self, x, y):
        self._Mouse(QtCore.QEvent.MouseButtonRelease, x, y,
                    QtCore.Qt.LeftButton, QtCore.Qt.NoButton, None)

    def Hover(self, x, y):
        local = QtCore.QPointF(x / self.ratio, y / self.ratio)
        QtWidgets.QApplication.sendEvent(self.view, QtGui.QHoverEvent(
            QtCore.QEvent.HoverMove, local, local))

    def Selected(self):
        return set(str(p.GetPath())
                   for p in self.app._dataModel.selection.getPrims()
                   if p and p.IsValid() and not p.IsPseudoRoot())

    def Layers(self):
        """Everything authored on the stage, as one comparable tuple."""
        layers = [self.stage.GetSessionLayer(), self.stage.GetRootLayer(),
                  self.stage.GetEditTarget().GetLayer()]
        return tuple(layer.ExportToString() for layer in layers)


def _Keys(attr):
    """Every key of an avar, whichever way it is animated."""
    return (len(attr.GetSpline().GetKnots()) if attr.HasSpline()
            else attr.GetNumTimeSamples())


def _Held(controller):
    """{avar path: value} of the live drag."""
    return dict((str(path), value) for path, value in
                controller.dragger._hold.gesture.Values(
                    *controller.dragger._hold.gesture._moved).items())


def _Follows(session, name, by, tolerance, label):
    """Pull a region and measure how far the skin is from the pointer."""
    model, face, start = session.On(name)
    before = session.Where(model, face)
    session.Pull(start, by)
    after = session.Where(model, face)
    session.Shot("follow_%s" % label)
    _Check(session.Lit() == [name],
           "%s: %s is lit while it is held: %s" % (label, name, session.Lit()))
    _Check(not session.Added(), "%s: and nothing is drawn over the view: %s"
           % (label, session.Added()))
    miss = math.hypot(after[0] - before[0] - by[0],
                      after[1] - before[1] - by[1])
    asked = math.hypot(*by)
    print("TouchDrag: %s, %s pulled (%+.0f, %+.0f) px: its skin moved "
          "(%+.1f, %+.1f), %.1f px off"
          % (label, name, by[0], by[1], after[0] - before[0],
             after[1] - before[1], miss))
    _Check(miss <= tolerance * asked,
           "%s: the skin of %s stays with the pointer: %.1f px off a %.0f px "
           "pull" % (label, name, miss, asked))
    return model, face, start


def testUsdviewInputFunction(appController):
    import gizmoUI
    import touchPoseUI

    session = _Session(appController)
    appController._dataModel.viewSettings.showHUD = False
    appController._processEvents()
    view = session.view
    stage = session.stage
    selection = appController._dataModel.selection

    session.widgets = session.Widgets()
    registry = appController._plugRegistry
    registry.getCommandPlugin("TouchPoseContainer.touchPose").run()
    appController._processEvents()
    panel = touchPoseUI.TouchPosePanel.GetInstance(session.api)
    session.controller = controller = panel.controller
    gizmo = gizmoUI.GetController(session.api)
    undo = controller._UndoStack()
    _Check(gizmo is not None and undo is gizmo.UndoStack()
           if hasattr(gizmo, "UndoStack") else True,
           "drags share the gizmo's undo stack")

    # --- 1. TouchPose is on, and that is all there is to switch on --------
    controller.SetActive(False)
    panel.SyncToggles()
    panel._toggle.setChecked(True)
    appController._processEvents()
    _Check(controller.active, "the one box turns TouchPose on")
    _Check(not controller.manip and panel._noManip.isChecked()
           and not panel._manip.isChecked(),
           "and it comes on in No manip")
    status = panel._status.text()
    _Check("can be dragged" in status and "cannot run" not in status,
           "every drag of the biped can run: %s" % status)
    print("TouchDrag: %s" % status)
    selection.clearPrims()
    appController._processEvents()

    # --- 2. the highlight, and nothing else -------------------------------
    model, face, spot = session.On(ARM)
    authored = session.Layers()
    session.Hover(*spot)
    session.Settle()
    _Check(session.Lit() == [ARM],
           "a hover lights the arm: %s" % session.Lit())
    _Check(not session.Added(),
           "and draws nothing over the view: %s" % session.Added())
    _Check(session.Layers() == authored, "and authors nothing")
    session.Shot("hover")
    controller._lastHover = 0
    session.Hover(2, 2)
    _Check(session.Lit() == [], "off the character nothing is lit")
    # A finger has no hover: the press itself lights the region. A hover
    # that was held back until after the press does not put it out.
    session.Press(*spot)
    _Check(session.Lit() == [ARM], "a press lights what it takes hold of")
    controller.Hover(2, 2)
    _Check(session.Lit() == [ARM], "a late hover leaves it lit")
    session.Release(*spot)
    _Check(session.Layers() == authored, "a press and release is no edit")
    _model, region = session.Region(ARM)
    _Check(session.Selected() == set([region.control]),
           "it is a click, and selects the control: %s" % session.Selected())
    selection.clearPrims()
    appController._processEvents()

    # --- 3. a pull poses live, and one release is one edit ---------------
    camera = appController._dataModel.viewSettings.freeCamera
    home = (camera.rotTheta, camera.rotPhi, camera.dist,
            Gf.Vec3d(camera.center))
    camera.center = Gf.Vec3d(*[float(c) for c in model.FaceCentroid(face)])
    camera.dist = home[2] * 0.35
    session.Settle()
    edits = undo.LastEdit()
    model, face, start = _Follows(session, ARM, (0, -60), 0.3, "bend")
    values = _Held(controller)
    moved = sorted(path for path, value in values.items()
                   if abs(value - float(stage.GetAttributeAtPath(path)
                                        .Get(session.api.frame) or 0)) > 1e-3)
    _Check(any("L_LoArm" in path for path in moved),
           "the pull moves the arm's avars: %s" % moved)
    _Check(session.Layers() == authored,
           "nothing is authored while the pointer is down")
    _Check(undo.LastEdit() is edits, "and there is nothing to undo yet")
    _Check(session.Selected() == set(), "and nothing is selected")
    _Check(not session.controller.suspended,
           "TouchPose does not stand down for its own drag")
    session.Release(start[0], start[1] - 60)
    session.Settle()
    frame = session.api.frame
    for path in moved:
        attr = stage.GetAttributeAtPath(path)
        _Check(_Keys(attr) == 1 or frame.IsDefault(),
               "%s has the one key" % path)
        _Check(abs(attr.Get(frame) - values[path]) < 1e-4,
               "%s kept the value it was dragged to" % path)
    _Check(undo.LastEdit() is not edits
           and undo.LastEdit().label.startswith("Touch drag"),
           "the release is one undo entry")
    _Check(session.Selected() == set(), "and still nothing is selected")
    undo.Undo()
    session.Settle()
    _Check(session.Layers() == authored, "one undo takes the drag back")

    # --- 4. Escape -------------------------------------------------------
    before = session.Where(model, face)
    session.Pull(start, (0, -60))
    session.Settle()
    escape = QtGui.QKeyEvent(QtCore.QEvent.KeyPress, QtCore.Qt.Key_Escape,
                             QtCore.Qt.NoModifier)
    QtWidgets.QApplication.sendEvent(view, escape)
    session.Settle()
    _Check(not controller.dragger.pressed, "Escape ends the drag")
    _Check(session.Layers() == authored, "and authors nothing")
    after = session.Where(model, face)
    _Check(math.hypot(after[0] - before[0], after[1] - before[1]) < 1.0,
           "and the arm is back: %s to %s" % (before, after))
    session.Move(start[0], start[1] - 80)
    session.Release(start[0], start[1] - 80)
    _Check(session.Layers() == authored and session.Selected() == set(),
           "the rest of a cancelled press does nothing")

    # --- 5. moving in the plane of the screen, from three cameras ----------
    def _Orbit(theta, phi):
        camera = appController._dataModel.viewSettings.freeCamera
        camera.rotTheta, camera.rotPhi = theta, phi
        session.Settle()

    camera.dist, camera.center = home[2], home[3]
    for label, orbit in (("front", (0.0, 0.0)), ("quarter", (40.0, 15.0)),
                         ("behind", (165.0, 5.0))):
        _Orbit(home[0] + orbit[0], home[1] + orbit[1])
        _Follows(session, BODY, (45, 25), 0.12, "body_" + label)
        controller.dragger.Cancel()
        session.Settle()
    _Orbit(*home[:2])
    _Check(session.Layers() == authored, "and all of it was only a preview")

    # --- 6. the default write mode ---------------------------------------
    if gizmo is not None:
        import gizmoTargets
        mode = gizmo.WriteMode()
        gizmo.SetWriteMode(gizmoTargets.WRITE_DEFAULT)
        model, face, spot = session.On(ARM)
        session.Pull(spot, (0, -40))
        held = _Held(controller)
        session.Release(spot[0], spot[1] - 40)
        session.Settle()
        path = max(held, key=lambda p: abs(held[p]))
        attr = stage.GetAttributeAtPath(path)
        _Check(_Keys(attr) == 0
               and abs(attr.Get() - held[path]) < 1e-4,
               "Write: Default writes the default and no key")
        undo.Undo()
        gizmo.SetWriteMode(mode)
        session.Settle()
        _Check(session.Layers() == authored, "and undoes")

    # --- 7. the face: blend shape avars, to the end of their range -------
    model, face, spot = session.On(FACE)
    before = session.Where(model, face)
    session.Pull(spot, (0, -400), steps=12)
    values = _Held(controller)
    after = session.Where(model, face)
    session.Shot("nose")
    drives = dict((str(d.path), d)
                  for d in controller.dragger._hold.gesture.drives)
    _Check(any(abs(v) > 1e-3 for v in values.values()),
           "the nose moves an avar: %s" % values)
    for path, value in values.items():
        span = drives[path].span
        _Check(span is None or min(span) - 1e-6 <= value
               <= max(span) + 1e-6, "%s stays in its range" % path)
    _Check(after[1] < before[1] - 0.5,
           "and the skin goes up with the pull: %.1f to %.1f px"
           % (before[1], after[1]))
    controller.dragger.Cancel()
    session.Settle()

    def _Unswitch():
        """A box that catches a control of a limb's other mode switches the
        limb, as any pick does. Take that back; it may be the only edit.
        The layers as they are then: an undo leaves the empty prims."""
        while undo.LastEdit() is not edits:
            label = undo.LastEdit().label
            _Check(label.startswith("Switch"), "picking is no edit: %s" % label)
            undo.Undo()
        session.Settle()
        return session.Layers()

    def _Handles():
        """The names of the manipulator's handles on screen."""
        return [handle.name for handle in gizmo.Handles() or ()]

    def _Select(*paths):
        """What the outliner or the Control Picker does."""
        with selection.batchPrimChanges:
            selection.clearPrims()
            for path in paths:
                selection.addPrim(stage.GetPrimAtPath(Sdf.Path(path)))
        appController._processEvents()

    # --- 8. the clicks and boxes around it --------------------------------
    edits = undo.LastEdit()
    model, region = session.Region(ARM)
    _model, face, spot = session.On(ARM)
    _model, other = session.Region(UPPER)
    _model, _face, upper = session.On(UPPER)
    selection.setPrim(stage.GetPrimAtPath(Sdf.Path(other.control)))
    appController._processEvents()
    session.Pull(spot, (0, -40))
    _Check(controller.dragger.live, "a pull poses with a control selected")
    controller.dragger.Cancel()
    session.Release(spot[0], spot[1] - 40)
    appController._processEvents()
    _Check(session.Selected() == set([other.control]),
           "and leaves it selected: %s" % session.Selected())
    selection.clearPrims()
    gizmo.SetVisible(True)
    gizmo.SetTool(gizmoUI.TOOL_ROTATE)
    appController._processEvents()
    session.Press(*spot)
    session.Release(*spot)
    appController._processEvents()
    _Check(session.Selected() == set([region.control]),
           "a click replaces the selection: %s" % session.Selected())
    _Check(session.Layers() == authored, "and neither is an edit")
    _Check(not _Handles(), "and a click on skin that can be pulled brings up "
           "no manipulator: %s" % _Handles())
    _Check(gizmo.HasTarget() and gizmo.IsVisible(),
           "though the control is there for the Avar Editor and the tools "
           "are not hidden")
    session.Shot("no_manip_click")
    channels = gizmo.Channels()
    QtWidgets.QApplication.sendEvent(view, QtGui.QKeyEvent(
        QtCore.QEvent.KeyPress, QtCore.Qt.Key_D, QtCore.Qt.NoModifier, "d"))
    QtWidgets.QApplication.sendEvent(view, QtGui.QKeyEvent(
        QtCore.QEvent.KeyRelease, QtCore.Qt.Key_D, QtCore.Qt.NoModifier, "d"))
    _Check(gizmo.Channels() == channels,
           "and D over the view does not edit a pivot nobody can see")
    _Select(region.control)
    _Check(not _Handles(), "nor does selecting the same one again")
    _Select(other.control)
    _Check(_Handles(), "a control picked elsewhere has its manipulator")
    controller.Click(*upper)    # its manipulator may cover the pixel
    appController._processEvents()
    _Check(session.Selected() == set([other.control]) and not _Handles(),
           "until its skin is what picks it")
    session.Press(*spot)
    session.Release(*spot)
    appController._processEvents()
    shift = QtCore.Qt.ShiftModifier
    session.Press(upper[0], upper[1], shift)
    _Check(not controller.dragger.pressed, "Shift keeps the press for picking")
    session._Mouse(QtCore.QEvent.MouseButtonRelease, upper[0], upper[1],
                   QtCore.Qt.LeftButton, QtCore.Qt.NoButton, shift)
    appController._processEvents()
    _Check(session.Selected() == set([region.control, other.control]),
           "Shift and a click add: %s" % session.Selected())
    _Check(not _Handles(), "and two that can be pulled have no manipulator")
    selection.clearPrims()
    appController._processEvents()
    by = (upper[0] - spot[0], upper[1] - spot[1])
    session.Pull(spot, by, modifiers=shift)
    session._Mouse(QtCore.QEvent.MouseButtonRelease, upper[0], upper[1],
                   QtCore.Qt.LeftButton, QtCore.Qt.NoButton, shift)
    appController._processEvents()
    _Check(set([region.control, other.control]) <= session.Selected(),
           "Shift and a drag box-select from skin that can be pulled: %d"
           % len(session.Selected()))
    authored = _Unswitch()

    # Two quick pulls: the second press arrives as a double click.
    selection.clearPrims()
    appController._processEvents()
    session._Mouse(QtCore.QEvent.MouseButtonDblClick, spot[0], spot[1],
                   QtCore.Qt.LeftButton, QtCore.Qt.LeftButton, None)
    session.Move(spot[0], spot[1] - 40)
    _Check(controller.dragger.live, "a quick second pull poses as well")
    controller.dragger.Cancel()
    session.Release(spot[0], spot[1] - 40)

    # --- 9. a region that describes no drag -------------------------------
    describes = controller.dragger._DragsOf
    controller.dragger._DragsOf = lambda _model, _region: []
    controller.dragger.LeaveSkin()
    session.Press(*spot)
    _Check(not controller.dragger.pressed,
           "nothing takes hold of skin that describes no drag")
    session.Release(*spot)
    appController._processEvents()
    _Check(session.Selected() == set([region.control]),
           "a click selects its control: %s" % session.Selected())
    _Check(_Handles(), "and its manipulator is the way to pose it")
    _Select()
    session.Pull(spot, by)
    session.Release(*upper)
    appController._processEvents()
    _Check(set([region.control, other.control]) <= session.Selected(),
           "and a plain drag box-selects: %d" % len(session.Selected()))
    authored = _Unswitch()
    controller.dragger._DragsOf = describes
    controller.dragger.LeaveSkin()

    # --- 10. Manip, and the way there and back ----------------------------
    _Select()
    session.Press(*spot)
    session.Release(*spot)
    appController._processEvents()
    _Check(not _Handles(), "No manip: no manipulator to begin with")
    keys = dict((action.shortcut().toString(), action)
                for action in panel._actions)
    keys["D"].trigger()
    appController._processEvents()
    _Check(controller.manip and panel._manip.isChecked()
           and not panel._noManip.isChecked(), "D on the panel is Manip")
    _Check(session.Selected() == set([region.control]) and _Handles(),
           "and the manipulator comes up on what is selected")
    session.Shot("manip")
    _Select()
    # Off the manipulator, which is gone with the selection.
    session.Hover(*spot)
    controller._FlushHover()
    _Check(session.Lit() == [ARM], "the skin lights: %s" % session.Lit())
    session.Press(*spot)
    _Check(not controller.dragger.pressed, "nothing takes hold of it")
    session.Release(*spot)
    appController._processEvents()
    _Check(session.Selected() == set([region.control]) and _Handles(),
           "a click selects, and brings the manipulator up: %s"
           % session.Selected())
    _Select()
    session.Pull(spot, by)
    _Check(not controller.dragger.live, "a plain drag pulls nothing")
    session.Release(*upper)
    appController._processEvents()
    _Check(set([region.control, other.control]) <= session.Selected(),
           "it box-selects: %d" % len(session.Selected()))
    authored = _Unswitch()
    _Select()
    session.Press(*spot)
    session.Release(*spot)
    appController._processEvents()
    panel._noManip.setChecked(True)
    appController._processEvents()
    _Check(not controller.manip and session.Selected() == set(
           [region.control]) and not _Handles(),
           "No manip on the panel takes the manipulator off again")
    session.Pull(spot, (0, -40))
    _Check(controller.dragger.live, "and the skin can be pulled")
    controller.SetManip(True)
    _Check(not controller.dragger.live and panel._manip.isChecked(),
           "changing the mode in a pull lets go of it")
    session.Move(spot[0], spot[1] - 60)
    session.Release(spot[0], spot[1] - 60)
    session.Settle()
    _Check(session.Layers() == authored, "with nothing authored")
    controller.SetActive(False)
    _Check(not panel._manip.isEnabled(),
           "there is no mode to choose while TouchPose is off")
    _Check(controller.SetActive(True) and not controller.manip
           and panel._noManip.isChecked() and panel._manip.isEnabled(),
           "and it comes back on in No manip")
    _Check(_Handles(), "with what was selected left as it was")

    # --- 11. what is drawn over the skin comes first ----------------------
    if gizmo is not None:
        gizmo.SetVisible(True)
        gizmo.SetTool(gizmoUI.TOOL_TRANSLATE)
        selection.setPrim(stage.GetPrimAtPath(Sdf.Path(region.control)))
        appController._processEvents()
        gizmo.RefreshTarget()
        appController._processEvents()
        chosen = session.Selected()
        under = None
        for handle in (h for h in (gizmo.Handles() or ()) if h.grabbable):
            for at in [handle.center] + list(getattr(handle, "points", ())):
                x, y = float(at[0]), float(at[1])
                if (touchPoseUI.GizmoOwns(x, y, session.ratio, session.api)
                        and controller.dragger.Answers(x, y)):
                    under = (x, y)
                    break
            if under:
                break
        _Check(under is not None, "a gizmo handle is drawn over the skin")
        session.Press(*under)
        _Check(not controller.dragger.pressed and gizmo.IsDragging(),
               "a gizmo handle keeps its press over skin that can be pulled")
        session.Release(*under)
        _Check(session.Selected() == chosen,
               "and the selection is as it was")
        gizmo.SetTool(gizmoUI.TOOL_SELECT)
    selection.clearPrims()
    appController._processEvents()
    _Check(not session.Press(3, 3), "off the character usdview has the press")
    session.Release(3, 3)
    _Check(session.Layers() == authored, "with nothing left authored")
    controller.SetActive(False)
    print("RIGEXEC_TOUCHDRAG_OK")
