"""Dragging the skin: press on the character, pull, and it follows.

Press on a region that has RigExecTouchDrag prims under it, pull, and the
avars those prims name follow. No control is selected and no gizmo is drawn.
It is what a plain pull does in TouchPose's No manip mode, which is the one
TouchPose comes on in. In Manip nothing here takes a press. A press that never
travels is still a click, and TouchPose answers it as it always has.
`touchDragModel` holds what a drag means and the arithmetic; this file is the
mouse, the live preview and the one edit at the end.

NOTHING IS DRAWN OVER THE VIEW. The region a press would take hold of, or is
holding, wears TouchPose's own highlight on the skin, and that is all.

IT WRITES THE WAY THE GIZMO WRITES. A sample is collected in a
gizmoTargets.Writer and handed to Hydra through gizmoPreview, so nothing is
authored while the pointer is down. The release authors every value in one
change block, in the write mode the gizmo toolbar is in (a key at the current
frame, or the default), as one entry on the shared undo stack. Escape drops
the values and puts the authored pose back.

THE PRESSED REGION KEEPS THE DRAG until the release, wherever the pointer
goes: a pull that runs off the arm and over the chest is still the arm's.
"""
from pxr import Gf, Sdf, Tf, Usd, UsdGeom
from pxr.Usdviewq.qt import QtCore, QtGui, QtWidgets

import touchDragModel


# Pointer travel, in logical pixels, before a press is a drag. A fingertip
# rolls further than a mouse while it is only pressing.
SLOP = 3.0
FINGER_SLOP = 10.0


class _EscapeFilter(QtCore.QObject):
    """Escape, wherever the focus is, for as long as a press is held."""

    def __init__(self, cancel, parent=None):
        super(_EscapeFilter, self).__init__(parent)
        self._cancel = cancel
        self._on = False

    def Listen(self, on):
        app = QtWidgets.QApplication.instance()
        if app is None or on == self._on:
            return
        self._on = on
        if on:
            app.installEventFilter(self)
        else:
            app.removeEventFilter(self)

    def eventFilter(self, obj, event):
        if (event.type() in (QtCore.QEvent.KeyPress,
                             QtCore.QEvent.ShortcutOverride)
                and event.key() == QtCore.Qt.Key_Escape):
            event.accept()
            if event.type() == QtCore.QEvent.KeyPress:
                self._cancel()
            return True
        return False


class _Hold(object):
    """One press: where, on what, and the gesture it may become."""

    def __init__(self, model, region, x, y, drags):
        self.model = model
        self.region = region
        self.x = x
        self.y = y
        self.drags = drags
        self.gesture = None
        self.moved = False          # past the slop: a pull, not a click
        self.stage = None
        self.writer = None
        self.recorder = None
        self.fine = False


class TouchDragger(object):
    """The pulls of one TouchPose controller."""

    def __init__(self, controller):
        self._controller = controller
        self._hold = None
        self._live = False
        self._swallow = False       # the release belongs to our own press
        self._keys = _EscapeFilter(self.Cancel, controller)
        self._solverPosed = None
        # What the last hover read: the drags of one region. A press always
        # reads afresh.
        self._read = (None, [])

    # -- state -----------------------------------------------------------

    @property
    def pressed(self):
        return self._hold is not None

    @property
    def live(self):
        """True from the first moved avar until the edit is authored."""
        return self._live

    @property
    def busy(self):
        """The mouse belongs to a press of ours until it is released."""
        return self._hold is not None or self._swallow

    @property
    def held(self):
        """(model, region) under a press, for the highlight."""
        hold = self._hold
        return (None, None) if hold is None else (hold.model, hold.region)

    def Reset(self):
        """TouchPose is off, or the brush has the mouse: let go of all."""
        self.Cancel()
        self._swallow = False
        self._Forget()

    def _Forget(self):
        self._read = (None, [])
        self._solverPosed = None

    def Summary(self):
        """What the panel says of the drags when TouchPose is switched on,
        or "" for a character that describes none."""
        able, broken = 0, []
        for model in self._controller.models:
            for region in model.regions:
                drags = self._DragsOf(model, region)
                broken.extend(touchDragModel.Report(drags))
                able += any(d.answers_drag for d in drags)
        if broken:
            for line in broken:
                Tf.Warn("touchPose: %s" % line)
        said = []
        if able:
            said.append("%d region%s can be dragged"
                        % (able, "" if able == 1 else "s"))
        if broken:
            said.append("%d drag%s cannot run, see the terminal"
                        % (len(broken), "" if len(broken) == 1 else "s"))
        return "; ".join(said)

    # -- reading ---------------------------------------------------------

    def _Stage(self):
        return self._controller._Stage()

    def _DragsOf(self, model, region):
        stage = self._Stage()
        if stage is None or model is None or region is None \
                or not model.scope_path:
            return []
        prim = stage.GetPrimAtPath(
            Sdf.Path(model.scope_path).AppendChild(region.name))
        return touchDragModel.ReadDrags(prim) if prim else []

    def _Time(self):
        """The frame an edit lands on: the gizmo's own when it holds one."""
        gizmo = self._Gizmo()
        edit = gizmo.EditFrame() if gizmo is not None else None
        if edit is not None:
            return Usd.TimeCode(edit)
        return self._controller._api.frame

    def _Gizmo(self):
        try:
            import gizmoUI
            return gizmoUI.GetController(self._controller._api)
        except Exception:
            return None

    def _FrameOf(self, stage, drag, mesh_path, time):
        """The world frame a drag is measured in, at the current pose."""
        import gizmoFrames
        path = drag.source or str(mesh_path)
        prim = stage.GetPrimAtPath(path)
        if drag.source and prim.GetTypeName().startswith("RigExec"):
            root = gizmoFrames.FindRigRoot(prim)
            if self._solverPosed is None:
                self._solverPosed = gizmoFrames.SolverPosedCache()
            frames = gizmoFrames.ComputeRigFrames(
                stage, prim, time, self._solverPosed.For(root))
            return frames.posed * frames.assetToWorld
        return UsdGeom.XformCache(time).GetLocalToWorldTransform(prim)

    def _GestureAt(self, model, region, face, point, drags):
        """A Gesture at a point of the skin, or None when nothing there can
        be dragged."""
        controller = self._controller
        view = controller._view
        stage = self._Stage()
        drags = [d for d in drags if d.answers_drag]
        if view is None or stage is None or not drags or point is None:
            return None
        time = self._Time()
        try:
            viewport = view.computeWindowViewport()
            seen = touchDragModel.View(view.resolveCamera()[0].frustum,
                                       viewport[2], viewport[3])
            matrix, scale = touchDragModel.MeshFrame(
                stage, model.mesh_path, controller._Time())
            normal = touchDragModel.FaceNormal(model.FacePoints(face),
                                               matrix)
            if normal is None:
                normal = seen.back
            tracks = []
            for drag in drags:
                frame = self._FrameOf(stage, drag, model.mesh_path, time)
                reach = _Reach(model, region, frame.ExtractTranslation())
                tracks.append(touchDragModel.Track(
                    drag, seen, point, normal, frame, scale, reach))
            start = {}
            for drag in drags:
                for drive in drag.drives:
                    start.setdefault(drive.path, _ValueAt(stage, drive, time))
            return touchDragModel.Gesture(tracks, start)
        except Exception as error:
            Tf.Warn("touchPose: no drag here: %s" % error)
            return None

    # -- hovering --------------------------------------------------------

    def Answers(self, x, y):
        """Whether a press at a physical pixel would take hold of skin."""
        model, region, _face, hidden, _point = \
            self._controller._CastPoint(x, y)
        return not hidden and self.Describes(model, region)

    def Describes(self, model, region):
        """Whether a region has a drag, or a click of its own, that runs."""
        if region is None:
            return False
        if self._read[0] is not region:
            self._read = (region, self._DragsOf(model, region))
        return _Runs(self._read[1])

    def Pulls(self, model, region):
        """Whether a pull on a region moves anything."""
        return any(d.answers_drag for d in self._DragsOf(model, region))

    def LeaveSkin(self):
        """The pointer is off the skin. The stage may change before the next
        hover, so that one reads its region again."""
        self._read = (None, [])

    # -- the gesture -----------------------------------------------------

    def TakePress(self, event):
        """Take hold of the skin with a mouse press; True when it held."""
        self._swallow = self.Press(*self._controller._Position(event))
        return self._swallow

    def HandleButton(self, event):
        """One mouse event while `busy`; True when consumed."""
        kind = event.type()
        if kind in (QtCore.QEvent.MouseButtonPress,
                    QtCore.QEvent.MouseButtonDblClick):
            if self._hold is None:
                # The release of a cancelled press never came.
                self._swallow = False
                return False
            return True             # another button, mid-drag
        x, y = self._controller._Position(event)
        fine = bool(event.modifiers() & QtCore.Qt.ShiftModifier)
        if kind == QtCore.QEvent.MouseMove:
            if self._hold is None:
                return True
            if not event.buttons() & QtCore.Qt.LeftButton:
                # The release went to another window.
                self._swallow = False
                self.Release()
                return True
            self.Move(x, y, fine, _Slop(event))
            return True
        if event.button() != QtCore.Qt.LeftButton:
            return True
        self._swallow = False
        if self._hold is not None:
            if self._live:
                self.Move(x, y, fine)
            self.Release()
        return True

    def Press(self, x, y):
        """Take hold of the skin at a physical pixel. True when it held."""
        self.Cancel()
        controller = self._controller
        if self._Stage() is None:
            return False
        controller.SyncPose()
        model, region, face, hidden, point = controller._CastPoint(x, y)
        if hidden or region is None:
            return False
        self._solverPosed = None
        drags = self._DragsOf(model, region)
        if not _Runs(drags):
            return False
        hold = _Hold(model, region, x, y, drags)
        hold.stage = self._Stage()
        hold.gesture = self._GestureAt(model, region, face, point, drags)
        self._hold = hold
        if not controller._yielded:
            self._keys.Listen(True)
        # A finger presses with no hover before it.
        controller.Light(model, region)
        return True

    def Move(self, x, y, fine=False, slop=0.0):
        """The held pointer is at a physical pixel. Previews the pose."""
        hold = self._hold
        if hold is None:
            return {}
        if self._Stage() is not hold.stage:
            self.Cancel()
            return {}
        dx, dy = x - hold.x, y - hold.y
        if not hold.moved:
            reach = slop * self._controller._Ratio()
            if abs(dx) <= reach and abs(dy) <= reach:
                return {}
            hold.moved = True
        if hold.gesture is None:
            return {}
        if not self._live:
            self._Begin(hold, [d.path for d in hold.gesture.drives])
        values = hold.gesture.MoveTo(dx, dy, fine)
        self._Preview(hold, values)
        return values

    def _Begin(self, hold, paths):
        """Snapshot what the edit may change, before anything moves."""
        import gizmoTargets
        import rigExecUndo
        gizmo = self._Gizmo()
        mode = (gizmo.WriteMode() if gizmo is not None
                else gizmoTargets.WRITE_ANIMATION)
        hold.writer = gizmoTargets.Writer(hold.stage, self._Time(), mode)
        hold.recorder = rigExecUndo.EditRecorder(hold.stage, paths)
        hold.recorder.Begin()
        self._live = True

    def _Preview(self, hold, values):
        import gizmoPreview
        for path, value in values.items():
            hold.writer.Set(hold.stage.GetAttributeAtPath(path), value)
        if not hold.writer.HasPending():
            return
        api = self._controller._api
        gizmo = self._Gizmo()
        edit = gizmo.EditFrame() if gizmo is not None else None
        shown = None
        if edit is not None and not api.frame.IsDefault():
            shown = api.frame.GetValue()
        gizmoPreview.Push(hold.writer.Pending(), session=api,
                          stage=hold.stage, editTime=edit, shownTime=shown)
        self._Follow()

    def _Follow(self):
        """Redraw, and keep a gizmo that is on screen on the moving rig."""
        try:
            import avarEditorUI
            avarEditorUI._FollowPreviewInViewport(self._controller._api)
        except Exception:
            self._controller._Redraw()

    def Release(self):
        """Let go. Authors the drag as one edit; True when it changed
        anything. A press that never travelled is a click: the region's own
        `click` when it describes one, and TouchPose's pick when not."""
        hold, self._hold = self._hold, None
        self._keys.Listen(False)
        if hold is None:
            return False
        changed = False
        try:
            if self._live:
                changed = self._Commit(hold, "Touch drag %s"
                                       % hold.region.label)
            elif not hold.moved and self._Stage() is hold.stage:
                values = touchDragModel.ClickValues(hold.drags)
                if values:
                    self._Begin(hold, list(values))
                    for path, value in values.items():
                        hold.writer.Set(
                            hold.stage.GetAttributeAtPath(path), value)
                    changed = self._Commit(hold, "Touch reset %s"
                                           % hold.region.label)
                elif hold.region.control:
                    self._controller.Pick([hold.region], touched=True)
        finally:
            self._live = False
            self._AfterDrag()
        return changed

    def _Commit(self, hold, label):
        import editorExtension
        import gizmoPreview
        api = self._controller._api
        if self._Stage() is not hold.stage:
            gizmoPreview.End(session=api, stage=hold.stage, publish=False)
            hold.writer.Clear()
            return False
        pending = hold.writer.HasPending()
        # With values to author, the edit's own notice publishes the pose:
        # one evaluation, and no frame of the old pose in between.
        gizmoPreview.End(session=api, stage=hold.stage, publish=not pending)
        if not pending:
            hold.recorder.Abort()
            return False
        try:
            with editorExtension.DocumentEdit(api):
                hold.recorder.Track()
                authored = hold.writer.CommitToStage()
                edit = hold.recorder.Commit(label)
        except Exception:
            hold.recorder.Abort()
            hold.writer.Clear()
            gizmoPreview.Republish(session=api)
            raise
        if not authored:
            gizmoPreview.Republish(session=api)
        if edit is not None:
            self._controller._UndoStack().Push(edit)
        for warning in hold.writer.Warnings():
            self._controller.statusChanged.emit(warning)
        return edit is not None

    def Cancel(self):
        """Drop the drag and put the authored pose back."""
        hold, self._hold = self._hold, None
        self._keys.Listen(False)
        if hold is None:
            return False
        if self._live:
            try:
                import gizmoPreview
                gizmoPreview.End(session=self._controller._api,
                                 stage=hold.stage,
                                 publish=self._Stage() is hold.stage)
                hold.writer.Clear()
                hold.recorder.Abort()
                self._Follow()
            finally:
                self._live = False
        self._AfterDrag()
        return True

    def _AfterDrag(self):
        self._Forget()
        self._controller._Redraw()


def _Runs(drags):
    """Whether any of a region's drags has a callback that can run."""
    return any(not drag.problem and drag.callbacks for drag in drags)


def _Reach(model, region, pivot):
    """How far a region's skin gets from a pivot, over a spread of faces."""
    faces = region.faces[::max(1, len(region.faces) // 40)]
    return max([(Gf.Vec3d(*[float(c) for c in model.FaceCentroid(int(face))])
                 - pivot).GetLength() for face in faces] or [0.0])


def _ValueAt(stage, drive, time):
    """An avar's value as the rig has it now."""
    import gizmoFrames
    prim = stage.GetPrimAtPath(drive.path.GetPrimPath())
    return float(gizmoFrames.ScalarAvar(prim, drive.path.name, time,
                                        drive.rest))


def _Slop(event):
    """How far this pointer may stray before its press is a drag."""
    try:
        finger = (event.pointingDevice().pointerType()
                  == QtGui.QPointingDevice.PointerType.Finger)
    except AttributeError:                      # Qt5
        finger = (event.source()
                  != QtCore.Qt.MouseEventNotSynthesized)
    return FINGER_SLOP if finger else SLOP
