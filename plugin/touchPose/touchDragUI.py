"""Dragging the skin: the gesture, and the arrows that show what it does.

Press on a region that has RigExecTouchDrag prims under it, pull, and the
avars those prims name follow. No control is selected and no gizmo is drawn.
`touchDragModel` holds what a drag means and the arithmetic; this file is the
mouse, the live preview, the one edit at the end, and the overlay.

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

# The arrows, in logical pixels.
ARROW = 44.0
ARROW_GAP = 9.0
ARROW_HEAD = 8.0

# An arrow the camera looks along is drawn no shorter than this share.
SHORTEST = 0.35

ARROW_COLORS = ((255, 196, 72), (96, 200, 255), (190, 230, 110),
                (235, 140, 220))

# Avar names on one end of an arrow before the rest become a count.
NAMES = 2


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

    def __init__(self, region, x, y, drags):
        self.region = region
        self.x = x
        self.y = y
        self.drags = drags
        self.gesture = None
        self.stage = None
        self.writer = None
        self.recorder = None
        self.fine = False


class TouchDragger(object):
    """The drag mode of one TouchPose controller."""

    def __init__(self, controller):
        self._controller = controller
        self._enabled = False
        self._hold = None
        self._live = False
        self._swallow = False       # the release belongs to our own press
        self._overlay = None
        self._keys = _EscapeFilter(self.Cancel, controller)
        self._solverPosed = None
        # What the last hover read: the drags of one region and the frames
        # they are measured in. A press always reads afresh.
        self._read = (None, [], {})

    # -- state -----------------------------------------------------------

    @property
    def enabled(self):
        return self._enabled

    @property
    def pressed(self):
        return self._hold is not None

    @property
    def live(self):
        """True from the first moved avar until the edit is authored."""
        return self._live

    @property
    def overlay(self):
        return self._overlay

    def SetEnabled(self, on):
        on = bool(on)
        if on == self._enabled:
            return
        self.Cancel()
        self._swallow = False
        self._enabled = on
        self._Forget()
        if not on:
            self._HideOverlay()

    def _Forget(self):
        self._read = (None, [], {})
        self._solverPosed = None

    def Summary(self):
        """What the panel says when the mode is switched on."""
        able, broken = 0, []
        for model in self._controller.models:
            for region in model.regions:
                drags = self._DragsOf(model, region)
                broken.extend(touchDragModel.Report(drags))
                able += any(d.answers_drag for d in drags)
        if broken:
            for line in broken:
                Tf.Warn("touchPose: %s" % line)
        text = ("%d region%s can be dragged" % (able, "" if able == 1 else "s")
                if able else "No region on this stage describes a drag.")
        return text + ("; %d drag%s cannot run, see the terminal"
                       % (len(broken), "" if len(broken) == 1 else "s")
                       if broken else "")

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

    def _GestureAt(self, model, region, face, point, drags, frames):
        """A Gesture at a point of the skin, or None when nothing there can
        be dragged. `frames` keeps the frames worked out for `drags`."""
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
                if drag.path not in frames:
                    frame = self._FrameOf(stage, drag, model.mesh_path, time)
                    frames[drag.path] = (frame, _Reach(
                        model, region, frame.ExtractTranslation()))
                frame, reach = frames[drag.path]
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
        if not self._enabled:
            return False
        model, region, _face, hidden, _point = \
            self._controller._CastPoint(x, y)
        return not hidden and self._Draggable(model, region)

    def _Draggable(self, model, region):
        return any(d.answers_drag or (not d.problem and d.callbacks)
                   for d in self._Hovered(model, region))

    def _Hovered(self, model, region):
        if region is None:
            return []
        if self._read[0] is not region:
            self._read = (region, self._DragsOf(model, region), {})
        return self._read[1]

    def Hover(self, x, y):
        """(model, region) to light at a pixel: only skin a press would
        take hold of. Draws what a drag there does."""
        if self._hold is not None:
            return None, self._hold.region
        model, region, face, hidden, point = \
            self._controller._CastPoint(x, y)
        if hidden or not self._Draggable(model, region):
            self.LeaveSkin()
            return None, None
        gesture = self._GestureAt(model, region, face, point, self._read[1],
                                  self._read[2])
        if gesture is None:
            self.LeaveSkin()
        else:
            self._Overlay().Show(point, gesture.Ends())
        return model, region

    def LeaveSkin(self):
        """The pointer is off the skin: no arrows."""
        if self._hold is None:
            self._HideOverlay()
            # The pose may change before the next hover.
            self._read = (None, [], {})

    # -- the gesture -----------------------------------------------------

    def HandleButton(self, event):
        """One press, move or release in drag mode; True when consumed."""
        kind = event.type()
        if kind in (QtCore.QEvent.MouseButtonPress,
                    QtCore.QEvent.MouseButtonDblClick):
            # A second press soon after the first arrives as a double click.
            return self._OnPress(event)
        x, y = self._controller._Position(event)
        fine = bool(event.modifiers() & QtCore.Qt.ShiftModifier)
        if kind == QtCore.QEvent.MouseMove:
            if self._hold is None:
                return self._swallow
            if not event.buttons() & QtCore.Qt.LeftButton:
                # The release went to another window.
                self.Release()
                return True
            self.Move(x, y, fine, _Slop(event))
            return True
        if event.button() != QtCore.Qt.LeftButton:
            return self._hold is not None
        if self._hold is not None:
            if self._live:
                self.Move(x, y, fine)
            self.Release()
            self._swallow = False
            return True
        took, self._swallow = self._swallow, False
        return took

    def _OnPress(self, event):
        controller = self._controller
        if self._hold is not None:
            return True             # another button, mid-drag
        self._swallow = False
        if (event.modifiers() & QtCore.Qt.AltModifier
                or event.button() != QtCore.Qt.LeftButton):
            self.LeaveSkin()        # the camera is about to move
            return False
        if controller.PickerOwnsEvent(event) or controller.suspended:
            return False
        x, y = controller._Position(event)
        if self.Press(x, y):
            self._swallow = True
            return True
        if controller.GizmoOwnsAt(x, y):
            return False
        # Skin that describes no drag is still the character's: the press is
        # not handed to usdview, which would select the mesh.
        self._swallow = controller._Cast(x, y)[2] >= 0
        return self._swallow

    def Press(self, x, y):
        """Take hold of the skin at a physical pixel. True when it held."""
        self.Cancel()
        controller = self._controller
        if not self._enabled or self._Stage() is None:
            return False
        controller.SyncPose()
        model, region, face, hidden, point = controller._CastPoint(x, y)
        if hidden or region is None:
            return False
        self._solverPosed = None
        drags = self._DragsOf(model, region)
        if not any(not d.problem and d.callbacks for d in drags):
            return False
        hold = _Hold(region, x, y, drags)
        hold.stage = self._Stage()
        hold.gesture = self._GestureAt(model, region, face, point, drags, {})
        self._hold = hold
        if not controller._yielded:
            self._keys.Listen(True)
        if hold.gesture is not None:
            self._Overlay().Show(point, hold.gesture.Ends())
            controller._view.setCursor(QtCore.Qt.ClosedHandCursor)
        return True

    def Move(self, x, y, fine=False, slop=0.0):
        """The held pointer is at a physical pixel. Previews the pose."""
        hold = self._hold
        if hold is None or hold.gesture is None:
            return {}
        if self._Stage() is not hold.stage:
            self.Cancel()
            return {}
        dx, dy = x - hold.x, y - hold.y
        if not self._live:
            reach = slop * self._controller._Ratio()
            if abs(dx) <= reach and abs(dy) <= reach:
                return {}
            self._Begin(hold, [d.path for d in hold.gesture.drives])
        values = hold.gesture.MoveTo(dx, dy, fine)
        self._Preview(hold, values)
        self._Overlay().ShowValues(self._Reading(hold, values))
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

    def _Reading(self, hold, values):
        names = {drive.path: drive.name for drive in hold.gesture.drives}
        lines = ["%s  %s" % (names[path], _Number(value))
                 for path, value in values.items()]
        self._controller.statusChanged.emit(
            "%s: %s" % (hold.region.label, ", ".join(lines))
            if lines else hold.region.label)
        return lines

    def Release(self):
        """Let go. Authors the drag as one edit; True when it changed
        anything."""
        hold, self._hold = self._hold, None
        self._keys.Listen(False)
        if hold is None:
            return False
        changed = False
        try:
            if self._live:
                changed = self._Commit(hold, "Touch drag %s"
                                       % hold.region.label)
            elif self._Stage() is hold.stage:
                values = touchDragModel.ClickValues(hold.drags)
                if values:
                    self._Begin(hold, list(values))
                    for path, value in values.items():
                        hold.writer.Set(
                            hold.stage.GetAttributeAtPath(path), value)
                    changed = self._Commit(hold, "Touch reset %s"
                                           % hold.region.label)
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
        self._HideOverlay()
        controller = self._controller
        if controller._view is not None:
            controller._view.unsetCursor()
        # The next hover is a new one, even over the same region.
        controller._hover = None
        controller._Redraw()

    # -- the overlay -----------------------------------------------------

    def _Overlay(self):
        view = self._controller._view
        if self._overlay is None or self._overlay.parentWidget() is not view:
            self._overlay = DragOverlay(view)
        self._overlay.ratio = self._controller._Ratio()
        return self._overlay

    def _HideOverlay(self):
        if self._overlay is not None:
            self._overlay.Clear()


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


def _Number(value):
    text = "%.2f" % value
    return "0.00" if text == "-0.00" else text


def _EndText(side):
    """The avars one end of an arrow moves, as "L_LoArm ry +"."""
    names = ["%s %s" % (drive.name, "+" if sign > 0 else "\u2212")
             for drive, sign in side[:NAMES]]
    if len(side) > NAMES:
        names.append("%d more" % (len(side) - NAMES))
    return ", ".join(names)


class DragOverlay(QtWidgets.QWidget):
    """Arrows on the skin where a drag would run, and what it moves.

    A child widget the mouse passes through, like the gizmo's, so it is a
    constant size on screen and authors nothing.
    """

    def __init__(self, view):
        super(DragOverlay, self).__init__(view)
        self.ratio = 1.0
        self.origin = None          # logical pixels
        self.arrows = []            # (dx, dy, length, forward, backward)
        self.values = []
        self.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents, True)
        self.setAttribute(QtCore.Qt.WA_NoSystemBackground, True)
        self.setAutoFillBackground(False)
        self.setFocusPolicy(QtCore.Qt.NoFocus)
        self.hide()

    def Show(self, point, ends):
        """`ends` is Gesture.Ends(), drawn at a world point."""
        self.arrows, self.values = [], []
        for track, forward, backward in ends:
            view = track.view
            at = view.Project(point)
            self.origin = (at[0] / self.ratio, at[1] / self.ratio)
            size = (track.seen[0] ** 2 + track.seen[1] ** 2) ** 0.5
            if size < 1e-9:
                continue
            share = max(min(size / max(view.Scale(point), 1e-9), 1.0),
                        SHORTEST)
            self.arrows.append((track.seen[0] / size, track.seen[1] / size,
                                ARROW * share, _EndText(forward),
                                _EndText(backward)))
        self._Up()

    def ShowValues(self, lines):
        """The avars a live drag is moving, in place of their names."""
        self.values = list(lines)
        self._Up()

    def Clear(self):
        if self.isVisible():
            self.hide()
        self.arrows, self.values, self.origin = [], [], None

    def _Up(self):
        view = self.parentWidget()
        if view is None:
            return
        self.setGeometry(0, 0, view.width(), view.height())
        if not self.isVisible():
            self.show()
        self.raise_()
        self.update()

    def paintEvent(self, event):
        if self.origin is None:
            return
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        try:
            taken = []
            for index, arrow in enumerate(self.arrows):
                color = QtGui.QColor(*ARROW_COLORS[index
                                                   % len(ARROW_COLORS)])
                dx, dy, length, forward, backward = arrow
                self._DrawEnd(painter, color, dx, dy, length, forward, taken)
                self._DrawEnd(painter, color, -dx, -dy, length, backward,
                              taken)
            if self.values:
                self._DrawValues(painter)
        finally:
            painter.end()

    def _DrawEnd(self, painter, color, dx, dy, length, text, taken):
        color = QtGui.QColor(color)
        if not text:
            color.setAlphaF(0.3)        # already as far as it goes
        x, y = self.origin
        tip = QtCore.QPointF(x + dx * length, y + dy * length)
        tail = QtCore.QPointF(x + dx * ARROW_GAP, y + dy * ARROW_GAP)
        side = QtCore.QPointF(-dy, dx)
        back = tip - QtCore.QPointF(dx, dy) * ARROW_HEAD
        head = QtGui.QPolygonF([tip, back + side * ARROW_HEAD * 0.55,
                                back - side * ARROW_HEAD * 0.55])
        for shade, width in ((QtGui.QColor(0, 0, 0, 150), 5.0),
                             (color, 2.4)):
            pen = QtGui.QPen(shade, width)
            pen.setCapStyle(QtCore.Qt.RoundCap)
            pen.setJoinStyle(QtCore.Qt.RoundJoin)
            painter.setPen(pen)
            painter.setBrush(shade)
            painter.drawLine(tail, back)
            painter.drawPolygon(head)
        if text and not self.values:
            self._DrawText(painter, [text], x + dx * (length + 8),
                           y + dy * (length + 8), dx, dy, color, taken)

    def _DrawValues(self, painter):
        x, y = self.origin
        self._DrawText(painter, self.values, x + 18, y - ARROW - 18, 1, 0,
                       QtGui.QColor(255, 255, 255), [])

    def _DrawText(self, painter, lines, x, y, dx, dy, color, taken):
        """Lines in a dark plate that starts at a point and grows away from
        the arrow, kept in the view and clear of the plates before it."""
        metrics = painter.fontMetrics()
        width = max(metrics.horizontalAdvance(line) for line in lines) + 10
        height = metrics.height() * len(lines) + 4
        left = x if dx > 0.35 else x - width if dx < -0.35 else x - width / 2
        top = y if dy > 0.35 else y - height if dy < -0.35 \
            else y - height / 2
        left = min(max(left, 2), self.width() - width - 2)
        top = min(max(top, 2), self.height() - height - 2)
        plate = QtCore.QRectF(left, top, width, height)
        for other in taken:
            if plate.intersects(other):
                plate.moveTop(other.bottom() + 2 if dy >= 0
                              else other.top() - height - 2)
        taken.append(plate)
        painter.setPen(QtCore.Qt.NoPen)
        painter.setBrush(QtGui.QColor(20, 20, 24, 190))
        painter.drawRoundedRect(plate, 4, 4)
        painter.setPen(color)
        for index, line in enumerate(lines):
            painter.drawText(
                QtCore.QPointF(plate.left() + 5, plate.top() + 2
                               + metrics.ascent()
                               + index * metrics.height()), line)
