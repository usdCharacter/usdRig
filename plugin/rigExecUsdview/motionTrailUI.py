import math

from pxr import Tf, Usd
from pxr.Usdviewq.qt import QtCore, QtGui, QtWidgets

import gizmoPreview
import gizmoScreen
import graphModel
import motionTrailModel as model
import motionTrailTangents as tangents

EDIT_COLOR = (1.0, 0.85, 0.2)
TANGENT_COLOR = (0.95, 0.95, 0.95)
TANGENT_KEYS = {
    QtCore.Qt.Key_1: graphModel.TANGENT_AUTO,
    QtCore.Qt.Key_2: graphModel.TANGENT_SPLINE,
    QtCore.Qt.Key_3: graphModel.TANGENT_LINEAR,
    QtCore.Qt.Key_4: graphModel.TANGENT_FLAT,
    QtCore.Qt.Key_5: graphModel.TANGENT_STEP,
}
BREAK_KEY = QtCore.Qt.Key_T
MIN_HANDLE_PIXELS = 16.0
DRAG_PIXELS = 4.0
POLL_MS = 60


def BeginTrailDrag(gizmo, time, point, path):
    gizmo.SetEditFrame(time)
    stage = gizmo.usdviewApi.stage
    target = gizmo.Target()
    if target is not None and stage and \
            list(gizmo._TargetPrimPaths(target)) != [path]:
        import gizmoTargets
        prim = stage.GetPrimAtPath(path)
        if prim:
            single, _ = gizmoTargets.MakeTarget(
                stage, prim, gizmo._channels, gizmo._Writer(),
                gizmo._solverPosed)
            if single is not None:
                gizmo._target = target = single
    if target is None:
        return False
    camera, viewport, ratio = gizmo._Camera()
    if camera is None:
        return False
    try:
        handles = gizmoScreen.BuildHandles(
            gizmoScreen.TOOL_TRANSLATE, target.GizmoMatrix(), camera,
            viewport, ratio)
    except Exception as error:
        Tf.Warn("rigExecUsdview: could not start the trail drag: %s" % error)
        return False
    handle = next((h for h in handles if h.kind == "center"), None)
    return handle is not None and gizmo._BeginDrag(
        handle, point, gizmoScreen.TOOL_TRANSLATE)


class MotionTrailOverlay(QtWidgets.QWidget):

    def __init__(self, owner, parent):
        super(MotionTrailOverlay, self).__init__(parent)
        self._owner = owner
        self.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents, True)
        self.setAttribute(QtCore.Qt.WA_NoSystemBackground, True)
        self.setAutoFillBackground(False)
        self.setFocusPolicy(QtCore.Qt.NoFocus)

    def paintEvent(self, event):
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        try:
            self._owner.Paint(painter)
        finally:
            painter.end()


def _AtLeast(anchor, end, length, sign):
    dx, dy = end[0] - anchor[0], end[1] - anchor[1]
    distance = math.hypot(dx, dy)
    if distance >= length:
        return end
    if distance < 1e-6:
        dx, dy, distance = sign, 0.0, 1.0
    return (anchor[0] + dx / distance * length,
            anchor[1] + dy / distance * length)


def _Color(rgb, alpha):
    return QtGui.QColor.fromRgbF(rgb[0], rgb[1], rgb[2],
                                 max(0.0, min(1.0, alpha)))


class MotionTrailController(QtCore.QObject):

    def __init__(self, usdviewApi, gizmo, settings, readFrames=None,
                 wake=None, parent=None):
        super(MotionTrailController, self).__init__(parent)
        self._api = usdviewApi
        self._gizmo = gizmo
        self._settings = settings
        self._readFrames = readFrames
        self._wake = wake
        self._trails = []
        self._tangents = []
        self._tangentDrag = None
        self._keyTimes = {}
        self._press = None
        self._noticeKey = None
        self._noticeStage = None
        self._refreshQueued = False
        self._view = getattr(gizmo, "_view", None)
        self.overlay = None
        if self._view is not None:
            self.overlay = MotionTrailOverlay(self, self._view)
            self.overlay.setGeometry(self._view.rect())
            gizmoOverlay = getattr(gizmo, "overlay", None)
            if gizmoOverlay is not None:
                self.overlay.stackUnder(gizmoOverlay)
            self.overlay.show()
            self._view.installEventFilter(self)
            self._Connect(self._view, "signalFrustumChanged", self._Reproject)
        model_ = usdviewApi.dataModel
        self._Connect(model_.selection, "signalPrimSelectionChanged",
                      self._QueueRefresh)
        self._Connect(model_, "currentFrameChanged", self._QueueRefresh)
        self._Connect(model_, "signalStageReplaced", self._OnStageReplaced)
        settings.AddListener(self._QueueRefresh)
        gizmo.AddEditFrameListener(self._OnEditFrame)
        adder = getattr(gizmo, "AddHotkeyHandler", None)
        if adder is not None:
            adder(self.HandleKey)
        gizmoPreview.AddSampleListener(self._OnSample)
        gizmoPreview.AddListener(self._OnPreview)
        self._timer = QtCore.QTimer(self)
        self._timer.setInterval(POLL_MS)
        self._timer.timeout.connect(self.Refresh)
        self._ObserveStage()
        self._QueueRefresh()

    def _Connect(self, obj, name, slot):
        signal = getattr(obj, name, None)
        if signal is not None:
            try:
                signal.connect(slot)
            except Exception:
                pass

    def Trails(self):
        return self._trails

    def Shown(self):
        return bool(self._settings.trails)

    def _Now(self):
        frame = self._api.frame
        return None if frame.IsDefault() else frame.GetValue()

    def _Prims(self):
        stage = self._api.stage
        if not stage:
            return []
        try:
            paths = [p.GetPath() for p in self._api.selectedPrims]
        except Exception:
            return []
        return model.TrailPrims(stage, paths)

    def _Timeline(self):
        dataModel = self._api.dataModel
        begin = getattr(dataModel, "frameRangeBegin", None)
        end = getattr(dataModel, "frameRangeEnd", None)
        if begin is None or end is None:
            stage = self._api.stage
            if not stage:
                return None
            begin, end = stage.GetStartTimeCode(), stage.GetEndTimeCode()
        begin, end = float(begin), float(end)
        return (begin, end) if end >= begin else None

    def _KeyTimes(self, stage, prim):
        path = prim.GetPath()
        if path not in self._keyTimes:
            self._keyTimes[path] = model.ControlKeyTimes(stage, prim)
        return self._keyTimes[path]

    def PreviewTimes(self, now):
        if not self.Shown():
            return []
        stage = self._api.stage
        edit = self._gizmo.EditFrame()
        timeline = self._Timeline()
        times = set()
        for prim in self._Prims():
            times.update(model.TrailTimes(
                now, self._settings, self._KeyTimes(stage, prim),
                model.DRAG_SAMPLES,
                extra=[edit] if edit is not None else [], timeline=timeline))
        return sorted(times)

    def _ObserveStage(self):
        stage = self._api.stage
        if stage is self._noticeStage:
            return
        if self._noticeKey is not None:
            self._noticeKey.Revoke()
            self._noticeKey = None
        self._noticeStage = stage
        if stage:
            self._noticeKey = Tf.Notice.Register(
                Usd.Notice.ObjectsChanged, self._OnObjectsChanged, stage)

    def _OnObjectsChanged(self, notice, stage):
        self._keyTimes.clear()
        self._QueueRefresh()

    def _OnStageReplaced(self):
        self._keyTimes.clear()
        self._press = None
        self._ObserveStage()
        self._QueueRefresh()

    def _OnEditFrame(self, time):
        self._QueueRefresh()

    def _OnSample(self, sample):
        self.Refresh()

    def _OnPreview(self, pending):
        if pending is None:
            self._QueueRefresh()

    def _QueueRefresh(self, *args):
        if self._refreshQueued:
            return
        self._refreshQueued = True
        QtCore.QTimer.singleShot(0, self.Refresh)

    def KeyTime(self):
        edit = self._gizmo.EditFrame()
        return edit if edit is not None else self._Now()

    def Tangents(self):
        return self._tangents

    def _CurvePaths(self, stage, path):
        import timelineKeysModel
        try:
            return timelineKeysModel.KeyedCurves(stage, [], [path])
        except Exception:
            return []

    def HandleKey(self, key):
        if key not in TANGENT_KEYS and key != BREAK_KEY:
            return False
        stage = self._api.stage
        time = self.KeyTime()
        if not self.Shown() or not stage or time is None or \
                self._tangentDrag is not None:
            return False
        paths = []
        for prim in self._Prims():
            paths.extend(self._CurvePaths(stage, prim.GetPath()))
        if not tangents.KeyedAt(stage, paths, time):
            return False
        undoStack = getattr(self._gizmo, "undoStack", None)
        try:
            if key == BREAK_KEY:
                tangents.ToggleBroken(stage, paths, time, undoStack)
            else:
                tangents.SetType(stage, paths, time, TANGENT_KEYS[key],
                                 undoStack)
        except Exception as error:
            Tf.Warn("rigExecUsdview: could not change the tangents: %s"
                    % error)
        self._QueueRefresh()
        return True

    def _BuildTangents(self, stage):
        if self._tangentDrag is not None:
            return
        self._tangents = []
        time = self.KeyTime()
        if time is None:
            return
        for trail in self._trails:
            sample = next((s for s in trail.samples
                           if s.time == time and s.key), None)
            if sample is None or sample.world is None:
                continue
            built = tangents.BuildKeyTangents(
                stage, trail.path, time, sample.world,
                self._keyTimes.get(trail.path, ()))
            if built is not None:
                self._tangents.append(built)

    def Refresh(self):
        self._refreshQueued = False
        self._trails = []
        now = self._Now()
        stage = self._api.stage
        if not self.Shown() or now is None or not stage:
            self._timer.stop()
            self._Update()
            return
        dragging = gizmoPreview.IsPreviewing(self._api)
        count = model.DRAG_SAMPLES if dragging else model.MAX_SAMPLES
        edit = self._gizmo.EditFrame()
        timeline = self._Timeline()
        counts = model.Counts(self._settings, now, timeline)
        for prim in self._Prims():
            keys = self._KeyTimes(stage, prim)
            times = model.TrailTimes(now, self._settings, keys, count,
                                     extra=[edit] if edit is not None else [],
                                     timeline=timeline)
            self._trails.append(model.Trail(
                prim.GetPath(),
                model.BuildSamples(now, times, keys, self._settings, counts)))
        try:
            model.FillWorld(stage, self._trails, self._readFrames)
        except Exception as error:
            Tf.Warn("rigExecUsdview: motion trail unavailable: %s" % error)
            self._trails = []
        self._BuildTangents(stage)
        self._Reproject()
        complete = all(t.Complete() for t in self._trails)
        if self._trails and (dragging or not complete):
            if not complete and self._wake is not None:
                self._wake()
            if not self._timer.isActive():
                self._timer.start()
        else:
            self._timer.stop()

    def _Ratio(self):
        try:
            return float(self._view.devicePixelRatioF())
        except Exception:
            return 1.0

    def _Reproject(self):
        view = self._view
        if view is None:
            return
        if not self._trails:
            self._Update()
            return
        try:
            camera, _ = view.resolveCamera()
            viewport = view.computeWindowViewport()
        except Exception:
            camera = None
        if camera is None:
            model.Project(self._trails, lambda world: None)
            for key in self._tangents:
                key.screen = {}
        else:
            viewProj = gizmoScreen.ViewProjection(camera)

            def Project(world):
                return gizmoScreen.ProjectPoint(viewProj, viewport, world)

            model.Project(self._trails, Project)
            shortest = MIN_HANDLE_PIXELS * self._Ratio()
            for key in self._tangents:
                anchor = Project(key.world)
                key.screen = {"key": anchor}
                for side in (graphModel.SIDE_IN, graphModel.SIDE_OUT):
                    end = Project(key.Handle(side))
                    if anchor is not None and end is not None:
                        end = _AtLeast(anchor, end, shortest,
                                       -1.0 if side == graphModel.SIDE_IN
                                       else 1.0)
                    key.screen[side] = end
        self._Update()

    def _Update(self):
        overlay = self.overlay
        if overlay is None:
            return
        if self._view is not None and overlay.geometry() != self._view.rect():
            overlay.setGeometry(self._view.rect())
        overlay.update()

    def _PaintTangents(self, painter, ratio):
        for key in self._tangents:
            anchor = key.screen.get("key")
            if anchor is None:
                continue
            broken = key.Broken()
            for side in (graphModel.SIDE_IN, graphModel.SIDE_OUT):
                end = key.screen.get(side)
                if end is None:
                    continue
                a = QtCore.QPointF(anchor[0] / ratio, anchor[1] / ratio)
                b = QtCore.QPointF(end[0] / ratio, end[1] / ratio)
                painter.setPen(QtGui.QPen(_Color(TANGENT_COLOR, 0.9), 1.5))
                painter.drawLine(a, b)
                painter.setBrush(QtCore.Qt.NoBrush if broken
                                 else _Color(TANGENT_COLOR, 0.9))
                painter.drawRect(QtCore.QRectF(b.x() - 3.5, b.y() - 3.5,
                                               7.0, 7.0))
        painter.setPen(QtCore.Qt.NoPen)

    def Paint(self, painter):
        if not self._trails:
            return
        ratio = self._Ratio()
        self._PaintTangents(painter, ratio)
        edit = self._gizmo.EditFrame()

        def At(sample):
            return QtCore.QPointF(sample.screen[0] / ratio,
                                  sample.screen[1] / ratio)

        for trail in self._trails:
            for a, b, color, alpha in model.Segments(trail):
                pen = QtGui.QPen(_Color(color, alpha), 2.0)
                pen.setCapStyle(QtCore.Qt.RoundCap)
                painter.setPen(pen)
                painter.drawLine(At(a), At(b))
            painter.setPen(QtCore.Qt.NoPen)
            for sample in trail.samples:
                if sample.screen is None:
                    continue
                radius = 4.5 if sample.key else 2.0
                if sample.offset == 0:
                    radius = 3.5
                painter.setBrush(_Color(sample.color, sample.alpha))
                painter.drawEllipse(At(sample), radius, radius)
            for sample in trail.samples:
                if sample.screen is None or edit is None or \
                        sample.time != edit:
                    continue
                painter.setBrush(QtCore.Qt.NoBrush)
                painter.setPen(QtGui.QPen(_Color(EDIT_COLOR, 1.0), 2.0))
                painter.drawEllipse(At(sample), 7.0, 7.0)
                painter.setPen(QtCore.Qt.NoPen)

    def _Position(self, event):
        try:
            position = event.position()
            x, y = position.x(), position.y()
        except AttributeError:
            x, y = event.x(), event.y()
        ratio = self._Ratio()
        return (x * ratio, y * ratio)

    def HitAt(self, point):
        return model.HitTest(self._trails, point[0], point[1],
                             model.HIT_PIXELS * self._Ratio())

    def eventFilter(self, obj, event):
        kind = event.type()
        if kind in (QtCore.QEvent.Resize, QtCore.QEvent.Show):
            self._Reproject()
            return False
        if kind == QtCore.QEvent.MouseButtonPress:
            return self._OnPress(event)
        if kind == QtCore.QEvent.MouseMove:
            return self._OnMove(event)
        if kind == QtCore.QEvent.MouseButtonRelease:
            return self._OnRelease(event)
        return False

    def TangentAt(self, point):
        radius = model.HIT_PIXELS * self._Ratio()
        best = None
        for key in self._tangents:
            for side in (graphModel.SIDE_IN, graphModel.SIDE_OUT):
                end = key.screen.get(side)
                if end is None:
                    continue
                distance = math.hypot(end[0] - point[0], end[1] - point[1])
                if distance <= radius and (best is None or
                                           distance < best[0]):
                    best = (distance, key, side)
        return None if best is None else best[1:]

    def _OnPress(self, event):
        self._press = None
        if (not self._trails or event.button() != QtCore.Qt.LeftButton or
                event.modifiers() & (QtCore.Qt.AltModifier |
                                     QtCore.Qt.MetaModifier)):
            return False
        point = self._Position(event)
        handle = self.TangentAt(point)
        if handle is not None:
            key, side = handle
            self._tangentDrag = (key, side, key.Handle(side), point,
                                 key.Velocity(side))
            return True
        hit = self.HitAt(point)
        if hit is None:
            return False
        trail, sample = hit
        self._press = (trail.path, sample.time, point)
        return True

    def _DragTangent(self, point):
        key, side, start, press, base = self._tangentDrag
        try:
            camera, _ = self._view.resolveCamera()
            viewport = self._view.computeWindowViewport()
            delta = gizmoScreen.PlaneDragDelta(camera, viewport, start, press,
                                               point)
        except Exception:
            return
        curves = key.Drag(side, base, delta)
        if not curves:
            return
        now = self._Now()
        pending = {}
        for path, spline in curves.items():
            try:
                pending[path] = float(spline.Eval(now))
            except Exception:
                pass
        gizmoPreview.Push(pending, session=self._api, stage=self._api.stage,
                          curves=curves)
        self._Reproject()

    def _EndTangentDrag(self):
        key = self._tangentDrag[0]
        self._tangentDrag = None
        stage = self._api.stage
        edited = dict(key.preview)
        key.preview = {}
        gizmoPreview.End(session=self._api, stage=stage,
                         publish=not edited)
        if edited and stage:
            try:
                tangents.Commit(stage, edited,
                                getattr(self._gizmo, "undoStack", None),
                                tangents.DRAG_LABEL)
            except Exception as error:
                Tf.Warn("rigExecUsdview: could not move the tangent: %s"
                        % error)
        self._QueueRefresh()

    def _OnMove(self, event):
        if self._tangentDrag is not None:
            self._DragTangent(self._Position(event))
            return True
        press = self._press
        if press is None:
            return False
        path, time, start = press
        point = self._Position(event)
        if math.hypot(point[0] - start[0], point[1] - start[1]) < \
                DRAG_PIXELS * self._Ratio():
            return True
        self._press = None
        BeginTrailDrag(self._gizmo, time, start, path)
        return False

    def _OnRelease(self, event):
        if self._tangentDrag is not None:
            self._EndTangentDrag()
            return True
        press = self._press
        if press is None:
            return False
        self._press = None
        self._gizmo.SetEditFrame(press[1])
        return True

    def Close(self):
        self._timer.stop()
        if self._noticeKey is not None:
            self._noticeKey.Revoke()
            self._noticeKey = None
        gizmoPreview.RemoveSampleListener(self._OnSample)
        gizmoPreview.RemoveListener(self._OnPreview)
        self._gizmo.RemoveEditFrameListener(self._OnEditFrame)
        self._settings.RemoveListener(self._QueueRefresh)
        if self._view is not None:
            try:
                self._view.removeEventFilter(self)
            except Exception:
                pass
        if self.overlay is not None:
            self.overlay.deleteLater()
            self.overlay = None
