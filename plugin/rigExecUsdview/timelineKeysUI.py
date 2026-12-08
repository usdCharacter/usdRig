import os
import sys

from pxr import Tf, Usd
from pxr.Usdviewq.qt import QtCore, QtGui, QtWidgets

try:
    import animLayerModel
    import editorExtension
    import timelineKeysModel
except ImportError:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import animLayerModel
    import editorExtension
    import timelineKeysModel

KEY_COLOR = QtGui.QColor(226, 48, 48)
GHOST_COLOR = QtGui.QColor(226, 48, 48, 90)
DRAG_COLOR = QtGui.QColor(255, 196, 64)
OUTLINE_COLOR = QtGui.QColor(20, 20, 20)
TICK_PX = 2
DIAMOND_PX = 5.0
BAND_PX = 5
MIN_HIT_PX = 4.0
MAX_HIT_PX = 10.0


class KeyTicks(QtWidgets.QWidget):

    def __init__(self, slider):
        super(KeyTicks, self).__init__(slider)
        self.setObjectName("rigExecTimelineKeys")
        self.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents)
        self.setFocusPolicy(QtCore.Qt.NoFocus)
        self.setStyleSheet("background-color: transparent;")
        self._ticks = []
        self.Fit()
        self.show()

    def Fit(self):
        slider = self.parentWidget()
        if slider is not None:
            self.setGeometry(0, 0, slider.width(), slider.height())

    def SetTicks(self, ticks):
        ticks = list(ticks)
        if ticks != self._ticks:
            self._ticks = ticks
            self.update()

    def Ticks(self):
        return list(self._ticks)

    def paintEvent(self, event):
        if not self._ticks:
            return
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        height = max(1, self.height() - BAND_PX)
        middle = 0.5 * height
        for x, color in self._ticks:
            left = int(round(x - 0.5 * TICK_PX))
            painter.fillRect(left, 0, TICK_PX, height, color)
            solid = QtGui.QColor(color)
            solid.setAlpha(255)
            painter.setPen(QtGui.QPen(OUTLINE_COLOR, 1))
            painter.setBrush(solid if color.alpha() == 255
                             else QtCore.Qt.NoBrush)
            painter.drawPolygon(QtGui.QPolygonF([
                QtCore.QPointF(x, middle - DIAMOND_PX),
                QtCore.QPointF(x + DIAMOND_PX, middle),
                QtCore.QPointF(x, middle + DIAMOND_PX),
                QtCore.QPointF(x - DIAMOND_PX, middle)]))


class TimelineKeys(QtCore.QObject):

    def __init__(self, usdviewApi, controller, undoStack):
        super(TimelineKeys, self).__init__(usdviewApi.qMainWindow)
        self._api = usdviewApi
        self._controller = controller
        self._dataModel = controller._dataModel
        self._undoStack = undoStack
        self._slider = controller._ui.frameSlider
        self._ticks = KeyTicks(self._slider)
        self._paths = []
        self._frames = []
        self._watched = set()
        self._drag = None
        self._dragCopy = False
        self._noticeKey = None

        self._refreshTimer = QtCore.QTimer(self)
        self._refreshTimer.setSingleShot(True)
        self._refreshTimer.setInterval(0)
        self._refreshTimer.timeout.connect(self.Refresh)

        self._slider.installEventFilter(self)
        self._slider.rangeChanged.connect(self._OnRangeChanged)
        selection = self._dataModel.selection
        selection.signalPrimSelectionChanged.connect(self._OnSelection)
        selection.signalPropSelectionChanged.connect(self._OnSelection)
        self._dataModel.signalStageReplaced.connect(self._OnStageReplaced)
        usdviewApi.qMainWindow.destroyed.connect(
            lambda *args: self._RevokeNotice())
        self._OnStageReplaced()

    def Shutdown(self):
        self._RevokeNotice()

    def Paths(self):
        return list(self._paths)

    def Frames(self):
        return list(self._frames)

    def Dragging(self):
        return self._drag

    def _RevokeNotice(self):
        if self._noticeKey is not None:
            try:
                self._noticeKey.Revoke()
            except Exception:
                pass
        self._noticeKey = None

    def _OnStageReplaced(self):
        self._RevokeNotice()
        self._drag = None
        stage = self._dataModel.stage
        if stage:
            self._noticeKey = Tf.Notice.Register(
                Usd.Notice.ObjectsChanged, self._OnObjectsChanged, stage)
        self.Refresh()

    def _OnSelection(self, *args):
        self._drag = None
        self._refreshTimer.start()

    def _OnRangeChanged(self, *args):
        self._ShowTicks()

    def _OnObjectsChanged(self, notice, stage):
        try:
            resynced = notice.GetResyncedPaths()
            changed = notice.GetChangedInfoOnlyPaths()
            if (resynced or
                    any(path.GetPrimPath() in self._watched
                        for path in changed) or
                    animLayerModel.IsStackChange(changed)):
                self._refreshTimer.start()
        except RuntimeError:
            self._RevokeNotice()

    def Refresh(self):
        stage = self._dataModel.stage
        propPaths, primPaths = [], []
        if stage:
            selection = self._dataModel.selection
            try:
                propPaths = selection.getPropPaths()
                primPaths = selection.getPrimPaths()
            except Exception:
                propPaths, primPaths = [], []
        try:
            self._paths = timelineKeysModel.KeyedCurves(
                stage, propPaths, primPaths)
            self._frames = timelineKeysModel.KeyFrames(stage, self._paths)
        except Exception as error:
            self._paths, self._frames = [], []
            Tf.Warn("rigExecUsdview: could not read the selection's keys: %s"
                    % error)
        self._watched = timelineKeysModel.WatchedPrims(primPaths, self._paths)
        self._ShowTicks()

    def _Samples(self):
        return list(getattr(self._controller, "_timeSamples", None) or [])

    def _Span(self):
        slider = self._slider
        try:
            option = QtWidgets.QStyleOptionSlider()
            slider.initStyleOption(option)
            style = slider.style()
            groove = style.subControlRect(
                QtWidgets.QStyle.CC_Slider, option,
                QtWidgets.QStyle.SC_SliderGroove, slider)
            handle = style.subControlRect(
                QtWidgets.QStyle.CC_Slider, option,
                QtWidgets.QStyle.SC_SliderHandle, slider)
            half = 0.5 * handle.width()
            first = groove.x() + half
            last = groove.x() + groove.width() - half
            if last > first:
                return (first, last)
        except Exception:
            pass
        return (0.0, float(max(1, slider.width() - 1)))

    def PixelOfFrame(self, frame):
        samples = self._Samples()
        slot = timelineKeysModel.SlotOf(frame, samples)
        if slot is None:
            return None
        first, last = self._Span()
        return timelineKeysModel.PixelOf(slot, len(samples), first, last)

    def FrameAtPixel(self, pixel):
        samples = self._Samples()
        if not samples:
            return None
        first, last = self._Span()
        return samples[timelineKeysModel.SlotAt(
            pixel, len(samples), first, last)]

    def _Positions(self):
        positions = []
        for frame in self._frames:
            x = self.PixelOfFrame(frame)
            if x is not None:
                positions.append((frame, x))
        return positions

    def _HitRadius(self):
        count = len(self._Samples())
        first, last = self._Span()
        slot = (last - first) / float(count - 1) if count > 1 else MAX_HIT_PX
        return min(max(0.5 * slot, MIN_HIT_PX), MAX_HIT_PX)

    def Copying(self):
        return bool(self._drag) and self._dragCopy

    def _ShowTicks(self):
        source = (self._drag[0] if self._drag and not self._dragCopy
                  else None)
        ticks = []
        for frame, x in self._Positions():
            ticks.append((x, GHOST_COLOR if frame == source else KEY_COLOR))
        if self._drag and self._drag[1] != source:
            x = self.PixelOfFrame(self._drag[1])
            if x is not None:
                ticks.append((x, DRAG_COLOR))
        self._ticks.SetTicks(ticks)
        self._ticks.raise_()

    def eventFilter(self, watched, event):
        if watched is not self._slider or event is None:
            return False
        kind = event.type()
        if kind == QtCore.QEvent.Resize:
            self._ticks.Fit()
            self._ShowTicks()
            return False
        if kind == QtCore.QEvent.MouseButtonPress:
            if event.button() != QtCore.Qt.MiddleButton:
                return False
            frame = timelineKeysModel.HitFrame(
                event.pos().x(), self._Positions(), self._HitRadius())
            if frame is None:
                return False
            self._drag = (frame, frame)
            self._dragCopy = bool(event.modifiers() &
                                  QtCore.Qt.ShiftModifier)
            self._ShowTicks()
            return True
        if self._drag is None:
            return False
        if kind == QtCore.QEvent.MouseMove:
            target = self.FrameAtPixel(event.pos().x())
            if target is not None:
                self._drag = (self._drag[0], target)
                self._ShowTicks()
            return True
        if (kind == QtCore.QEvent.MouseButtonRelease and
                event.button() == QtCore.Qt.MiddleButton):
            source, target = self._drag
            copy = self._dragCopy
            self._drag = None
            self._dragCopy = False
            if copy:
                self.CopyKey(source, target)
            else:
                self.MoveKey(source, target)
            return True
        return False

    def CopyKey(self, source, target):
        return self.MoveKey(source, target, copy=True)

    def MoveKey(self, source, target, copy=False):
        stage = self._dataModel.stage
        moved = False
        verb = "copied" if copy else "moved"
        if stage and source != target:
            undoStack = self._undoStack() if callable(self._undoStack) else (
                self._undoStack)
            try:
                with editorExtension.DocumentEdit(self._api):
                    moved = timelineKeysModel.MoveKeys(
                        stage, self._paths, source, target, undoStack,
                        timelineKeysModel.COPY_LABEL if copy
                        else timelineKeysModel.MOVE_LABEL,
                        copy=copy) is not None
            except timelineKeysModel.Occupied as error:
                self._api.PrintStatus(
                    "Key not %s: frame %g already has a key."
                    % (verb, error.time))
            except (RuntimeError, ValueError, Tf.ErrorException) as error:
                self._api.PrintStatus("Key not %s: %s" % (verb, error))
        self.Refresh()
        if moved:
            self._api.UpdateViewport()
        return moved
