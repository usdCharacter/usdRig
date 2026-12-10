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
SELECTED_COLOR = QtGui.QColor(255, 230, 120)
BAND_COLOR = QtGui.QColor(255, 196, 64, 70)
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
        self._band = None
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

    def SetBand(self, band):
        if band != self._band:
            self._band = band
            self.update()

    def Band(self):
        return self._band

    def paintEvent(self, event):
        if not self._ticks and not self._band:
            return
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        height = max(1, self.height() - BAND_PX)
        if self._band:
            left, right = self._band
            painter.fillRect(QtCore.QRectF(left, 0, right - left, height),
                             BAND_COLOR)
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
        self._dragFrames = []
        self._range = None
        self._selecting = None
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

    def Selection(self):
        return self._range

    def SelectedFrames(self):
        return timelineKeysModel.SelectedFrames(self._frames, self._range)

    def ClearSelection(self):
        self._range = None
        self._selecting = None
        self._ShowTicks()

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
        self._range = None
        self._selecting = None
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

    def _Delta(self):
        return self._drag[1] - self._drag[0] if self._drag else 0.0

    def _ShowTicks(self):
        delta = self._Delta()
        moving = set(self._dragFrames) if self._drag else set()
        selected = set(self.SelectedFrames())
        ticks = []
        for frame, x in self._Positions():
            if frame in moving and delta and not self._dragCopy:
                color = GHOST_COLOR
            elif frame in selected:
                color = SELECTED_COLOR
            else:
                color = KEY_COLOR
            ticks.append((x, color))
        if delta:
            for frame in sorted(moving):
                x = self.PixelOfFrame(frame + delta)
                if x is not None:
                    ticks.append((x, DRAG_COLOR))
        self._ticks.SetTicks(ticks)
        self._ticks.SetBand(self._BandPixels(delta))
        self._ticks.raise_()

    def _BandPixels(self, delta):
        if not self._range:
            return None
        if not (self._drag and self._dragFrames and
                set(self._dragFrames) <= set(self.SelectedFrames())):
            delta = 0.0
        samples = self._Samples()
        if not samples:
            return None
        first, last = self._Span()
        half = (0.5 * (last - first) / float(len(samples) - 1)
                if len(samples) > 1 else MAX_HIT_PX)
        low, high = self._range[0] + delta, self._range[1] + delta
        if high < samples[0] or low > samples[-1]:
            return None
        left = self.PixelOfFrame(max(low, samples[0]))
        right = self.PixelOfFrame(min(high, samples[-1]))
        if left is None or right is None:
            return None
        return (left - half, right + half)

    def _Select(self, anchor, frame):
        if anchor is None or frame is None:
            return
        self._range = (min(anchor, frame), max(anchor, frame))
        self._ShowTicks()

    def eventFilter(self, watched, event):
        if watched is not self._slider or event is None:
            return False
        kind = event.type()
        if kind == QtCore.QEvent.Resize:
            self._ticks.Fit()
            self._ShowTicks()
            return False
        shift = bool(event.modifiers() & QtCore.Qt.ShiftModifier) if (
            kind in (QtCore.QEvent.MouseButtonPress,
                     QtCore.QEvent.MouseMove,
                     QtCore.QEvent.MouseButtonRelease)) else False
        if (kind == QtCore.QEvent.MouseButtonPress and
                event.button() == QtCore.Qt.LeftButton):
            if not shift:
                if self._range:
                    self.ClearSelection()
                return False
            frame = self.FrameAtPixel(event.pos().x())
            if frame is None:
                return False
            self._selecting = frame
            self._Select(frame, frame)
            return True
        if self._selecting is not None:
            if kind == QtCore.QEvent.MouseMove:
                self._Select(self._selecting,
                             self.FrameAtPixel(event.pos().x()))
                return True
            if (kind == QtCore.QEvent.MouseButtonRelease and
                    event.button() == QtCore.Qt.LeftButton):
                self._Select(self._selecting,
                             self.FrameAtPixel(event.pos().x()))
                self._selecting = None
                return True
        if kind == QtCore.QEvent.MouseButtonPress:
            if event.button() != QtCore.Qt.MiddleButton:
                return False
            pressed = self.FrameAtPixel(event.pos().x())
            selected = self.SelectedFrames()
            if (selected and pressed is not None and
                    self._range[0] <= pressed <= self._range[1]):
                self._drag = (pressed, pressed)
                self._dragFrames = selected
            else:
                frame = timelineKeysModel.HitFrame(
                    event.pos().x(), self._Positions(), self._HitRadius())
                if frame is None:
                    return False
                self._drag = (frame, frame)
                self._dragFrames = [frame]
            self._dragCopy = shift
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
            frames = list(self._dragFrames)
            copy = self._dragCopy
            ranged = bool(self._range) and set(frames) <= set(
                self.SelectedFrames()) and len(frames) > 0
            self._drag = None
            self._dragCopy = False
            self._dragFrames = []
            delta = target - source
            if self.MoveFrames(frames, delta, copy) and ranged:
                self._range = (self._range[0] + delta, self._range[1] + delta)
                self._ShowTicks()
            return True
        return False

    def CopyKey(self, source, target):
        return self.MoveKey(source, target, copy=True)

    def MoveKey(self, source, target, copy=False):
        return self.MoveFrames([source], target - source, copy)

    def MoveFrames(self, frames, delta, copy=False):
        stage = self._dataModel.stage
        moved = False
        verb = "copied" if copy else "moved"
        if stage and frames and delta:
            undoStack = self._undoStack() if callable(self._undoStack) else (
                self._undoStack)
            try:
                with editorExtension.DocumentEdit(self._api):
                    moved = timelineKeysModel.MoveKeysBy(
                        stage, self._paths, frames, delta, undoStack,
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
