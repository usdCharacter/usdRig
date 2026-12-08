from pxr.Usdviewq.qt import QtCore, QtGui, QtWidgets

import mungLadder
import onionSkinModel as model


def _EventX(event):
    try:
        return event.position().x()
    except AttributeError:
        return event.pos().x()


def _EventGlobal(event):
    try:
        return event.globalPosition().toPoint()
    except AttributeError:
        return event.globalPos()


class _SpinMung(QtCore.QObject):
    """Press in a spin box's text and drag sideways to change it."""

    def __init__(self, spin):
        super(_SpinMung, self).__init__(spin)
        self._spin = spin
        self._mung = None
        self._origin = None
        spin.lineEdit().setCursor(QtCore.Qt.SizeHorCursor)
        spin.lineEdit().installEventFilter(self)

    def IsMunging(self):
        return self._mung is not None and self._mung.active

    def eventFilter(self, watched, event):
        kind = event.type()
        if kind == QtCore.QEvent.MouseButtonPress:
            if event.button() == QtCore.Qt.LeftButton:
                spin = self._spin
                self._origin = _EventX(event)
                self._mung = mungLadder.Mung(
                    spin.value(), lo=spin.minimum(), hi=spin.maximum(),
                    integer=True)
            return False
        if kind == QtCore.QEvent.MouseMove and self._mung is not None:
            if not (event.buttons() & QtCore.Qt.LeftButton):
                self._mung = None
                return False
            modifiers = event.modifiers()
            shift = bool(modifiers & QtCore.Qt.ShiftModifier)
            ctrl = bool(modifiers & QtCore.Qt.ControlModifier)
            value = self._mung.Move(_EventX(event) - self._origin, shift,
                                    ctrl)
            if value is None:
                return False
            self._spin.lineEdit().deselect()
            QtWidgets.QToolTip.showText(_EventGlobal(event),
                                        self._mung.Readout(shift, ctrl),
                                        self._spin)
            self._spin.setValue(int(value))
            return True
        if kind == QtCore.QEvent.MouseButtonRelease and \
                self._mung is not None:
            munged = self._mung.active
            self._mung = None
            if munged:
                QtWidgets.QToolTip.hideText()
                return True
            return False
        if kind == QtCore.QEvent.KeyPress and self.IsMunging() and \
                event.key() == QtCore.Qt.Key_Escape:
            self._spin.setValue(int(self._mung.base))
            self._mung = None
            QtWidgets.QToolTip.hideText()
            return True
        return False


class _ColorButton(QtWidgets.QPushButton):

    def __init__(self, settings, field, parent=None):
        super(_ColorButton, self).__init__(parent)
        self._settings = settings
        self._field = field
        self.setFixedSize(48, 22)
        self.clicked.connect(self._Pick)
        self.Refresh()

    def Refresh(self):
        color = QtGui.QColor.fromRgbF(*getattr(self._settings, self._field))
        self.setStyleSheet(
            "background-color: %s; border: 1px solid #222;" % color.name())

    def _Pick(self):
        current = QtGui.QColor.fromRgbF(
            *getattr(self._settings, self._field))
        picked = QtWidgets.QColorDialog.getColor(current, self)
        if picked.isValid():
            setattr(self._settings, self._field,
                    (picked.redF(), picked.greenF(), picked.blueF()))


class OnionSkinPanel(QtWidgets.QDialog):

    def __init__(self, settings, parent=None):
        super(OnionSkinPanel, self).__init__(parent)
        self._settings = settings
        self._refreshing = False
        self.setWindowTitle("Onion Skin")
        self.setWindowFlags(self.windowFlags() | QtCore.Qt.Tool)

        form = QtWidgets.QFormLayout(self)
        self._enabled = QtWidgets.QCheckBox("Show ghosts")
        self._enabled.toggled.connect(
            lambda on: self._Set("enabled", on))
        form.addRow(self._enabled)

        self._spins = {}
        self._mungs = {}
        for field, label, low, high in (
                ("framesBefore", "Frames before", 0, model.MAX_FRAMES),
                ("framesAfter", "Frames after", 0, model.MAX_FRAMES),
                ("frameStep", "Frame step", 1, model.MAX_STEP)):
            spin = QtWidgets.QSpinBox()
            spin.setRange(low, high)
            spin.valueChanged.connect(
                lambda value, field=field: self._Set(field, value))
            self._spins[field] = spin
            self._mungs[field] = _SpinMung(spin)
            form.addRow(label, spin)

        self._opacity = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self._opacity.setRange(0, 100)
        self._opacity.valueChanged.connect(
            lambda value: self._Set("opacity", value / 100.0))
        form.addRow("Opacity", self._opacity)

        self._before = _ColorButton(settings, "beforeColor")
        self._after = _ColorButton(settings, "afterColor")
        form.addRow("Before color", self._before)
        form.addRow("After color", self._after)

        self._hide = QtWidgets.QCheckBox("Hide during playback")
        self._hide.toggled.connect(
            lambda on: self._Set("hideDuringPlayback", on))
        form.addRow(self._hide)

        self._trails = QtWidgets.QCheckBox("Show motion trails")
        self._trails.toggled.connect(lambda on: self._Set("trails", on))
        form.addRow(self._trails)

        self._wholeTimeline = QtWidgets.QCheckBox(
            "Trails span the whole timeline")
        self._wholeTimeline.toggled.connect(
            lambda on: self._Set("trailsWholeTimeline", on))
        form.addRow(self._wholeTimeline)

        settings.AddListener(self.Refresh)
        self.Refresh()

    def _Set(self, field, value):
        if not self._refreshing:
            setattr(self._settings, field, value)

    def Refresh(self):
        settings = self._settings
        self._refreshing = True
        try:
            self._enabled.setChecked(settings.enabled)
            for field, spin in self._spins.items():
                spin.setValue(getattr(settings, field))
            self._opacity.setValue(int(round(settings.opacity * 100)))
            self._hide.setChecked(settings.hideDuringPlayback)
            self._trails.setChecked(settings.trails)
            self._wholeTimeline.setChecked(settings.trailsWholeTimeline)
            self._wholeTimeline.setEnabled(settings.trails)
            self._before.Refresh()
            self._after.Refresh()
        finally:
            self._refreshing = False


def OpenOnionSkinPanel(usdviewApi, settings, existing=None):
    panel = existing
    if panel is None:
        panel = OnionSkinPanel(
            settings, getattr(usdviewApi, "qMainWindow", None))
    panel.show()
    panel.raise_()
    panel.activateWindow()
    return panel
