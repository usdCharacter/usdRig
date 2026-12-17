"""
One application filter per usdview session: a mouse release that never
arrived must not leave a controller holding a press.
"""

from pxr.Usdviewq.qt import QtCore, QtWidgets

import sessionRegistry
import stageViewReady

_PRESS_TOOLS = (("gizmo", "CancelGesture"),
                ("hoverPicker", "CancelGesture"),
                ("touchPose", "CancelPress"))


class PressCancelFilter(QtCore.QObject):
    """Drops every in-flight press in one session when that session's
    window (or the application) deactivates.

    An APPLICATION filter, like HoverPickerHotkey and the gizmo's
    ViewportHotkeyFilter, because usdview never lets the stage view hold
    focus and the deactivation is not delivered to it. Gated per session:
    an application filter sees every window in the process.
    """

    def __init__(self, usdviewApi):
        super(PressCancelFilter, self).__init__()
        self._api = usdviewApi
        self._application = None
        self._live = True

    def Attach(self):
        if not self._live:
            return
        application = QtWidgets.QApplication.instance()
        if application is None:
            raise RuntimeError("press cancel needs QApplication")
        self._application = application
        application.installEventFilter(self)

    def Detach(self):
        self._live = False
        if self._application is not None:
            stageViewReady.IgnoreDeleted(
                lambda: self._application.removeEventFilter(self))
            self._application = None

    def _MainWindow(self):
        return getattr(self._api, "qMainWindow", None)

    def eventFilter(self, obj, event):
        try:
            if event.type() not in (QtCore.QEvent.WindowDeactivate,
                                    QtCore.QEvent.ApplicationDeactivate):
                return False
            if not sessionRegistry.SessionOfEvent(obj, self._MainWindow()):
                return False
            self.Cancel()
            return False
        except Exception:
            # An exception escaping an application-wide filter would
            # break every event in usdview, not just this one.
            return False

    def Cancel(self):
        """Drop every in-flight press in this session. Never raises."""
        if not self._live:
            return
        for tool, method in _PRESS_TOOLS:
            try:
                cancel = getattr(_Target(tool, self._api), method, None)
                if cancel is not None:
                    cancel()
            except Exception as error:
                stageViewReady._Warn(tool, "press cancel failed: %s" % error)


def _Target(tool, usdviewApi):
    """This session's controller for `tool`, or None. Never builds one."""
    if tool == "touchPose":
        import touchPoseUI
        return touchPoseUI.GetController(usdviewApi)
    return stageViewReady.Controller(usdviewApi, tool)


def InstallPressCancel(usdviewApi):
    """File this session's press-cancel filter. Idempotent per session."""
    return stageViewReady.Register(
        usdviewApi, "pressCancel",
        lambda: PressCancelFilter(usdviewApi),
        prepare=PressCancelFilter.Attach).controller
