from pxr.Usdviewq.qt import QtCore, QtGui, QtWidgets

import outlinerReparentModel as model

_INSTALLED_ATTR = "_rigExecOutlinerReparent"
_SCROLL_MARGIN = 18


class OutlinerReparent(QtCore.QObject):

    def __init__(self, usdviewApi, tree, undoStack):
        super(OutlinerReparent, self).__init__(tree)
        self._api = usdviewApi
        self._tree = tree
        self._undoStack = undoStack
        self._pressPos = None
        self._paths = []
        self._dragging = False
        self._target = None
        self._band = QtWidgets.QRubberBand(
            QtWidgets.QRubberBand.Rectangle, tree.viewport())
        tree.viewport().installEventFilter(self)
        tree.installEventFilter(self)

    def _Stage(self):
        return self._api.dataModel.stage

    def _PrimPath(self, item):
        prim = getattr(item, "prim", None)
        if prim is None or not prim.IsValid():
            return None
        return prim.GetPath()

    def _Status(self, text):
        window = getattr(self._api, "qMainWindow", None)
        bar = window.statusBar() if window is not None else None
        if bar is not None:
            bar.showMessage(text, 6000)

    def _Begin(self, pos):
        item = self._tree.itemAt(pos)
        path = self._PrimPath(item) if item is not None else None
        if path is None or path == model.ROOT:
            return False
        selected = []
        try:
            selected = list(self._api.dataModel.selection.getPrimPaths())
        except Exception:
            pass
        self._paths = selected if path in selected else [path]
        self._paths = [p for p in self._paths if p != model.ROOT]
        self._pressPos = QtCore.QPoint(pos)
        self._dragging = False
        self._target = None
        return True

    def _TargetAt(self, pos):
        item = self._tree.itemAt(pos)
        if item is None:
            return model.ROOT, None
        return self._PrimPath(item), item

    def _Update(self, pos):
        viewport = self._tree.viewport()
        bar = self._tree.verticalScrollBar()
        if pos.y() < _SCROLL_MARGIN:
            bar.setValue(bar.value() - bar.singleStep())
        elif pos.y() > viewport.height() - _SCROLL_MARGIN:
            bar.setValue(bar.value() + bar.singleStep())
        target, item = self._TargetAt(pos)
        moves, reason = ([], "Not a prim")
        if target is not None:
            moves, reason = model.Check(self._Stage(), self._paths, target)
        self._target = target if moves else None
        if item is not None:
            rect = self._tree.visualItemRect(item)
            rect.setLeft(0)
            rect.setRight(viewport.width() - 1)
        else:
            rect = QtCore.QRect(0, max(0, viewport.height() - 4),
                                viewport.width(), 4)
        self._band.setGeometry(rect)
        self._band.setVisible(bool(moves))
        viewport.setCursor(QtCore.Qt.DragMoveCursor if moves
                           else QtCore.Qt.ForbiddenCursor)
        self._Status(model.Label(moves, target) if moves else reason)

    def _End(self, apply):
        target, paths = self._target, self._paths
        dragging = self._dragging
        self._pressPos = None
        self._paths = []
        self._dragging = False
        self._target = None
        self._band.hide()
        self._tree.viewport().unsetCursor()
        if not (apply and dragging and target is not None):
            return
        try:
            done, problem = model.Reparent(
                self._Stage(), paths, target, self._undoStack)
        except Exception as error:
            self._Status("Move failed: %s" % error)
            return
        if problem:
            self._Status(problem)
        elif done:
            self._Status(model.Label(done, target))
        if done:
            QtCore.QTimer.singleShot(
                0, lambda: self._Select([new for _old, new in done]))

    def _Select(self, paths):
        try:
            selection = self._api.dataModel.selection
            stage = self._Stage()
            paths = [p for p in paths if stage.GetPrimAtPath(p)]
            if not paths:
                return
            selection.setPrimPath(paths[0])
            for path in paths[1:]:
                selection.addPrimPath(path)
        except Exception:
            pass

    def eventFilter(self, watched, event):
        kind = event.type()
        if watched is self._tree:
            if (kind == QtCore.QEvent.KeyPress and self._pressPos is not None
                    and event.key() == QtCore.Qt.Key_Escape):
                self._End(False)
                return True
            return False
        if kind == QtCore.QEvent.MouseButtonPress:
            if event.button() == QtCore.Qt.MiddleButton:
                return self._Begin(event.pos())
            if self._pressPos is not None:
                self._End(False)
                return True
            return False
        if self._pressPos is None:
            return False
        if kind == QtCore.QEvent.MouseMove:
            if not (event.buttons() & QtCore.Qt.MiddleButton):
                self._End(False)
                return False
            if not self._dragging:
                distance = (event.pos() - self._pressPos).manhattanLength()
                if distance < QtWidgets.QApplication.startDragDistance():
                    return True
                self._dragging = True
            self._Update(event.pos())
            return True
        if (kind == QtCore.QEvent.MouseButtonRelease and
                event.button() == QtCore.Qt.MiddleButton):
            self._End(True)
            return True
        return False


def Install(usdviewApi, undoStack):
    controller = getattr(usdviewApi, "_UsdviewApi__appController", None)
    tree = getattr(getattr(controller, "_ui", None), "primView", None)
    if tree is None:
        return None
    existing = getattr(tree, _INSTALLED_ATTR, None)
    if existing is not None:
        return existing
    handler = OutlinerReparent(usdviewApi, tree, undoStack)
    setattr(tree, _INSTALLED_ATTR, handler)
    return handler
