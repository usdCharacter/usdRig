from pxr import Tf
from pxr.Usdviewq.qt import QtCore, QtGui, QtWidgets

import outlinerReparentModel as model

_INSTALLED_ATTR = "_rigExecOutlinerReparent"
_SCROLL_MARGIN = 18
_EDGE = 0.25
INTO = "into"
BEFORE = "before"
AFTER = "after"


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
        self._line = QtWidgets.QRubberBand(
            QtWidgets.QRubberBand.Line, tree.viewport())
        self.respectPrimOrder = True
        self._controller = None
        self._baseChildren = None
        tree.viewport().installEventFilter(self)
        tree.installEventFilter(self)

    def AttachOrdering(self, controller):
        self._controller = controller
        self._baseChildren = controller._getFilteredChildren

        def children(prim):
            return model.DisplayOrder(prim, self._baseChildren(prim),
                                      self.respectPrimOrder)
        controller._getFilteredChildren = children

    def SetRespectPrimOrder(self, respect):
        respect = bool(respect)
        if respect == self.respectPrimOrder:
            return
        self.respectPrimOrder = respect
        reset = getattr(self._controller, "_resetPrimView", None)
        if reset is not None:
            reset()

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
            return model.ROOT, None, INTO
        path = self._PrimPath(item)
        rect = self._tree.visualItemRect(item)
        offset = (pos.y() - rect.top()) / float(max(1, rect.height()))
        zone = INTO
        if path is not None and path != model.ROOT:
            if offset < _EDGE:
                zone = BEFORE
            elif offset > 1.0 - _EDGE:
                zone = AFTER
        return path, item, zone

    def _Plan(self, target, zone):
        if target is None:
            return None, "Not a prim"
        stage = self._Stage()
        if zone == INTO:
            moves, reason = model.Check(stage, self._paths, target)
            return ((INTO, target, None, moves) if moves else None), reason
        parentPath = target.GetParentPath()
        plan, reason = model.CheckReorder(
            stage, self._paths, parentPath, target.name, zone == AFTER)
        if plan is None:
            return None, reason
        return (zone, parentPath, target.name, plan[0]), ""

    def _Describe(self, plan):
        zone, parentPath, anchor, moves = plan
        if zone == INTO:
            return model.Label(moves, parentPath)
        return model.ReorderLabel(self._paths, anchor, zone == AFTER)

    def _Update(self, pos):
        viewport = self._tree.viewport()
        bar = self._tree.verticalScrollBar()
        if pos.y() < _SCROLL_MARGIN:
            bar.setValue(bar.value() - bar.singleStep())
        elif pos.y() > viewport.height() - _SCROLL_MARGIN:
            bar.setValue(bar.value() + bar.singleStep())
        target, item, zone = self._TargetAt(pos)
        plan, reason = self._Plan(target, zone)
        self._target = plan
        if item is not None:
            rect = self._tree.visualItemRect(item)
            rect.setLeft(0)
            rect.setRight(viewport.width() - 1)
        else:
            rect = QtCore.QRect(0, max(0, viewport.height() - 4),
                                viewport.width(), 4)
        if plan is not None and zone != INTO:
            y = rect.top() if zone == BEFORE else rect.bottom()
            self._line.setGeometry(QtCore.QRect(
                rect.left(), max(0, y - 1), rect.width(), 3))
            self._line.setVisible(True)
            self._band.hide()
        else:
            self._band.setGeometry(rect)
            self._band.setVisible(plan is not None)
            self._line.hide()
        viewport.setCursor(QtCore.Qt.DragMoveCursor if plan is not None
                           else QtCore.Qt.ForbiddenCursor)
        self._Status(self._Describe(plan) if plan is not None else reason)

    def _End(self, apply):
        target, paths = self._target, self._paths
        dragging = self._dragging
        self._pressPos = None
        self._paths = []
        self._dragging = False
        self._target = None
        self._band.hide()
        self._line.hide()
        self._tree.viewport().unsetCursor()
        if not (apply and dragging and target is not None):
            return
        zone, parentPath, anchor, _moves = target
        warning = ""
        try:
            if zone == INTO:
                done, problem = model.Reparent(
                    self._Stage(), paths, parentPath, self._undoStack)
            else:
                done, problem, warning = model.Reorder(
                    self._Stage(), paths, parentPath, anchor, zone == AFTER,
                    self._undoStack)
        except Exception as error:
            self._Status("Move failed: %s" % error)
            return
        if warning:
            Tf.Warn("rigExecUsdview: %s" % warning)
            self._Status(warning)
        elif problem:
            self._Status(problem)
        elif zone == INTO and done:
            self._Status(model.Label(done, parentPath))
        elif zone != INTO:
            self._Status(model.ReorderLabel(paths, anchor, zone == AFTER))
        moved = dict(done)
        kept = [moved.get(p, p) for p in model.TopLevel(paths)]
        if kept:
            QtCore.QTimer.singleShot(0, lambda: self._Select(kept))

    def _Select(self, paths, tries=40):
        controller = getattr(self._api, "_UsdviewApi__appController", None)
        try:
            for path in paths:
                controller._getItemAtPath(path)
        except Exception:
            if tries > 0:
                QtCore.QTimer.singleShot(
                    50, lambda: self._Select(paths, tries - 1))
            return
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
    if hasattr(controller, "_getFilteredChildren"):
        handler.AttachOrdering(controller)
    menu = getattr(controller._ui, "menuShow", None)
    if menu is not None:
        actionType = getattr(QtGui, "QAction", None) or QtWidgets.QAction
        action = actionType("Respect primOrder", menu)
        action.setCheckable(True)
        action.setChecked(handler.respectPrimOrder)
        action.setToolTip("Order children by their primOrder metadata")
        action.toggled.connect(handler.SetRespectPrimOrder)
        menu.addAction(action)
        handler.orderAction = action
    return handler
