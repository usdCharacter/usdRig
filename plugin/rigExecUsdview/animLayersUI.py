#
# RigExec usdview plugin: the Animation Layers panel.
#
# A rig's animation layer stack, top layer first: name and colour, mute,
# solo, lock, blend mode and influence per layer, the active layer
# selected, and the buttons that add, duplicate, delete, reorder and merge
# layers. Keys set in the avar editor or with the gizmo land on a layer
# (the active one, or the one already animating the channel when "Key
# the layer already animating" is ticked), and RigExec blends the layers
# live. The rig is the one the selection is in, else the first rig on the
# stage.
#
# The rules live in animLayerModel and animLayerMath, which import no Qt.
# Every edit here is one step on the shared undo stack.
#
# Scrubbing a layer's influence previews in Hydra and commits once, later
# (animLayerScrub); every other edit here is a single change, queued for
# the next event-loop turn.
#
from pxr.Usdviewq.qt import QtCore, QtGui, QtWidgets

import animLayerMath as alm
import animLayerModel as model
import animLayerScrub
import gizmoPreview


_KEY_ROLE = QtCore.Qt.UserRole + 1
_COL_NAME, _COL_MUTE, _COL_SOLO, _COL_LOCK, _COL_BLEND, _COL_INFLUENCE = \
    range(6)
_BLEND_LABELS = ((alm.BLEND_REPLACE, "Replace"), (alm.BLEND_COMBINE,
                                                  "Combine"))


class AnimLayersPanel(QtWidgets.QDialog):
    """The panel window. One per usdview session."""

    _instance = None

    @classmethod
    def GetInstance(cls, usdviewApi, restructure=None, undoStack=None):
        if cls._instance is None:
            cls._instance = AnimLayersPanel(usdviewApi, restructure,
                                            undoStack=undoStack)
        elif undoStack is not None:
            cls._instance._SetUndo(undoStack)
        return cls._instance

    def __init__(self, usdviewApi, restructure=None, parent=None,
                 undoStack=None):
        super(AnimLayersPanel, self).__init__(parent)
        self._api = usdviewApi
        # Kept for the menu's call; layers are prims under the rig now, so
        # no sublayer edit needs the container's help.
        self._restructure = restructure
        self._undo = None
        self._flushingUndo = set()
        self._rebuilding = False
        self._rebuildQueued = False
        self._scrub = animLayerScrub.InfluenceScrub(
            push=lambda pending, stage: gizmoPreview.Push(
                pending, session=self._api, stage=stage),
            end=lambda stage, publish: gizmoPreview.End(
                session=self._api, stage=stage, publish=publish),
            republish=lambda: gizmoPreview.Republish(session=self._api),
            schedule=lambda ms, callback: QtCore.QTimer.singleShot(
                ms, callback))
        gizmoPreview.AddListener(self._scrub.OnPreview)

        self.setWindowTitle("Animation Layers")
        self.resize(560, 420)
        layout = QtWidgets.QVBoxLayout(self)

        self._create = QtWidgets.QPushButton("Create Animation Layers")
        self._create.setToolTip(
            "Add a layer stack to the selected rig. Keys you set from then "
            "on land on a layer, and the rig blends the layers live.")
        self._create.clicked.connect(self._OnCreate)
        layout.addWidget(self._create)

        self._table = QtWidgets.QTableWidget(0, 6)
        self._table.setHorizontalHeaderLabels(
            ["Layer", "Mute", "Solo", "Lock", "Blend", "Influence"])
        self._table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self._table.setSelectionMode(
            QtWidgets.QAbstractItemView.SingleSelection)
        self._table.verticalHeader().setVisible(False)
        header = self._table.horizontalHeader()
        header.setSectionResizeMode(_COL_NAME, QtWidgets.QHeaderView.Stretch)
        self._table.itemChanged.connect(self._OnItemChanged)
        self._table.itemSelectionChanged.connect(self._OnSelectionChanged)
        layout.addWidget(self._table, 1)

        self._keyAnimating = QtWidgets.QCheckBox(
            "Key the layer already animating a channel")
        self._keyAnimating.setToolTip(
            "Ticked: a key goes to the layer that already animates the "
            "channel (the active layer when several do and it is one of "
            "them, else the topmost unlocked one). Unticked: every key "
            "goes to the active layer.")
        self._keyAnimating.toggled.connect(self._OnKeyAnimating)
        layout.addWidget(self._keyAnimating)

        row = QtWidgets.QHBoxLayout()
        self._buttons = []
        for label, slot, tip in (
                ("Add", self._OnAdd, "A new layer above the active one."),
                ("Duplicate", self._OnDuplicate,
                 "A copy of the active layer, above it."),
                ("Delete", self._OnDelete, "Remove the active layer."),
                ("Up", lambda: self._OnMove(1), "Move the layer up."),
                ("Down", lambda: self._OnMove(-1), "Move the layer down."),
                ("Merge Down", self._OnMergeDown,
                 "Bake the active layer into the one below, frame by "
                 "frame."),
                ("Color...", self._OnColor, "Pick the layer's colour.")):
            button = QtWidgets.QPushButton(label)
            button.setToolTip(tip)
            button.clicked.connect(slot)
            row.addWidget(button)
            self._buttons.append(button)
        layout.addLayout(row)

        row = QtWidgets.QHBoxLayout()
        keyInfluence = QtWidgets.QPushButton("Key Influence")
        keyInfluence.setToolTip(
            "Key the active layer's influence at the current frame, so it "
            "can rise and fall over the shot.")
        keyInfluence.clicked.connect(self._OnKeyInfluence)
        row.addWidget(keyInfluence)
        clearInfluence = QtWidgets.QPushButton("Clear Influence Keys")
        clearInfluence.setToolTip(
            "Drop the active layer's influence keys, keeping its value at "
            "the current frame.")
        clearInfluence.clicked.connect(self._OnClearInfluence)
        row.addWidget(clearInfluence)
        export = QtWidgets.QPushButton("Export...")
        export.setToolTip(
            "Write the stack to a .usda file. Sublayer it into a shot to "
            "bring the stack back.")
        export.clicked.connect(self._OnExport)
        row.addWidget(export)
        row.addStretch(1)
        self._buttons.extend([keyInfluence, clearInfluence, export])
        layout.addLayout(row)

        self._status = QtWidgets.QLabel("")
        self._status.setWordWrap(True)
        layout.addWidget(self._status)

        self._SetUndo(undoStack)
        self._api.dataModel.signalStageReplaced.connect(self._QueueRebuild)
        self._api.dataModel.selection.signalPrimSelectionChanged.connect(
            self._QueueRebuild)
        self._api.dataModel.currentFrameChanged.connect(self._QueueRebuild)
        application = QtWidgets.QApplication.instance()
        if application is not None:
            application.aboutToQuit.connect(self.FlushPendingCommit)
        self.Rebuild()

    # -- wiring ------------------------------------------------------

    def _SetUndo(self, undoStack):
        if self._undo is not None:
            self._undo.RemoveListener(self._QueueRebuild)
        self._undo = undoStack
        self._scrub.SetUndo(undoStack)
        if undoStack is not None:
            # Undo and redo restore whole layers; redraw from them.
            undoStack.AddListener(self._QueueRebuild)
            # And commit a pending influence scrub first, so it is the
            # step an undo takes back. A host's stack may not offer it.
            addFlusher = getattr(undoStack, "AddFlusher", None)
            if (addFlusher is not None
                    and id(undoStack) not in self._flushingUndo):
                self._flushingUndo.add(id(undoStack))
                addFlusher(_FlushOpenPanel)

    def FlushPendingCommit(self):
        """Commit a pending influence scrub now. True if one was waiting."""
        if not self._scrub.HasPending():
            return False
        result = self._scrub.Flush()
        if result is not True and result is not None:
            self._status.setText("Influence not set: %s" % result)
        return True

    def _QueueRebuild(self, *args):
        """Rebuild once the event loop turns, never inline from a widget
        signal (see layerStackUI._QueueRebuild)."""
        if self._rebuildQueued:
            return
        self._rebuildQueued = True
        QtCore.QTimer.singleShot(0, self._QueuedRebuild)

    def _QueuedRebuild(self):
        self._rebuildQueued = False
        if AnimLayersPanel._instance is self:
            self.Rebuild()

    def closeEvent(self, event):
        self.FlushPendingCommit()
        gizmoPreview.RemoveListener(self._scrub.OnPreview)
        self._SetUndo(None)
        for signal in (self._api.dataModel.signalStageReplaced,
                       self._api.dataModel.selection
                       .signalPrimSelectionChanged,
                       self._api.dataModel.currentFrameChanged):
            try:
                signal.disconnect(self._QueueRebuild)
            except (RuntimeError, TypeError):
                pass
        AnimLayersPanel._instance = None
        super(AnimLayersPanel, self).closeEvent(event)

    def _RigPath(self):
        """The rig the panel shows: the selection's, else the first."""
        stage = self._api.stage
        if stage is None:
            return None
        for prim in self._api.dataModel.selection.getPrims():
            root = model.RigRootOf(prim)
            if root is not None:
                return root.GetPath()
        roots = model.RigRoots(stage)
        withStack = [r for r in roots if r.GetChild(model.SCOPE_NAME)]
        chosen = (withStack or roots or [None])[0]
        return chosen.GetPath() if chosen is not None else None

    def _Stack(self):
        rigPath = self._RigPath()
        if rigPath is None:
            return None
        return model.Find(self._api.stage, rigPath)

    def _Time(self):
        frame = getattr(self._api.dataModel, "currentFrame", None)
        if frame is None:
            return None
        return frame.GetValue() if hasattr(frame, "GetValue") else \
            float(frame)

    # -- build -------------------------------------------------------

    def Rebuild(self, *args):
        # A rebuild replaces the spin box being scrubbed, and follows a
        # frame, selection or stage change: the scrub is over.
        self.FlushPendingCommit()
        stack = self._Stack()
        self._rebuilding = True
        try:
            self._table.setRowCount(0)
            self._create.setVisible(stack is None)
            self._create.setEnabled(self._RigPath() is not None)
            for widget in [self._table, self._keyAnimating] + self._buttons:
                widget.setEnabled(stack is not None)
            if stack is None:
                self._status.setText(
                    "No animation layers on this rig. Keys go to the "
                    "edit target as usual." if self._RigPath() is not None
                    else "No rig on this stage.")
                return
            layers = list(reversed(stack.Layers()))     # top first
            active = stack.ActiveKey()
            audible = dict(zip([l.key for l in reversed(layers)],
                               alm.Audible(list(reversed(layers)))))
            self._table.setRowCount(len(layers))
            for row, layer in enumerate(layers):
                self._FillRow(row, layer, audible[layer.key])
                if layer.key == active:
                    self._table.selectRow(row)
            self._keyAnimating.setChecked(stack.KeyAnimatingLayer())
            self._status.setText(self._StatusText(stack, layers, active))
        finally:
            self._rebuilding = False

    def _StatusText(self, stack, layers, active):
        name = next((l.name for l in layers if l.key == active), "")
        return "Keys go to %s." % (
            "the layer already animating the channel, else %r" % name
            if stack.KeyAnimatingLayer() else repr(name))

    def _FillRow(self, row, layer, audible):
        item = QtWidgets.QTableWidgetItem(layer.name)
        item.setData(_KEY_ROLE, layer.key)
        item.setFlags(QtCore.Qt.ItemIsEnabled | QtCore.Qt.ItemIsSelectable |
                      QtCore.Qt.ItemIsEditable)
        pixmap = QtGui.QPixmap(12, 12)
        pixmap.fill(QtGui.QColor(layer.color))
        item.setIcon(QtGui.QIcon(pixmap))
        if not audible:
            item.setForeground(QtGui.QBrush(QtGui.QColor(128, 128, 128)))
        item.setToolTip(str(layer.path))
        self._table.setItem(row, _COL_NAME, item)
        for column, value in ((_COL_MUTE, layer.mute),
                              (_COL_SOLO, layer.solo),
                              (_COL_LOCK, layer.lock)):
            check = QtWidgets.QTableWidgetItem()
            check.setData(_KEY_ROLE, layer.key)
            check.setFlags(QtCore.Qt.ItemIsEnabled |
                           QtCore.Qt.ItemIsSelectable |
                           QtCore.Qt.ItemIsUserCheckable)
            check.setCheckState(QtCore.Qt.Checked if value
                                else QtCore.Qt.Unchecked)
            self._table.setItem(row, column, check)

        blend = QtWidgets.QComboBox()
        for value, label in _BLEND_LABELS:
            blend.addItem(label, value)
        blend.setCurrentIndex([v for v, _ in _BLEND_LABELS].index(
            layer.blend) if layer.blend in alm.BLEND_MODES else 0)
        blend.currentIndexChanged.connect(
            lambda _i, key=layer.key, combo=blend: self._Later(
                "Set blend mode", lambda s: s.SetLayerSettings(
                    key, blend=combo.currentData())))
        self._table.setCellWidget(row, _COL_BLEND, blend)

        influence = QtWidgets.QDoubleSpinBox()
        influence.setRange(0.0, 1.0)
        influence.setSingleStep(0.05)
        influence.setDecimals(3)
        keyed = layer.InfluenceAnimated()
        time = self._Time()
        influence.setValue(layer.Influence(time if keyed else None))
        influence.setKeyboardTracking(False)
        if keyed:
            # A keyed influence is edited at the current frame, as a key.
            influence.setToolTip("Keyed: a change keys the current frame.")
            influence.setPrefix("\u25c6 ")
        # Each change previews in the viewport; the stage gets the last
        # one when the changes stop, or when the box loses focus.
        influence.valueChanged.connect(
            lambda value, key=layer.key, keyed=keyed: self._OnInfluence(
                key, value, keyed))
        influence.editingFinished.connect(self.FlushPendingCommit)
        self._table.setCellWidget(row, _COL_INFLUENCE, influence)

    def _OnInfluence(self, key, value, keyed):
        if self._rebuilding:
            return
        stack = self._Stack()
        if stack is None:
            return
        try:
            stack.Layer(key)
        except KeyError:
            return
        self._scrub.Set(stack, key, value, self._Time() if keyed else None)

    # -- edits -------------------------------------------------------

    def _Later(self, label, change):
        """Run a stack edit once the event loop turns: an edit rebuilds
        the table, which must not happen inside the signal of a widget in
        it."""
        if self._rebuilding:
            return
        QtCore.QTimer.singleShot(0, lambda: self._Edit(label, change))

    def _Edit(self, label, change):
        self.FlushPendingCommit()
        stack = self._Stack()
        if stack is None:
            return None
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            with model.Recording(stack, self._undo, label):
                return change(stack)
        except (ValueError, KeyError, alm.KeyBlocked,
                alm.LayerLocked) as error:
            self._status.setText(str(error))
            return None
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
            self._QueueRebuild()

    def _ActiveKey(self):
        stack = self._Stack()
        return stack.ActiveKey() if stack is not None else ""

    def _OnCreate(self):
        self.FlushPendingCommit()
        stage = self._api.stage
        rigPath = self._RigPath()
        if stage is None or rigPath is None:
            return
        with model.Recording(None, self._undo, "Create animation layers",
                             stage=stage, rigPath=rigPath):
            model.Create(stage, rigPath)
        self._QueueRebuild()

    def _OnSelectionChanged(self):
        if self._rebuilding:
            return
        items = self._table.selectedItems()
        if not items:
            return
        key = self._table.item(items[0].row(), _COL_NAME).data(_KEY_ROLE)
        self.FlushPendingCommit()
        stack = self._Stack()
        if stack is not None and key != stack.ActiveKey():
            # Which layer is active is panel state, not an edit: it changes
            # no value on the stage, so it does not go on the undo stack.
            stack.SetActive(key)
            self._status.setText(self._StatusText(
                stack, stack.Layers(), key))

    def _OnItemChanged(self, item):
        if self._rebuilding:
            return
        key = item.data(_KEY_ROLE)
        column = item.column()
        if column == _COL_NAME:
            name = item.text().strip()
            if name:
                self._Later("Rename layer", lambda s: s.SetLayerSettings(
                    key, name=name))
            return
        flag = {_COL_MUTE: "mute", _COL_SOLO: "solo",
                _COL_LOCK: "lock"}.get(column)
        if flag is None:
            return
        on = item.checkState() == QtCore.Qt.Checked
        self._Later("%s layer" % ("Un" + flag if not on else
                                  flag.capitalize()),
                    lambda s: s.SetLayerSettings(key, **{flag: on}))

    def _OnKeyAnimating(self, on):
        if self._rebuilding:
            return
        self.FlushPendingCommit()
        stack = self._Stack()
        if stack is not None:
            stack.SetKeyAnimatingLayer(on)
            self._status.setText(self._StatusText(
                stack, stack.Layers(), stack.ActiveKey()))

    def _OnAdd(self):
        active = self._ActiveKey()
        self._Later("Add animation layer",
                    lambda s: s.AddLayer(above=active))

    def _OnDuplicate(self):
        active = self._ActiveKey()
        self._Later("Duplicate animation layer",
                    lambda s: s.DuplicateLayer(active))

    def _OnDelete(self):
        active = self._ActiveKey()
        self._Later("Delete animation layer",
                    lambda s: s.RemoveLayer(active))

    def _OnMove(self, delta):
        active = self._ActiveKey()
        self._Later("Move animation layer",
                    lambda s: s.MoveLayer(active, delta))

    def _OnMergeDown(self):
        active = self._ActiveKey()
        self._Later("Merge animation layer down",
                    lambda s: s.MergeDown(active))

    def _OnColor(self):
        stack = self._Stack()
        if stack is None:
            return
        key = stack.ActiveKey()
        color = QtWidgets.QColorDialog.getColor(
            QtGui.QColor(stack.Layer(key).color), self, "Layer Colour")
        if color.isValid():
            self._Later("Set layer colour", lambda s: s.SetLayerSettings(
                key, color=color.name()))

    def _OnKeyInfluence(self):
        # The value keyed is the one on the stage, so a scrub lands first.
        self.FlushPendingCommit()
        stack = self._Stack()
        time = self._Time()
        if stack is None or time is None:
            return
        key = stack.ActiveKey()
        value = stack.Layer(key).Influence(time)
        self._Later("Key influence",
                    lambda s: s.SetInfluence(key, value, time))

    def _OnClearInfluence(self):
        active = self._ActiveKey()
        time = self._Time()
        self._Later("Clear influence keys",
                    lambda s: s.ClearInfluenceKeys(active, time))

    def _OnExport(self):
        self.FlushPendingCommit()
        stack = self._Stack()
        if stack is None:
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Export Animation Layers", "animLayers.usda",
            "USD (*.usda)")
        if not path:
            return
        try:
            stack.Export(path)
        except ValueError as error:
            self._status.setText(str(error))
            return
        self._status.setText("Wrote %s." % path)


def _FlushOpenPanel():
    """Undo-stack flusher: the open panel's pending scrub, if any."""
    panel = AnimLayersPanel._instance
    if panel is not None:
        panel.FlushPendingCommit()


def OpenAnimLayersPanel(usdviewApi, restructure=None, undoStack=None):
    panel = AnimLayersPanel.GetInstance(usdviewApi, restructure, undoStack)
    panel.Rebuild()
    panel.show()
    panel.raise_()
    panel.activateWindow()
    return panel
