"""The Shape Editor's Shapes tab: what fires on a mesh, and one brush.

A debug tool, not a sculpting application: everything it does is
shapeSculptModel's, which is rigexec.shapes and rigexec.sculpt, and whatever
they refuse is shown in their words.
"""
import os
import time as clock

import numpy as np

try:
    from PySide6 import QtCore, QtGui, QtWidgets
except ImportError:
    from PySide2 import QtCore, QtGui, QtWidgets

from pxr import Gf, Usd, UsdGeom

import editorExtension
import gizmoScreen
import rigExecUndo
import shapeSculptModel as model
import stageViewReady

SAMPLE = "sample offsets"
WEIGHTS = "joint weights"
_PATH = QtCore.Qt.UserRole + 1

# The painted joint's weight, drawn as dots: one colour a fifth.
_HEAT = [QtGui.QColor(*c) for c in (
    (60, 90, 220), (50, 190, 200), (90, 200, 90), (235, 200, 60),
    (230, 70, 50))]


def _Container(usdviewApi):
    """The session's rigExecUsdview container, or None."""
    try:
        import rigExecUsdview
    except ImportError:
        return None
    return rigExecUsdview.ContainerFor(usdviewApi)


def SharedUndoStack(usdviewApi):
    """The session's undo stack, the one Ctrl+Z in the viewport walks."""
    container = _Container(usdviewApi)
    if container is not None:
        return container._UndoStack()
    return editorExtension.UndoStack(usdviewApi) or rigExecUndo.UndoStack()


class _BrushOverlay(QtWidgets.QWidget):
    """The brush's ring, and the painted joint's weights as dots."""

    def __init__(self, brush, parent):
        super(_BrushOverlay, self).__init__(parent)
        self._brush = brush
        self.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents, True)
        self.setAttribute(QtCore.Qt.WA_NoSystemBackground, True)
        self.setFocusPolicy(QtCore.Qt.NoFocus)

    def paintEvent(self, event):
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        try:
            for color, dots in self._brush.Dots():
                pen = QtGui.QPen(color, 4.0)
                pen.setCapStyle(QtCore.Qt.RoundCap)
                painter.setPen(pen)
                painter.drawPoints(
                    QtGui.QPolygonF([QtCore.QPointF(*p) for p in dots]))
            ring = self._brush.Ring()
            if ring is not None:
                painter.setBrush(QtCore.Qt.NoBrush)
                for color, width in ((QtGui.QColor(0, 0, 0, 160), 3.0),
                                     (QtGui.QColor(255, 255, 255), 1.2)):
                    painter.setPen(QtGui.QPen(color, width))
                    painter.drawEllipse(ring[0], ring[1], ring[1])
        finally:
            painter.end()


class _EscapeFilter(QtCore.QObject):
    """Esc drops the stroke. On the application, since usdview never lets
    the stage view hold the keyboard focus."""

    def eventFilter(self, obj, event):
        brush = self.parent()
        if event.type() == QtCore.QEvent.KeyPress and \
                event.key() == QtCore.Qt.Key_Escape and \
                brush.stroke is not None:
            brush.Cancel()
            return True
        return False


class ViewportBrush(QtCore.QObject):
    """Turns the left button in the stage view into the panel's brush.

    Installed while Paint is on. Alt keeps the camera, Ctrl inverts the
    brush, Esc drops the stroke, and a press beside the mesh goes on to
    usdview. Samples are taken as events arrive and drawn once the event
    queue is empty, so a slow rig drops pictures and not samples.
    """

    def __init__(self, panel):
        super(ViewportBrush, self).__init__(panel)
        self._panel = panel
        self._api = panel._api
        self.view = None
        self.overlay = None
        self.stroke = None
        self._pending = []
        self._began = 0.0
        self._press = None
        self._plane = None        # a dragging brush moves in it
        self._mouse = None
        self._pixels = None       # local units per physical pixel at the mesh
        self._field = None        # (points, normals, weights) to draw
        self._timer = QtCore.QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.timeout.connect(self.Flush)
        self._escape = _EscapeFilter(self)

    # -- installing ------------------------------------------------------

    def SetActive(self, on):
        if on and self.view is None:
            self.view = stageViewReady.StageView(self._api)
            if self.view is None:
                raise ValueError("usdview has no viewport to paint in")
            self.overlay = _BrushOverlay(self, self.view)
            self.overlay.setGeometry(self.view.rect())
            self.overlay.show()
            self.overlay.raise_()
            self.view.signalFrustumChanged.connect(self._Redraw)
            # A host that owns input calls HandleViewEvent itself.
            if not editorExtension.OwnsInput(self._api):
                self.view.installEventFilter(self)
                QtWidgets.QApplication.instance().installEventFilter(
                    self._escape)
        elif not on and self.view is not None:
            self.Cancel()
            try:
                self.view.signalFrustumChanged.disconnect(self._Redraw)
                self.view.removeEventFilter(self)
                self.overlay.hide()
                self.overlay.deleteLater()
            except RuntimeError:
                pass              # the view went first
            QtWidgets.QApplication.instance().removeEventFilter(self._escape)
            self.view = self.overlay = self._field = None

    def _Redraw(self, *unused):
        if self.overlay is not None:
            self.overlay.update()

    # -- the camera ------------------------------------------------------

    def _Camera(self):
        """(camera, viewport, mesh to world), all of this instant."""
        camera, _ = self.view.resolveCamera()
        prim = self._api.stage.GetPrimAtPath(self._panel.rigged.mesh)
        return camera, self.view.computeWindowViewport(), \
            UsdGeom.XformCache(self._panel.Time()).GetLocalToWorldTransform(
                prim)

    def _Physical(self, position):
        ratio = float(self.view.devicePixelRatioF())
        return position.x() * ratio, position.y() * ratio

    def _Ray(self, position):
        """The mouse's ray in the mesh's space: (origin, unit direction)."""
        camera, viewport, world = self._Camera()
        ray = gizmoScreen._PickRay(camera, viewport, self._Physical(position))
        inverse = world.GetInverse()
        return Gf.Vec3f(inverse.Transform(Gf.Vec3d(ray.startPoint))), \
            Gf.Vec3f(inverse.TransformDir(
                Gf.Vec3d(ray.direction)).GetNormalized())

    # -- a stroke --------------------------------------------------------

    def Begin(self, position, invert=False):
        """Starts a stroke at a stage view position. False beside the mesh."""
        stroke, brush, axis, info = self._panel.MakeStroke()
        if invert:
            brush.invert = not brush.invert
        stroke.Begin(brush, axis)
        self.stroke = stroke
        self._pending = []
        self._began = clock.perf_counter()
        self._press = position
        self._plane = None
        self._amount = bool(info.get("uses_amount"))
        if not self._Sample(position):
            self.Cancel()
            return False
        if info.get("drags"):
            hit = Gf.Vec3f(*self._pending[0].position)
            self._plane = hit, self._Ray(position)[1]
        self._timer.start(0)
        return True

    def _Sample(self, position):
        from rigexec import sculpt
        origin, direction = self._Ray(position)
        normal = Gf.Vec3f(0)
        if self._plane is not None:
            hit, facing = self._plane
            slope = Gf.Dot(direction, facing)
            if abs(slope) < 1e-6:
                return False
            at = origin + direction * (Gf.Dot(hit - origin, facing) / slope)
        else:
            found = self.stroke.surface.raycast(origin, direction)
            if found is None:
                return False
            at, normal = found["position"], found["normal"]
            self._Measure(Gf.Vec3f(*at))
        self._pending.append(sculpt.Sample(
            tuple(at), normal=tuple(normal), view=tuple(direction),
            time=clock.perf_counter() - self._began,
            amount=(position.x() - self._press.x()) / 200.0
            if self._amount else 0.0))
        return True

    def Move(self, position):
        if self.stroke is not None and self._Sample(position) and \
                not self._timer.isActive():
            self._timer.start(0)

    def Flush(self):
        """Plays the samples that are waiting and shows the result."""
        if self.stroke is None or not self._pending:
            return
        pending, self._pending = self._pending, []
        try:
            self.stroke.Dab(pending)
            self.stroke.Preview()
        except Exception as error:
            self.Cancel()
            self._panel.Say(error)
            return
        self.ShowField(self.stroke)

    def End(self):
        """Finishes the stroke: one undo step, and the record to dump."""
        stroke, pending = self.stroke, self._pending
        self.stroke, self._pending = None, []
        if stroke is None:
            return
        self._timer.stop()
        try:
            if pending:
                stroke.Dab(pending)
            report = stroke.End(self._panel.undo)
        except Exception as error:
            self._panel.Say(error)
            return
        self.ShowField(stroke)
        self._panel.Finished(stroke, report)

    def Cancel(self):
        stroke, self.stroke = self.stroke, None
        self._timer.stop()
        self._pending = []
        if stroke is not None:
            stroke.Cancel()

    # -- events ----------------------------------------------------------

    def eventFilter(self, obj, event):
        return self.HandleViewEvent(event)

    def HandleViewEvent(self, event):
        """One event of the stage view; True when the brush took it."""
        kind = event.type()
        if kind == QtCore.QEvent.Resize:
            self.overlay.setGeometry(self.view.rect())
        elif kind in (QtCore.QEvent.Leave, QtCore.QEvent.HoverLeave):
            self._mouse = None
            self._Redraw()
        elif kind in (QtCore.QEvent.MouseMove, QtCore.QEvent.HoverMove):
            self._mouse = _Position(event)
            self._Redraw()
            if self.stroke is not None:
                if kind == QtCore.QEvent.MouseMove:
                    self.Move(self._mouse)
                return True
        elif kind == QtCore.QEvent.MouseButtonPress:
            if self.stroke is not None:
                return True
            if event.button() != QtCore.Qt.LeftButton or \
                    event.modifiers() & (QtCore.Qt.AltModifier |
                                         QtCore.Qt.MetaModifier):
                return False
            try:
                return self.Begin(
                    _Position(event),
                    bool(event.modifiers() & QtCore.Qt.ControlModifier))
            except Exception as error:
                # The press meant the brush: refused, it must not select.
                self.Cancel()
                self._panel.Say(error)
                return True
        elif kind == QtCore.QEvent.MouseButtonRelease and \
                self.stroke is not None and \
                event.button() == QtCore.Qt.LeftButton:
            self.End()
            return True
        return False

    # -- what is drawn ---------------------------------------------------

    def _Measure(self, point):
        camera, viewport, world = self._Camera()
        self._pixels = gizmoScreen.WorldPerPixel(
            camera, viewport, world.Transform(Gf.Vec3d(point)))

    def Ring(self):
        """(centre, radius) of the brush in the view's pixels, or None."""
        if self._mouse is None or self._panel.rigged is None:
            return None
        if not self._pixels:
            rest = self._panel.rigged.rest
            self._Measure(Gf.Vec3f(*map(float, rest.mean(axis=0))))
        if not self._pixels:
            return None
        ratio = float(self.view.devicePixelRatioF())
        return QtCore.QPointF(self._mouse), \
            self._panel.radius.value() / self._pixels / ratio

    def ShowField(self, stroke=None):
        """Draws the weights of the joint that is painted, or nothing."""
        panel = self._panel
        self._field = None
        if self.view is not None and panel.rigged is not None and \
                panel.Paints() == WEIGHTS and panel.Joint() is not None:
            if stroke is not None:
                points, weights = stroke.surface.points, stroke.Weights()
            else:
                points = panel.rigged.Points(panel.Time())
                weights = model.JointWeights(panel.rigged, panel.Joint())
            self._field = points, panel.rigged.Normals(points), weights
        self._Redraw()

    def Dots(self):
        """[(colour, [(x, y)])] of the weights on points that face us."""
        if self._field is None or self._panel.rigged is None:
            return []
        points, normals, weights = self._field
        camera, viewport, world = self._Camera()
        eye = np.array(world.GetInverse().Transform(
            camera.frustum.position))
        shown = (weights > 1e-3) & \
            (((points - eye) * normals).sum(axis=1) < 0)
        full = np.array(world * gizmoScreen.ViewProjection(camera))
        clip = np.c_[points[shown], np.ones(shown.sum())] @ full
        ahead = clip[:, 3] > 1e-9
        clip = clip[ahead]
        ratio = float(self.view.devicePixelRatioF())
        x = (viewport[0] + (clip[:, 0] / clip[:, 3] + 1) * 0.5 *
             viewport[2]) / ratio
        y = (viewport[1] + (1 - clip[:, 1] / clip[:, 3]) * 0.5 *
             viewport[3]) / ratio
        bucket = np.clip((weights[shown][ahead] * 5).astype(int), 0, 4)
        return [(color, np.c_[x, y][bucket == i].tolist())
                for i, color in enumerate(_HEAT) if (bucket == i).any()]


def _Position(event):
    return event.position() if hasattr(event, "position") \
        else QtCore.QPointF(event.pos())


class ShapesTab(QtWidgets.QWidget):
    """The mesh's shapes as they fire, their edits, and the brush."""

    def __init__(self, usdviewApi, parent=None):
        super(ShapesTab, self).__init__(parent)
        self._api = usdviewApi
        self.undo = SharedUndoStack(usdviewApi)
        self.rigged = None
        self._shapes = {}
        self._record = None      # the last stroke's record
        self.brush = ViewportBrush(self)
        # Ctrl+Z with the button held takes back the stroke under way.
        self.undo.AddFlusher(self.brush.End)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self._title = QtWidgets.QLabel()
        layout.addWidget(self._title)
        self.tree = QtWidgets.QTreeWidget()
        self.tree.setHeaderLabels(["shape", "weight", "driven by"])
        self.tree.setSelectionMode(
            QtWidgets.QAbstractItemView.ExtendedSelection)
        self.tree.setAlternatingRowColors(True)
        self.tree.setColumnWidth(0, 230)
        self.tree.setColumnWidth(1, 80)
        self.tree.itemSelectionChanged.connect(self._OnRowChanged)
        layout.addWidget(self.tree, 1)
        self._BuildEdits(layout)
        self._BuildBrush(layout)
        self.status = QtWidgets.QLabel()
        self.status.setWordWrap(True)
        self.status.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(self.status)
        usdviewApi.dataModel.selection.signalPrimSelectionChanged.connect(
            self._OnViewportSelection)
        usdviewApi.dataModel.signalStageReplaced.connect(self._OnStage)

    def _Button(self, row, text, tip, call):
        button = QtWidgets.QPushButton(text)
        button.setToolTip(tip)
        button.setAutoDefault(False)
        button.clicked.connect(lambda *unused: self._Try(call))
        row.addWidget(button)
        return button

    def _Combo(self, row, items, tip, changed=None):
        combo = QtWidgets.QComboBox()
        for text, data in items:
            combo.addItem(text, data)
        combo.setToolTip(tip)
        if changed is not None:
            combo.currentIndexChanged.connect(lambda *unused: changed())
        row.addWidget(combo)
        return combo

    def _BuildEdits(self, layout):
        row = QtWidgets.QHBoxLayout()
        self.name = QtWidgets.QLineEdit()
        self.name.setPlaceholderText("name of what is made (optional)")
        row.addWidget(self.name, 1)
        self.goButton = self._Button(
            row, "Go to pose",
            "Turn the controls until the pose that drives the shape fires.",
            self.GoToPose)
        self.newButton = self._Button(
            row, "New shape here",
            "Add a pose where the selected controls have put the rig, and a "
            "shape it drives.", self.NewShapeHere)
        self.betweenButton = self._Button(
            row, "In-between",
            "Add an in-between to the shape at the weight it has now.",
            self.AddInBetween)
        layout.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        self.combineButton = self._Button(
            row, "Combine",
            "Add a shape that fires when all the selected ones do.",
            self.Combine)
        self.mode = self._Combo(
            row, [("product", "product"), ("minimum", "minimum")],
            "How a combination gets its weight from the others.")
        self.clearButton = self._Button(
            row, "Clear", "Empty the offsets of every selected sample.",
            self.Clear)
        row.addStretch(1)
        self.mirrorButton = self._Button(
            row, "Mirror", "Reflect the chosen sample across the axis.",
            self.Mirror)
        self.how = self._Combo(
            row, [("+ half onto -", model.MIRROR_HALF),
                  ("swap halves", model.MIRROR_FLIP),
                  ("into other side's shape", model.MIRROR_OTHER)],
            "Where the reflected offsets go.")
        self.axis = self._Combo(
            row, [("X", 0), ("Y", 1), ("Z", 2)],
            "The axis both Mirror and the brush's symmetry reflect.")
        layout.addLayout(row)

    def _BuildBrush(self, layout):
        group = QtWidgets.QGroupBox("Brush")
        box = QtWidgets.QVBoxLayout(group)
        row = QtWidgets.QHBoxLayout()
        self.paint = QtWidgets.QPushButton("Paint")
        self.paint.setCheckable(True)
        self.paint.setAutoDefault(False)
        self.paint.setToolTip(
            "Paint with the left button in the viewport. Alt keeps the "
            "camera, Ctrl inverts, Esc drops the stroke. One stroke is one "
            "undo step.")
        self.paint.toggled.connect(self._OnPaint)
        row.addWidget(self.paint)
        self.target = self._Combo(
            row, [(SAMPLE, SAMPLE), (WEIGHTS, WEIGHTS)],
            "The offsets of the sample picked above (or the last sample of "
            "the shape), or one joint's skin weights. With several picked "
            "each gets the same offsets, and together they make the picture "
            "that is drawn.", self._OnTarget)
        self.joint = self._Combo(
            row, [], "The joint to paint; selecting one in usdview picks it.",
            self._ShowField)
        self.joint.setSizeAdjustPolicy(
            QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.joint.setMinimumContentsLength(16)
        row.addStretch(1)
        self.kind = self._Combo(row, [], "The brush.")
        box.addLayout(row)
        row = QtWidgets.QHBoxLayout()

        def spin(label, low, high, value, step, tip):
            row.addWidget(QtWidgets.QLabel(label))
            made = QtWidgets.QDoubleSpinBox()
            made.setDecimals(3)
            made.setRange(low, high)
            made.setSingleStep(step)
            made.setValue(value)
            made.setToolTip(tip)
            row.addWidget(made)
            return made
        self.radius = spin("Radius", 0.001, 1e6, 1.0, 0.1,
                           "In the mesh's units.")
        self.radius.setStepType(
            QtWidgets.QAbstractSpinBox.AdaptiveDecimalStepType)
        self.strength = spin("Strength", 0.0, 1.0, 0.5, 0.05, "0 to 1.")
        self.value = spin("Value", 0.0, 1.0, 1.0, 0.05,
                          "The weight a weight brush adds or puts there.")
        self.symmetry = QtWidgets.QCheckBox("Symmetry")
        self.symmetry.setToolTip(
            "Do the same on the other side of the axis chosen for Mirror. "
            "Points are paired where the mesh rests.")
        row.addWidget(self.symmetry)
        row.addStretch(1)
        box.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        self.saveButton = self._Button(
            row, "Save stroke...",
            "Write the last stroke: brush, samples, mesh, target and pose.",
            self._AskSave)
        self.replayButton = self._Button(
            row, "Replay...", "Make a saved stroke again on its mesh.",
            self._AskReplay)
        self.pose = QtWidgets.QCheckBox("in its pose")
        self.pose.setChecked(True)
        self.pose.setToolTip(
            "Put the controls where they were when it was recorded first.")
        row.addWidget(self.pose)
        row.addStretch(1)
        self.undoButton = self._Button(
            row, "Undo", "The session's undo, the same as Ctrl+Z in the "
            "viewport.", self._Undo)
        box.addLayout(row)
        layout.addWidget(group)
        self._OnTarget()

    # -- state -----------------------------------------------------------

    def Say(self, message):
        self.status.setText(str(message))

    def _Try(self, call):
        """Runs an edit; a refusal is the engine's own sentence."""
        try:
            call()
        except (ValueError, RuntimeError, ImportError, OSError) as why:
            self.Say(why)

    def Time(self):
        frame = self._api.frame
        return Usd.TimeCode.Default() if frame is None else frame

    def Paints(self):
        return self.target.currentData()

    def Joint(self):
        return self.joint.currentData()

    def Reload(self):
        """Forgets the evaluators and lists the mesh from the stage again."""
        self.brush.Cancel()
        self._Take(None)
        self.Refresh()

    def _OnStage(self, *unused):
        self.brush.Cancel()
        self.rigged = None
        self._shapes = {}
        self.tree.clear()

    def _Take(self, prim):
        """Works on the mesh at `prim`, or on the first one of the stage."""
        stage = self._api.stage
        kept = self.rigged.mesh if self.rigged else None
        if prim is None and stage and kept:
            prim = stage.GetPrimAtPath(kept)
        self.rigged = model.RiggedMesh.Find(stage, prim) if stage else None
        self._title.setText(
            self.rigged.mesh if self.rigged else
            "No mesh of this stage is moved by a rig's shapes or skin.")
        self.joint.blockSignals(True)
        self.joint.clear()
        joints = self.rigged.Joints() if self.rigged else []
        several = len(set(j.mover for j in joints)) > 1
        for joint in joints:
            self.joint.addItem("%s (%s)" % (joint.name, model.Name(
                joint.mover)) if several else joint.name, joint)
        self.joint.blockSignals(False)
        if self.rigged and self.rigged.mesh != kept:
            size = float(np.ptp(self.rigged.rest, axis=0).max())
            self.radius.setValue(round(size * 0.05, 3) or 0.001)

    def Refresh(self):
        """Evaluates what fires and lists it; not while a stroke is under
        way, whose own previews would call it."""
        if self.brush.stroke is not None or not self.isVisible():
            return
        try:
            if self.rigged is None:
                self._Take(None)
            shapes = self.rigged.Shapes(self.Time()) if self.rigged else []
        except (ValueError, RuntimeError, ImportError) as why:
            self.Say(why)
            return
        self._Populate(shapes)
        self._ShowField()

    def _Populate(self, shapes):
        picked = set(i.data(0, _PATH) for i in self.tree.selectedItems())
        self._shapes = {}
        self.tree.blockSignals(True)
        self.tree.clear()
        for shape in shapes:
            top = QtWidgets.QTreeWidgetItem(self.tree)
            top.setText(0, shape.name)
            top.setText(1, "%.4f" % shape.weight)
            top.setText(2, " x ".join(map(model.Name, shape.combined)) or
                        model.Name(shape.source.partition(".")[0]))
            top.setData(0, _PATH, shape.path)
            self._shapes[shape.path] = shape, shape.samples[-1]["path"] \
                if shape.samples else ""
            for sample in shape.samples:
                row = QtWidgets.QTreeWidgetItem(top)
                row.setText(0, model.Name(sample["path"]))
                row.setText(1, "at %.3g" % sample["activation"])
                row.setData(0, _PATH, sample["path"])
                self._shapes[sample["path"]] = shape, sample["path"]
                row.setSelected(sample["path"] in picked)
            top.setExpanded(len(shape.samples) > 1)
            if shape.weight > 1e-3:
                font = top.font(0)
                font.setBold(True)
                top.setFont(0, font)
            top.setSelected(shape.path in picked)
        self.tree.blockSignals(False)

    def Pick(self, *paths):
        """Selects the rows of shapes or samples."""
        for item in self.tree.findItems(
                "*", QtCore.Qt.MatchWildcard | QtCore.Qt.MatchRecursive):
            item.setSelected(item.data(0, _PATH) in paths)

    def _Picked(self, many=False):
        """The picked (Shape, sample path), or every picked one."""
        found = [self._shapes[i.data(0, _PATH)]
                 for i in self.tree.selectedItems()
                 if i.data(0, _PATH) in self._shapes]
        if many:
            return found
        if not found:
            raise ValueError("pick a shape in the list")
        return found[0]

    def _OnRowChanged(self):
        rows = self.tree.selectedItems()
        if len(rows) == 1:
            self.Say(rows[0].data(0, _PATH))

    def _OnViewportSelection(self, *unused):
        """A selected mesh is the one to work on; a joint, the one to paint."""
        if not self.isVisible() or self.brush.stroke is not None:
            return
        for prim in self._api.selectedPrims:
            index = next((i for i in range(self.joint.count()) if
                          self.joint.itemData(i).path == str(prim.GetPath())),
                         -1)
            if index >= 0:
                self.joint.setCurrentIndex(index)
            elif prim.IsA(UsdGeom.Mesh) and \
                    (self.rigged is None or
                     self.rigged.mesh != str(prim.GetPath())) and \
                    str(prim.GetPath()) in [
                        mesh for _, mesh, _ in model.Meshes(self._api.stage)]:
                self._Take(prim)
                self.Refresh()

    # -- edits -----------------------------------------------------------

    def _Done(self, message, *pick):
        self.name.clear()
        self.Refresh()
        if pick:
            self.Pick(*pick)
        self.Say(message)

    def GoToPose(self):
        shape, _ = self._Picked()
        reach = model.GoToPose(self.rigged, shape, self.undo, self.Time())
        self._Done("%s reaches %.4f" % (shape.name, reach["weight"]))

    def NewShapeHere(self):
        self._Needs()
        added = model.NewShapeHere(
            self.rigged, model.TurnedChannels(self._api.selectedPrims,
                                              self.Time()),
            self.name.text(), self.undo, self.Time())
        self._Done("added %s, driven by %s" % (added["shape"], added["pose"]),
                   added["shape"])

    def AddInBetween(self):
        made = model.AddInBetween(self.rigged, self._Picked()[0],
                                  self.name.text(), self.undo)
        self._Done("added %s" % made, made)

    def Mirror(self):
        shape, sample = self._Picked()
        moved, unmatched, wrote = model.Mirror(
            self.rigged, shape, sample, self.axis.currentData(),
            self.how.currentData(), self.undo)
        self._Done("%s moves %d points%s" % (
            wrote, moved, "; %d had no opposite" % unmatched
            if unmatched else ""))

    def Clear(self):
        self._Needs()
        samples = [sample for _, sample in self._Samples()]
        edits = model.Clear(self.rigged, samples, self.undo)
        cleared = sum(edit["done"] for edit in edits)
        self._Done("cleared %d sample%s" % (cleared, "s"[cleared == 1:]) +
                   self._LeftOut({edit["path"]: edit["reason"]
                                  for edit in edits if not edit["done"]}))

    def _Samples(self):
        """Every picked (Shape, sample path) once, the heaviest first."""
        self._Picked()
        found = {}
        for shape, sample in self._Picked(many=True):
            found.setdefault(sample, shape)
        return sorted(((shape, sample) for sample, shape in found.items()),
                      key=lambda pair: -abs(pair[0].weight))

    @staticmethod
    def _LeftOut(reasons):
        return "".join("; left out: %s" % why for why in reasons.values())

    def Combine(self):
        self._Needs()
        chosen = []
        for shape, _ in self._Picked(many=True):
            if shape not in chosen:
                chosen.append(shape)
        made = model.Combine(self.rigged, chosen, self.name.text(),
                             self.mode.currentData(), self.undo)
        self._Done("added %s" % made, made)

    def _Needs(self):
        if self.rigged is None:
            raise ValueError("select a mesh that a rig deforms")

    def _Undo(self):
        import gizmoUI
        controller = gizmoUI.GetController(self._api)
        done = controller.Undo() if controller is not None and \
            controller.undoStack is self.undo else self.undo.Undo()
        self.Refresh()
        self.Say("undone" if done else "nothing to undo")

    # -- the brush -------------------------------------------------------

    def _OnTarget(self):
        weights = self.Paints() == WEIGHTS
        self.joint.setEnabled(weights)
        self.value.setEnabled(weights)
        self.kind.clear()
        try:
            names = model.WeightBrushes() if weights else \
                list(model.PointBrushes())
        except ImportError as error:
            names = []
            self.paint.setEnabled(False)
            self.paint.setToolTip("rigexec is not importable: %s" % error)
        self.kind.addItems(names)
        self.kind.setCurrentText("add" if weights else "draw")
        self._ShowField()

    def _OnPaint(self, on):
        try:
            self.brush.SetActive(on)
        except ValueError as why:
            self.paint.setChecked(False)
            self.Say(why)
            return
        self._ShowField()

    def _ShowField(self):
        if self.brush.view is not None and self.brush.stroke is None:
            self._Try(self.brush.ShowField)

    def MakeStroke(self):
        """(stroke, brush, mirror axis, what the brush does) from the
        settings as they are."""
        from rigexec import sculpt
        self._Needs()
        kind = self.kind.currentText()
        settings = dict(strength=self.strength.value())
        axis = self.axis.currentData() if self.symmetry.isChecked() else None
        if self.Paints() == WEIGHTS:
            if self.Joint() is None:
                raise ValueError("no skin mover moves %s" % self.rigged.mesh)
            return model.WeightStroke(self.rigged, self.Joint(),
                                      self.Time()), \
                sculpt.WeightBrush(kind, self.radius.value(),
                                   value=self.value.value(), **settings), \
                axis, {}
        (shape, sample), *also = self._Samples()
        return model.PointStroke(self.rigged, shape, sample, self.Time(),
                                 also), \
            sculpt.PointBrush(kind, self.radius.value(), **settings), axis, \
            model.PointBrushes()[kind]

    def Finished(self, stroke, report):
        """A stroke is on the stage: say how it went, keep its record."""
        self._record = stroke.record
        brush = stroke.stroke.report
        text = "%d dabs, %d points changed, %.1f ms in the brush" % (
            brush["dabs"], brush["changed"], brush["seconds"] * 1e3)
        if report and "max_error" in report:
            text += "; off by %.2g at most, %d points out of reach" % (
                report["max_error"], len(report["unreached"]))
        text += self._LeftOut(getattr(stroke, "left_out", {}))
        self.Refresh()
        self.Say(text)

    def SaveRecord(self, path):
        if self._record is None:
            raise ValueError("there is no stroke yet")
        with open(path, "w", encoding="utf-8", newline="\n") as out:
            out.write(model.WriteRecord(self._record))
        self.Say("wrote %s" % path)

    def ReplayRecord(self, path):
        with open(path, encoding="utf-8") as source:
            record = model.ReadRecord(source.read())
        done = model.Replay(self._api.stage, record, self.undo,
                            self.pose.isChecked(), self.rigged)
        if done["stroke"].rigged is not self.rigged:
            self._Take(self._api.stage.GetPrimAtPath(record["mesh"]))
        self.Finished(done["stroke"], None)
        text = "same result as recorded" if done["same_result"] else \
            "NOT the recorded result"
        if not done["same_start"]:
            text += "; the mesh did not stand where the stroke began"
        if done["missing"]:
            text += "; could not set " + ", ".join(done["missing"][:3])
        self.Say("%s (%s)" % (text, self.status.text()))
        return done

    def _AskSave(self):
        if self._record is None:
            raise ValueError("there is no stroke yet")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save stroke", os.path.join(os.getcwd(), "stroke.json"),
            "Stroke records (*.json)")
        if path:
            self.SaveRecord(path)

    def _AskReplay(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Replay stroke", os.getcwd(), "Stroke records (*.json)")
        if path:
            self.ReplayRecord(path)
