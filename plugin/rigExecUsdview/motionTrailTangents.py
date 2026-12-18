import math

from pxr import Gf, Sdf, Ts, Usd

import graphModel
import rigExecUndo

AVAR_T = ("avars:tx", "avars:ty", "avars:tz")
DEFAULT_SPAN = 4.0
TYPE_LABEL = "Set Tangents"
BREAK_LABEL = "Break Tangents"
UNIFY_LABEL = "Unify Tangents"
DRAG_LABEL = "Move Tangent"


def _Linear(matrix):
    linear = Gf.Matrix4d(matrix)
    linear.SetTranslateOnly(Gf.Vec3d(0.0))
    return linear


def Neighbours(keyTimes, time):
    earlier = [t for t in keyTimes if t < time]
    later = [t for t in keyTimes if t > time]
    before = time - max(earlier) if earlier else DEFAULT_SPAN
    after = min(later) - time if later else DEFAULT_SPAN
    return before, after


class KeyTangents(object):

    def __init__(self, path, time, world, curves, linear, unitScales,
                 spanIn, spanOut, blends=None):
        self.path = path
        self.time = float(time)
        self.world = Gf.Vec3d(world)
        self.curves = list(curves)
        self.blends = list(blends or [(1.0, 0.0, 0.0)] * len(self.curves))
        self.linear = Gf.Matrix4d(linear)
        if isinstance(unitScales, (int, float)):
            unitScales = (unitScales,) * 3
        self.unitScales = tuple(float(scale) or 1.0 for scale in unitScales)
        self.spanIn = float(spanIn)
        self.spanOut = float(spanOut)
        self.preview = {}
        self.screen = {}

    def _Spline(self, path):
        if path in self.preview:
            return self.preview[path]
        for curvePath, spline in self.curves:
            if curvePath == path:
                return spline
        return None

    def Editable(self):
        return [path for path, spline in self.curves
                if path is not None and spline is not None and
                spline.GetKnot(self.time) is not None]

    def Broken(self):
        for path in self.Editable():
            knot = self._Spline(path).GetKnot(self.time)
            if not graphModel.IsUnified(knot):
                return True
        return False

    def Slopes(self, side):
        slopes = []
        for (path, _), (gain, offsetIn, offsetOut) in zip(self.curves,
                                                          self.blends):
            offset = offsetIn if side == graphModel.SIDE_IN else offsetOut
            spline = self._Spline(path) if path is not None else None
            knot = spline.GetKnot(self.time) if spline is not None else None
            if knot is None:
                slopes.append(offset)
            elif side == graphModel.SIDE_IN:
                slopes.append(offset + gain * float(knot.GetPreTanSlope()))
            else:
                slopes.append(offset + gain * float(knot.GetPostTanSlope()))
        return slopes

    def Velocity(self, side):
        local = Gf.Vec3d(*(slope * scale for slope, scale in
                           zip(self.Slopes(side), self.unitScales)))
        return Gf.Vec3d(self.linear.TransformDir(local))

    def Handle(self, side):
        if side == graphModel.SIDE_IN:
            return self.world - self.Velocity(side) * (self.spanIn / 3.0)
        return self.world + self.Velocity(side) * (self.spanOut / 3.0)

    def Drag(self, side, base, delta):
        if side == graphModel.SIDE_IN:
            velocity = Gf.Vec3d(base) - Gf.Vec3d(delta) / (self.spanIn / 3.0)
        else:
            velocity = Gf.Vec3d(base) + Gf.Vec3d(delta) / (self.spanOut / 3.0)
        try:
            inverse = self.linear.GetInverse()
        except Exception:
            return {}
        local = inverse.TransformDir(velocity)
        local = Gf.Vec3d(*(local[i] / scale for i, scale in
                           enumerate(self.unitScales)))
        which = side if self.Broken() else graphModel.SIDE_BOTH
        edited = {}
        for axis, (path, spline) in enumerate(self.curves):
            gain, offsetIn, offsetOut = self.blends[axis]
            if path is None or spline is None or abs(gain) < 1e-9 or \
                    spline.GetKnot(self.time) is None:
                continue
            offset = offsetIn if side == graphModel.SIDE_IN else offsetOut
            copy = Ts.Spline(spline)
            graphModel.SetTangent(copy, self.time, which,
                                  (float(local[axis]) - offset) / gain)
            edited[path] = copy
        self.preview = edited
        return edited


def _LayerBlend(stage, avarPath, curvePath, spline, time):
    import animLayerModel
    import animLayerMath as alm
    stack = animLayerModel.Find(stage, avarPath)
    if stack is None:
        return (1.0, 0.0, 0.0)
    attr = stage.GetAttributeAtPath(avarPath)
    kind = animLayerModel.ChannelKind(avarPath.name, attr.GetTypeName())
    layers = stack.Layers()
    audible = alm.Audible(layers)
    contributions = stack._Contributions(layers, audible, avarPath,
                                         Usd.TimeCode(time))
    active = stack.ActiveIndex()
    base = stack.Base(avarPath, Usd.TimeCode(time))
    gain = 0.0
    if 0 <= active < len(contributions) and \
            contributions[active].value is not None:
        nudged = list(contributions)
        hit = nudged[active]
        nudged[active] = alm.Contribution(hit.value + 1.0, hit.mode,
                                          hit.influence)
        gain = (alm.Evaluate(kind, base, nudged) -
                alm.Evaluate(kind, base, contributions))
    step = 1e-3
    now = stack.Evaluate(avarPath, time)
    before = stack.Evaluate(avarPath, time - step)
    after = stack.Evaluate(avarPath, time + step)
    if now is None or before is None or after is None:
        return (gain, 0.0, 0.0)
    knot = spline.GetKnot(time) if spline is not None else None
    slopeIn = knot.GetPreTanSlope() if knot is not None else 0.0
    slopeOut = knot.GetPostTanSlope() if knot is not None else 0.0
    return (gain, (now - before) / step - gain * slopeIn,
            (after - now) / step - gain * slopeOut)


def _Curve(stage, avarPath):
    import animLayerModel
    found = animLayerModel.LayerCurve(stage, avarPath)
    if found is None:
        attr = stage.GetAttributeAtPath(avarPath)
        layered = False
    else:
        attr = stage.GetAttributeAtPath(found[0]) if found[0] else None
        layered = True
    if attr and attr.HasSpline() and not graphModel.IsSampledCurve(attr):
        return attr.GetPath(), Ts.Spline(attr.GetSpline()), layered
    return None, None, layered


def BuildKeyTangents(stage, path, time, world, keyTimes):
    import gizmoFrames
    prim = stage.GetPrimAtPath(path)
    if not prim or gizmoFrames.FindRigRoot(prim) is None:
        return None
    time = float(time)
    curves = []
    blends = []
    for name in AVAR_T:
        avarPath = prim.GetPath().AppendProperty(name)
        curvePath, spline, layered = _Curve(stage, avarPath)
        curves.append((curvePath, spline))
        if layered:
            try:
                blends.append(_LayerBlend(stage, avarPath, curvePath, spline,
                                          time))
            except Exception:
                blends.append((1.0, 0.0, 0.0))
        else:
            blends.append((1.0, 0.0, 0.0))
    if not any(spline is not None and spline.GetKnot(float(time)) is not None
               for _, spline in curves):
        return None
    try:
        frames = gizmoFrames.ComputeRigFrames(stage, prim, Usd.TimeCode(time))
    except Exception:
        return None
    translation = (frames.translationP if frames.translationP is not None
                   else frames.P)
    linear = _Linear(translation * frames.assetToWorld)
    spanIn, spanOut = Neighbours(keyTimes, float(time))
    return KeyTangents(path, time, world, curves, linear, frames.unitScales,
                       spanIn, spanOut, blends)


def KeyedAt(stage, paths, time):
    keyed = []
    for path in paths:
        attr = stage.GetAttributeAtPath(path)
        if not attr or graphModel.IsSampledCurve(attr):
            continue
        spline = graphModel.SplineFor(attr)
        if spline is not None and spline.GetKnot(float(time)) is not None:
            keyed.append(Sdf.Path(path))
    return keyed


def Commit(stage, splines, undoStack, label):
    if not splines:
        return None
    paths = list(splines)
    recorder = rigExecUndo.EditRecorder(stage, paths)
    recorder.Begin()
    try:
        with Sdf.ChangeBlock():
            for path in paths:
                graphModel.ApplySpline(stage, path, splines[path], None,
                                       label)
    except Exception:
        recorder.Abort()
        raise
    edit = recorder.Commit(label)
    if edit is not None and undoStack is not None:
        undoStack.Push(edit)
    return edit


def _Edited(stage, paths, time, change):
    edited = {}
    for path in KeyedAt(stage, paths, time):
        spline = Ts.Spline(graphModel.SplineFor(stage.GetAttributeAtPath(path)))
        change(spline, [float(time)])
        edited[path] = spline
    return edited


def SetType(stage, paths, time, mode, undoStack=None):
    edited = _Edited(stage, paths, time, lambda spline, times:
                     graphModel.SetTangentType(spline, times, mode))
    return Commit(stage, edited, undoStack, TYPE_LABEL)


def ToggleBroken(stage, paths, time, undoStack=None):
    keyed = KeyedAt(stage, paths, time)
    if not keyed:
        return None
    broken = any(
        not graphModel.IsUnified(graphModel.SplineFor(
            stage.GetAttributeAtPath(path)).GetKnot(float(time)))
        for path in keyed)
    change = graphModel.UnifyTangents if broken else graphModel.BreakTangents
    edited = _Edited(stage, keyed, time, change)
    return Commit(stage, edited, undoStack,
                  UNIFY_LABEL if broken else BREAK_LABEL)
