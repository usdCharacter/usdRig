import bisect
import math

from pxr import Sdf, Ts

import graphModel
import rigExecUndo

MOVE_LABEL = "Move Keys"
COPY_LABEL = "Copy Keys"


class Occupied(Exception):
    def __init__(self, time):
        super(Occupied, self).__init__(
            "frame %g already has a key" % time)
        self.time = time


def KeyedCurves(stage, propPaths, primPaths):
    if not stage:
        return []
    refs = graphModel.DiscoverCurves(stage, propPaths, primPaths)
    refs, _ = graphModel.LayerCurves(stage, refs)
    paths = []
    for ref in refs:
        attr = stage.GetAttributeAtPath(ref.attrPath)
        if attr and (attr.HasSpline() or graphModel.IsSampledCurve(attr)):
            paths.append(ref.attrPath)
    return paths


def KeyFrames(stage, paths):
    times = set()
    for path in paths:
        attr = stage.GetAttributeAtPath(path) if stage else None
        if attr:
            times.update(graphModel.KeyTimes(graphModel.SplineFor(attr)))
    return sorted(times)


def WatchedPrims(primPaths, paths):
    watched = set(Sdf.Path(path) for path in primPaths)
    watched.update(Sdf.Path(path).GetPrimPath() for path in paths)
    return watched


def CopyKeys(stage, paths, source, target, undoStack=None,
             label=COPY_LABEL):
    return MoveKeys(stage, paths, source, target, undoStack, label,
                    copy=True)


def MoveKeys(stage, paths, source, target, undoStack=None, label=MOVE_LABEL,
             copy=False):
    source = float(source)
    target = float(target)
    if not math.isfinite(target):
        raise ValueError("a key needs a finite frame: %r" % (target,))
    if source == target:
        return None
    moves = []
    for path in paths:
        attr = stage.GetAttributeAtPath(path)
        if not attr:
            continue
        spline = Ts.Spline(graphModel.SplineFor(attr))
        knots = spline.GetKnots()
        if source not in knots:
            continue
        if target in knots:
            raise Occupied(target)
        knot = spline.GetKnot(source)
        knot.SetTime(target)
        if not copy:
            spline.RemoveKnot(source)
        spline.SetKnot(knot)
        moves.append((Sdf.Path(path), spline))
    if not moves:
        return None
    recorder = rigExecUndo.EditRecorder(stage, [path for path, _ in moves])
    recorder.Begin()
    try:
        with Sdf.ChangeBlock():
            for path, spline in moves:
                graphModel.ApplySpline(stage, path, spline, None, label)
    except Exception:
        recorder.Abort()
        raise
    edit = recorder.Commit(label)
    if edit is not None and undoStack is not None:
        undoStack.Push(edit)
    return edit


def SlotOf(frame, samples):
    if not samples or frame < samples[0] or frame > samples[-1]:
        return None
    index = bisect.bisect_right(samples, frame) - 1
    if index >= len(samples) - 1:
        return float(len(samples) - 1)
    span = samples[index + 1] - samples[index]
    return index + ((frame - samples[index]) / span if span > 0 else 0.0)


def PixelOf(slot, count, first, last):
    if count <= 1:
        return 0.5 * (first + last)
    return first + slot * (last - first) / float(count - 1)


def SlotAt(pixel, count, first, last):
    if count <= 1 or last <= first:
        return 0
    slot = int(math.floor(
        (pixel - first) * (count - 1) / float(last - first) + 0.5))
    return min(max(slot, 0), count - 1)


def HitFrame(pixel, positions, radius):
    best = None
    for frame, x in positions:
        distance = abs(x - pixel)
        if distance <= radius and (best is None or distance < best[0]):
            best = (distance, frame)
    return None if best is None else best[1]
