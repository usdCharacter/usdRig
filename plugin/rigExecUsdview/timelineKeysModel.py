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
    return MoveKeysBy(stage, paths, [source], target - source, undoStack,
                      label, copy)


def CopyKeysBy(stage, paths, frames, delta, undoStack=None,
               label=COPY_LABEL):
    return MoveKeysBy(stage, paths, frames, delta, undoStack, label,
                      copy=True)


def MoveKeysBy(stage, paths, frames, delta, undoStack=None, label=MOVE_LABEL,
               copy=False):
    delta = float(delta)
    if not math.isfinite(delta):
        raise ValueError("keys need a finite offset: %r" % (delta,))
    frames = set(float(frame) for frame in frames)
    if not frames or delta == 0:
        return None
    moves = []
    for path in paths:
        attr = stage.GetAttributeAtPath(path)
        if not attr:
            continue
        spline = Ts.Spline(graphModel.SplineFor(attr))
        times = [knot.GetTime() for knot in spline.GetKnots().values()]
        sources = [time for time in times if time in frames]
        if not sources:
            continue
        leaving = set() if copy else set(sources)
        for time in sources:
            target = time + delta
            if target in times and target not in leaving:
                raise Occupied(target)
        shifted = []
        for time in sources:
            knot = spline.GetKnot(time)
            knot.SetTime(time + delta)
            shifted.append(knot)
        if not copy:
            for time in sources:
                spline.RemoveKnot(time)
        for knot in shifted:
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


def SelectedFrames(frames, selection):
    if not selection:
        return []
    low, high = selection
    return [frame for frame in frames if low <= frame <= high]


def HitFrame(pixel, positions, radius):
    best = None
    for frame, x in positions:
        distance = abs(x - pixel)
        if distance <= radius and (best is None or distance < best[0]):
            best = (distance, frame)
    return None if best is None else best[1]
