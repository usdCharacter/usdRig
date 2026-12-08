import math

from pxr import Gf, Usd, UsdGeom

import onionSkinModel

MAX_SAMPLES = 96
DRAG_SAMPLES = 24
MAX_TRAILS = 16
HIT_PIXELS = 7.0
CURRENT_COLOR = (1.0, 1.0, 1.0)


class TrailSample(object):

    def __init__(self, time, offset, key, alpha, color):
        self.time = time
        self.offset = offset
        self.key = key
        self.alpha = alpha
        self.color = color
        self.world = None
        self.stale = False
        self.screen = None


class Trail(object):

    def __init__(self, path, samples):
        self.path = path
        self.samples = samples

    def Complete(self):
        return all(s.world is not None and not s.stale for s in self.samples)


def Span(settings, now=None, timeline=None):
    if settings.trailsWholeTimeline and timeline is not None and \
            now is not None:
        start, end = timeline
        return (max(0, int(math.floor(now - start + 1e-9))),
                max(0, int(math.floor(end - now + 1e-9))))
    step = max(1, int(settings.frameStep))
    return settings.framesBefore * step, settings.framesAfter * step


def Counts(settings, now=None, timeline=None):
    if not (settings.trailsWholeTimeline and timeline is not None and
            now is not None):
        return None
    step = float(max(1, int(settings.frameStep)))
    before, after = Span(settings, now, timeline)
    return max(1.0, before / step), max(1.0, after / step)


def TrailTimes(now, settings, keyTimes=(), maxSamples=MAX_SAMPLES,
               extra=(), timeline=None):
    before, after = Span(settings, now, timeline)
    if before + after <= 0:
        return []
    stride = max(1, int(math.ceil((before + after) / float(maxSamples))))
    step = max(1, int(settings.frameStep))
    if stride > 1 and step > 1:
        stride = int(math.ceil(stride / float(step))) * step
    offsets = set(range(-before, after + 1, 1))
    offsets = set(o for o in offsets if o % stride == 0)
    offsets.add(0)
    offsets.update(o for o in settings.Offsets() if -before <= o <= after)
    times = set(float(now + o) for o in offsets)
    first, last = now - before, now + after
    times.update((float(first), float(last)))
    times.update(float(t) for t in keyTimes if first <= t <= last)
    times.update(float(t) for t in extra if first <= t <= last)
    return sorted(times)


def Fade(offset, settings, counts=None):
    if offset == 0:
        return 1.0
    step = float(max(1, int(settings.frameStep)))
    if counts is not None:
        count = counts[0] if offset < 0 else counts[1]
    else:
        count = settings.framesBefore if offset < 0 else settings.framesAfter
    if count <= 0:
        return 0.0
    distance = abs(offset) / step
    opacity = float(settings.opacity)
    if distance <= 1.0:
        return 1.0 + (opacity - 1.0) * distance
    return max(0.0, opacity * (1.0 - (distance - 1.0) / count))


def SideColor(offset, settings):
    if offset == 0:
        return CURRENT_COLOR
    return tuple(settings.beforeColor if offset < 0 else settings.afterColor)


def BuildSamples(now, times, keyTimes, settings, counts=None):
    keys = set(float(t) for t in keyTimes)
    samples = []
    for time in times:
        offset = time - now
        samples.append(TrailSample(time, offset, time in keys,
                                   Fade(offset, settings, counts),
                                   SideColor(offset, settings)))
    return samples


def TrailPrims(stage, paths, limit=MAX_TRAILS):
    prims = []
    for path in paths:
        prim = stage.GetPrimAtPath(path) if stage else None
        if prim and prim.IsA(UsdGeom.Xformable):
            prims.append(prim)
        if len(prims) >= limit:
            break
    return prims


def ControlKeyTimes(stage, prim):
    import timelineKeysModel
    try:
        curves = timelineKeysModel.KeyedCurves(stage, [], [prim.GetPath()])
        return timelineKeysModel.KeyFrames(stage, curves)
    except Exception:
        return []


def MatrixFromValues(values):
    return Gf.Matrix4d(*[tuple(values[r * 4:(r + 1) * 4]) for r in range(4)])


def AssetToWorld(stage, prim, time, caches):
    import gizmoFrames
    rigRoot = gizmoFrames.FindRigRoot(prim)
    if rigRoot is None:
        return None
    assetRoot = rigRoot.GetParent()
    if not assetRoot or assetRoot.IsPseudoRoot():
        return Gf.Matrix4d(1.0)
    return XformCache(caches, time).GetLocalToWorldTransform(assetRoot)


def XformCache(caches, time):
    cache = caches.get(time)
    if cache is None:
        cache = caches[time] = UsdGeom.XformCache(Usd.TimeCode(time))
    return cache


def FillWorld(stage, trails, readFrames, caches=None):
    caches = {} if caches is None else caches
    rig = [t for t in trails if _IsRigPrim(stage, t.path)]
    plain = [t for t in trails if t not in rig]
    for trail in plain:
        prim = stage.GetPrimAtPath(trail.path)
        for sample in trail.samples:
            world = XformCache(caches, sample.time).GetLocalToWorldTransform(
                prim)
            sample.world = Gf.Vec3d(world.ExtractTranslation())
            sample.stale = False
    if not rig:
        return
    times = sorted(set(s.time for t in rig for s in t.samples))
    found = readFrames([t.path for t in rig], times) if readFrames else None
    for row, trail in enumerate(rig):
        prim = stage.GetPrimAtPath(trail.path)
        for sample in trail.samples:
            sample.world = None
            sample.stale = False
            if found is None:
                continue
            values, kind = found[row][times.index(sample.time)]
            if not kind:
                continue
            assetToWorld = AssetToWorld(stage, prim, sample.time, caches)
            matrix = MatrixFromValues(values) * assetToWorld
            sample.world = Gf.Vec3d(matrix.ExtractTranslation())
            sample.stale = kind == 2


def _IsRigPrim(stage, path):
    import gizmoFrames
    prim = stage.GetPrimAtPath(path)
    return bool(prim) and gizmoFrames.FindRigRoot(prim) is not None


def Project(trails, project):
    for trail in trails:
        for sample in trail.samples:
            sample.screen = (project(sample.world)
                             if sample.world is not None else None)


def HitTest(trails, x, y, radius=HIT_PIXELS):
    best = None
    for trail in trails:
        for sample in trail.samples:
            if sample.screen is None or sample.offset == 0:
                continue
            distance = math.hypot(sample.screen[0] - x, sample.screen[1] - y)
            if distance > radius:
                continue
            score = distance - (radius * 0.5 if sample.key else 0.0)
            if best is None or score < best[0]:
                best = (score, trail, sample)
    return None if best is None else (best[1], best[2])


def Segments(trail):
    drawn = [s for s in trail.samples if s.screen is not None]
    for a, b in zip(drawn, drawn[1:]):
        far = a if abs(a.offset) > abs(b.offset) else b
        yield a, b, far.color, (a.alpha + b.alpha) * 0.5
