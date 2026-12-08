import ctypes

MAX_FRAMES = 10
MAX_STEP = 10

DEFAULT_BEFORE_COLOR = (0.95, 0.35, 0.25)
DEFAULT_AFTER_COLOR = (0.25, 0.6, 0.95)

_INT_FIELDS = {
    "framesBefore": (0, MAX_FRAMES),
    "framesAfter": (0, MAX_FRAMES),
    "frameStep": (1, MAX_STEP),
}
_BOOL_FIELDS = ("enabled", "hideDuringPlayback", "trails",
                "trailsWholeTimeline")
_COLOR_FIELDS = ("beforeColor", "afterColor")
_FIELDS = (_BOOL_FIELDS + tuple(_INT_FIELDS) + ("opacity",) + _COLOR_FIELDS)


def _Unit(value):
    value = float(value)
    if value != value:
        return 0.0
    return max(0.0, min(1.0, value))


def _Clean(name, value):
    if name in _BOOL_FIELDS:
        return bool(value)
    if name in _INT_FIELDS:
        low, high = _INT_FIELDS[name]
        return max(low, min(high, int(value)))
    if name == "opacity":
        return _Unit(value)
    if name in _COLOR_FIELDS:
        color = tuple(_Unit(c) for c in value)
        if len(color) != 3:
            raise ValueError("%s takes three components" % name)
        return color
    raise AttributeError(name)


class OnionSkinSettings(object):

    def __init__(self):
        object.__setattr__(self, "_listeners", [])
        object.__setattr__(self, "enabled", False)
        object.__setattr__(self, "hideDuringPlayback", False)
        object.__setattr__(self, "trails", False)
        object.__setattr__(self, "trailsWholeTimeline", False)
        object.__setattr__(self, "framesBefore", 2)
        object.__setattr__(self, "framesAfter", 2)
        object.__setattr__(self, "frameStep", 1)
        object.__setattr__(self, "opacity", 0.35)
        object.__setattr__(self, "beforeColor", DEFAULT_BEFORE_COLOR)
        object.__setattr__(self, "afterColor", DEFAULT_AFTER_COLOR)

    def __setattr__(self, name, value):
        if name not in _FIELDS:
            object.__setattr__(self, name, value)
            return
        value = _Clean(name, value)
        if getattr(self, name) == value:
            return
        object.__setattr__(self, name, value)
        self.Notify()

    def Toggle(self):
        self.enabled = not self.enabled
        return self.enabled

    def Offsets(self):
        before = [-self.frameStep * i
                  for i in range(self.framesBefore, 0, -1)]
        after = [self.frameStep * i
                 for i in range(1, self.framesAfter + 1)]
        return before + after

    def Shown(self, playing=False):
        return bool(self.enabled and
                    not (playing and self.hideDuringPlayback) and
                    (self.framesBefore or self.framesAfter))

    def AddListener(self, fn):
        self._listeners.append(fn)

    def RemoveListener(self, fn):
        if fn in self._listeners:
            self._listeners.remove(fn)

    def Notify(self):
        for fn in list(self._listeners):
            fn()


def PredictValue(attr, value, now, time, curve=None):
    """
    What `attr` will hold at `time` once a drag that shows `value` at
    `now` is committed, keyed the way the gizmo keys it
    (gizmoTargets.AnimatedWrites); `curve` is the whole spline a curve
    drag is shaping. None when that cannot be told.
    """
    if curve is not None:
        return curve.Eval(time)
    if not attr:
        return None
    from pxr import Sdf, Usd
    import graphModel
    if attr.GetVariability() == Sdf.VariabilityUniform:
        return value
    if graphModel.IsSampledCurve(attr):
        samples = {t: attr.Get(t) for t in attr.GetTimeSamples()}
        samples[float(now)] = value
        return _Interpolate(
            samples, float(time),
            attr.GetStage().GetInterpolationType() == Usd.InterpolationTypeHeld)
    if graphModel.IsCurveAttr(attr) and attr.HasSpline():
        spline = graphModel.SplineFor(attr)
        graphModel.AuthorKnot(spline, float(now), value)
        return spline.Eval(float(time))
    if attr.GetNumTimeSamples() > 0 or attr.HasSpline():
        return None
    return value


def _Interpolate(samples, time, held):
    times = sorted(samples)
    if time <= times[0]:
        return samples[times[0]]
    if time >= times[-1]:
        return samples[times[-1]]
    for left, right in zip(times, times[1:]):
        if left <= time <= right:
            if held or time == left:
                return samples[left]
            if time == right:
                return samples[right]
            try:
                t = (time - left) / (right - left)
                return samples[left] + (samples[right] - samples[left]) * t
            except TypeError:
                return None
    return None


def PredictPreviewFrames(sample, now, times):
    """
    One preview sample per time in `times` for the drag in `sample`
    (gizmoPreview.PreviewSample), flattened in its slot order. A slot that
    cannot be told is NaN: the frame keeps that slot's authored value. An
    avar animation layers drive is predicted through its stack, with its
    movers held at zero weight as the drag preview holds them.
    """
    import animLayerModel
    import gizmoPreview
    stage = sample.stage
    slots = sample.slots
    times = list(times)
    layered = {}
    weightOwner = {}
    for path, value in slots:
        if path in sample.curves or stage is None:
            continue
        weights = animLayerModel.PreviewOverrides({path: value}, stage)
        if not weights:
            continue
        attr = stage.GetAttributeAtPath(path)
        stack = animLayerModel.LayerStackFor(attr)
        predicted = None
        if stack is not None:
            try:
                predicted = stack.PredictKey(attr, value, now, times)
            except Exception:
                predicted = None
        layered[path] = predicted
        for weight in weights:
            weightOwner[weight] = path
    plans = []
    for path, value in slots:
        flat = gizmoPreview.Flatten(value)
        arity = len(flat) if flat is not None else 0
        curve = sample.curves.get(path)
        attr = None
        kind = "value"
        if path in weightOwner:
            kind = ("weight" if layered.get(weightOwner[path]) is not None
                    else "none")
        elif path in layered:
            kind = "layered" if layered[path] is not None else "none"
        elif curve is None:
            attr = stage.GetAttributeAtPath(path) if stage else None
        plans.append((path, attr, value, curve, arity, kind))
    values = []
    nan = float("nan")
    for slot, time in enumerate(times):
        for path, attr, value, curve, arity, kind in plans:
            predicted = None
            if kind == "weight":
                predicted = 0.0
            elif kind == "layered":
                predicted = layered[path][slot]
            elif kind == "value":
                try:
                    predicted = PredictValue(attr, value, now, time, curve)
                except Exception:
                    predicted = None
            flat = (gizmoPreview.Flatten(predicted)
                    if predicted is not None else None)
            if flat is None or len(flat) != arity:
                flat = [nan] * arity
            values.extend(flat)
    return times, values


def PredictShownValues(sample, time):
    import gizmoPreview
    _, values = PredictPreviewFrames(sample, sample.editTime, [time])
    filled = []
    offset = 0
    for path, value in sample.slots:
        flat = gizmoPreview.Flatten(value) or []
        chunk = values[offset:offset + len(flat)]
        offset += len(flat)
        if any(v != v for v in chunk):
            attr = (sample.stage.GetAttributeAtPath(path)
                    if sample.stage else None)
            held = gizmoPreview.Flatten(attr.Get(time)) if attr else None
            if held is not None and len(held) == len(flat):
                chunk = [h if v != v else v for v, h in zip(chunk, held)]
            else:
                chunk = list(flat)
        filled.extend(chunk)
    return filled


def Apply(imaging, settings, playing=False):
    if imaging is None or not imaging.Has("SetOnionSkin"):
        return False
    Color = ctypes.c_float * 3
    return imaging.SetOnionSkin(
        int(settings.Shown(playing)), settings.framesBefore,
        settings.framesAfter, settings.frameStep, settings.opacity,
        Color(*settings.beforeColor), Color(*settings.afterColor)) == 0
