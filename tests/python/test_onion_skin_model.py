#!/usr/bin/env python
import rigexec_test_env

rigexec_test_env.SetupPluginTest()

import onionSkinModel as model  # noqa: E402


def _Check(condition, message):
    if not condition:
        raise AssertionError(message)


class _Imaging(object):

    def __init__(self, has=True):
        self.has = has
        self.calls = []

    def Has(self, name):
        return self.has and name == "SetOnionSkin"

    def SetOnionSkin(self, enabled, before, after, step, opacity,
                     beforeColor, afterColor):
        self.calls.append((enabled, before, after, step, round(opacity, 4),
                           tuple(round(c, 4) for c in beforeColor),
                           tuple(round(c, 4) for c in afterColor)))
        return 0


def TestDefaultsAndClamps():
    settings = model.OnionSkinSettings()
    _Check(not settings.enabled, "off by default")
    _Check(settings.Offsets() == [-2, -1, 1, 2], "two each way")
    settings.framesBefore = 99
    settings.framesAfter = -3
    settings.frameStep = 0
    settings.opacity = 4.0
    _Check(settings.framesBefore == model.MAX_FRAMES, "before clamps")
    _Check(settings.framesAfter == 0, "after clamps")
    _Check(settings.frameStep == 1, "step clamps")
    _Check(settings.opacity == 1.0, "opacity clamps")
    settings.framesBefore = 2
    settings.framesAfter = 1
    settings.frameStep = 3
    _Check(settings.Offsets() == [-6, -3, 3], "step spaces the ghosts")
    settings.beforeColor = (2.0, -1.0, 0.5)
    _Check(settings.beforeColor == (1.0, 0.0, 0.5), "color clamps")
    try:
        settings.afterColor = (1.0, 0.0)
    except ValueError:
        pass
    else:
        raise AssertionError("a two-component color is refused")


def TestNotify():
    settings = model.OnionSkinSettings()
    seen = []
    settings.AddListener(lambda: seen.append(1))
    settings.framesBefore = settings.framesBefore
    _Check(not seen, "an unchanged value is silent")
    _Check(settings.Toggle() is True and len(seen) == 1, "toggle notifies")
    settings.framesAfter = 5
    _Check(len(seen) == 2, "a change notifies once")


def TestShownAndApply():
    settings = model.OnionSkinSettings()
    _Check(not settings.Shown(), "disabled shows nothing")
    settings.enabled = True
    _Check(settings.Shown() and settings.Shown(playing=True),
           "shown during playback by default")
    settings.hideDuringPlayback = True
    _Check(not settings.Shown(playing=True), "hidden during playback on request")
    settings.hideDuringPlayback = False
    settings.framesBefore = 0
    settings.framesAfter = 0
    _Check(not settings.Shown(), "no frames, nothing shown")

    settings = model.OnionSkinSettings()
    settings.enabled = True
    settings.framesBefore = 3
    imaging = _Imaging()
    _Check(model.Apply(imaging, settings), "applies")
    _Check(imaging.calls[-1] == (
        1, 3, 2, 1, 0.35, model.DEFAULT_BEFORE_COLOR,
        model.DEFAULT_AFTER_COLOR), "sends every field: %r"
        % (imaging.calls[-1],))
    _Check(model.Apply(imaging, settings, playing=True), "applies playing")
    _Check(imaging.calls[-1][0] == 1, "playing keeps the ghosts")
    settings.hideDuringPlayback = True
    _Check(model.Apply(imaging, settings, playing=True) and
           imaging.calls[-1][0] == 0, "a hide on playback sends disabled")
    _Check(not model.Apply(_Imaging(has=False), settings),
           "a library without the entry point is reported")
    _Check(not model.Apply(None, settings), "no library")


def TestPrediction():
    import math

    from pxr import Sdf, Ts, Usd
    import gizmoPreview

    stage = Usd.Stage.CreateInMemory()
    prim = stage.DefinePrim("/Rig/Hand")
    keyed = prim.CreateAttribute("avars:tx", Sdf.ValueTypeNames.Double)
    spline = Ts.Spline("double")
    for time, value in ((0.0, 0.0), (10.0, 10.0)):
        spline.SetKnot(Ts.Knot(typeName="double", time=time, value=value,
                               nextInterp=Ts.InterpLinear))
    keyed.SetSpline(spline)
    sampled = prim.CreateAttribute("avars:ty", Sdf.ValueTypeNames.Double)
    sampled.Set(0.0, 0.0)
    sampled.Set(10.0, 10.0)
    static = prim.CreateAttribute("avars:tz", Sdf.ValueTypeNames.Double)
    static.Set(1.0)

    _Check(model.PredictValue(sampled, 20.0, 5.0, 2.5) == 10.0 and
           model.PredictValue(sampled, 20.0, 5.0, 5.0) == 20.0 and
           model.PredictValue(sampled, 20.0, 5.0, 12.0) == 10.0,
           "samples take the new sample and interpolate linearly")
    _Check(model.PredictValue(static, 7.0, 5.0, 100.0) == 7.0,
           "an unanimated value holds everywhere")
    moved = model.PredictValue(keyed, 20.0, 5.0, 5.0)
    _Check(abs(moved - 20.0) < 1e-9, "the key lands at the frame")
    _Check(model.PredictValue(keyed, 20.0, 5.0, 0.0) == 0.0 and
           model.PredictValue(keyed, 20.0, 5.0, 10.0) == 10.0,
           "the neighbouring keys stay")
    _Check(keyed.GetSpline().GetKnots().keys() == [0.0, 10.0],
           "nothing is authored")
    reshaped = Ts.Spline(spline)
    knot = reshaped.GetKnot(10.0)
    knot.SetValue(30.0)
    reshaped.SetKnot(knot)
    _Check(model.PredictValue(keyed, 5.0, 5.0, 10.0, reshaped) == 30.0,
           "a curve drag's own curve wins")

    sample = gizmoPreview.PreviewSample(
        [(keyed.GetPath(), 20.0), (sampled.GetPath(), 20.0)], stage,
        {sampled.GetPath(): reshaped})
    times, values = model.PredictPreviewFrames(sample, 5.0, [0.0, 10.0])
    _Check(times == [0.0, 10.0] and len(values) == 4,
           "one value per slot per time: %r" % (values,))
    _Check(values[0] == 0.0 and values[1] == 0.0 and values[3] == 30.0,
           "slots in order: %r" % (values,))
    unknown = gizmoPreview.PreviewSample(
        [(Sdf.Path("/Nowhere.avars:tx"), 1.0)], stage, {})
    _, values = model.PredictPreviewFrames(unknown, 5.0, [1.0])
    _Check(len(values) == 1 and math.isnan(values[0]),
           "a slot that cannot be told is NaN")


def main():
    TestDefaultsAndClamps()
    TestNotify()
    TestShownAndApply()
    TestPrediction()
    print("test_onion_skin_model: OK")


if __name__ == "__main__":
    main()
