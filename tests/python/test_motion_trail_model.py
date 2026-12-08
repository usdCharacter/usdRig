#!/usr/bin/env python
import math

import rigexec_test_env

rigexec_test_env.SetupPluginTest()

from pxr import Gf, Sdf, Ts, Usd, UsdGeom  # noqa: E402

import gizmoPreview  # noqa: E402
import motionTrailModel as model  # noqa: E402
import onionSkinModel  # noqa: E402


def _Check(condition, message):
    if not condition:
        raise AssertionError(message)


def _Settings(before=2, after=2, step=1, opacity=0.4):
    settings = onionSkinModel.OnionSkinSettings()
    settings.framesBefore = before
    settings.framesAfter = after
    settings.frameStep = step
    settings.opacity = opacity
    return settings


def TestTimesCoverTheOnionRange():
    settings = _Settings(before=2, after=1, step=3)
    times = model.TrailTimes(10.0, settings)
    _Check(times == [float(t) for t in range(4, 14)],
           "every frame from the first ghost to the last: %r" % times)
    _Check(model.TrailTimes(10.0, _Settings(0, 0)) == [],
           "no range, no trail")
    keys = model.TrailTimes(10.0, settings, keyTimes=[5.5, 2.0, 30.0])
    _Check(5.5 in keys and 2.0 not in keys and 30.0 not in keys,
           "keys inside the range join it: %r" % keys)
    wide = model.TrailTimes(0.0, _Settings(10, 10, 10), maxSamples=24)
    _Check(len(wide) <= 26 and 0.0 in wide and -100.0 in wide and
           100.0 in wide, "a wide range thins but keeps the ghosts: %d"
           % len(wide))


def TestFadeMatchesTheGhosts():
    settings = _Settings(before=3, after=2, step=2, opacity=0.5)
    for i in range(1, 4):
        expected = 0.5 * (1.0 - float(i - 1) / 3)
        _Check(abs(model.Fade(-2 * i, settings) - expected) < 1e-9,
               "ghost %d before fades like the onion skin" % i)
    for i in range(1, 3):
        expected = 0.5 * (1.0 - float(i - 1) / 2)
        _Check(abs(model.Fade(2 * i, settings) - expected) < 1e-9,
               "ghost %d after fades like the onion skin" % i)
    _Check(model.Fade(0, settings) == 1.0, "the current frame is opaque")
    _Check(0.5 < model.Fade(1, settings) < 1.0, "between now and ghost one")
    _Check(model.Fade(-3, settings) > model.Fade(-5, settings),
           "farther frames fade more")
    samples = model.BuildSamples(0.0, [-1.0, 0.0, 1.0], [1.0], settings)
    _Check(samples[0].color == settings.beforeColor and
           samples[2].color == settings.afterColor and
           samples[1].color == model.CURRENT_COLOR, "side colours")
    _Check([s.key for s in samples] == [False, False, True], "keys marked")


def TestWholeTimeline():
    settings = _Settings(before=1, after=1, step=2, opacity=0.5)
    _Check(model.TrailTimes(10.0, settings, timeline=(0.0, 40.0))[0] == 8.0,
           "off, the onion range still decides")
    settings.trailsWholeTimeline = True
    times = model.TrailTimes(10.0, settings, timeline=(0.0, 40.0))
    _Check(times[0] == 0.0 and times[-1] == 40.0 and len(times) == 41,
           "the trail runs from the first frame to the last: %r" % times)
    _Check(model.TrailTimes(10.0, settings, timeline=(0.0, 40.0),
                            maxSamples=12)[-1] == 40.0,
           "a long timeline thins and keeps its ends")
    counts = model.Counts(settings, 10.0, (0.0, 40.0))
    _Check(counts == (5.0, 15.0), "the fade stretches to the ends: %r"
           % (counts,))
    near = model.Fade(-2, settings, counts)
    far = model.Fade(-10, settings, counts)
    _Check(abs(near - 0.5) < 1e-9 and 0.0 < far < near,
           "nearest step keeps the ghost opacity, the first frame fades")
    _Check(model.Fade(30, settings, counts) > 0.0, "the far end stays visible")


def _Curve(stage, path, keys):
    import graphModel
    prim = stage.GetPrimAtPath(path) or stage.DefinePrim(path)
    attr = prim.CreateAttribute("avars:tx", Sdf.ValueTypeNames.Double)
    spline = Ts.Spline("double")
    for time, value in keys:
        spline.SetKnot(Ts.Knot(typeName="double", time=time, value=value,
                               nextInterp=Ts.InterpCurve))
    graphModel.SetTangentType(spline, [t for t, _ in keys],
                              graphModel.TANGENT_SPLINE)
    attr.SetSpline(spline)
    return attr


def TestTangentHandles():
    import graphModel
    import motionTrailTangents as tangents
    stage = Usd.Stage.CreateInMemory()
    attr = _Curve(stage, "/Rig/Ctl", [(0.0, 0.0), (6.0, 6.0), (12.0, 6.0)])
    linear = Gf.Matrix4d(1.0)
    linear.SetScale(Gf.Vec3d(2.0, 1.0, 1.0))
    key = tangents.KeyTangents(
        Sdf.Path("/Rig/Ctl"), 6.0, Gf.Vec3d(12, 0, 0),
        [(attr.GetPath(), Ts.Spline(attr.GetSpline())), (None, None),
         (None, None)], linear, 1.0, 6.0, 6.0)
    slope = key.Slopes(graphModel.SIDE_OUT)[0]
    _Check(abs(slope - 0.5) < 1e-9, "spline slope through neighbours: %g"
           % slope)
    handle = key.Handle(graphModel.SIDE_OUT)
    _Check(abs(handle[0] - (12.0 + 2.0 * 0.5 * 2.0)) < 1e-9,
           "the out handle is a third of the span along the world velocity")
    edited = key.Drag(graphModel.SIDE_OUT, key.Velocity(graphModel.SIDE_OUT),
                      Gf.Vec3d(2.0, 0, 0))
    knot = edited[attr.GetPath()].GetKnot(6.0)
    _Check(abs(knot.GetPostTanSlope() - 1.0) < 1e-9 and
           abs(knot.GetPreTanSlope() - 1.0) < 1e-9,
           "a unified drag moves both sides through the channel map")
    _Check(attr.GetSpline().GetKnot(6.0).GetPostTanSlope() != 1.0,
           "a drag authors nothing")

    _Check(tangents.SetType(stage, [attr.GetPath()], 6.0,
                            graphModel.TANGENT_FLAT) is not None,
           "a tangent type is one edit")
    _Check(attr.GetSpline().GetKnot(6.0).GetPostTanSlope() == 0.0, "flat")
    tangents.ToggleBroken(stage, [attr.GetPath()], 6.0)
    _Check(not graphModel.IsUnified(attr.GetSpline().GetKnot(6.0)),
           "toggle breaks a unified key")
    tangents.ToggleBroken(stage, [attr.GetPath()], 6.0)
    _Check(graphModel.IsUnified(attr.GetSpline().GetKnot(6.0)),
           "and unifies a broken one")
    _Check(tangents.SetType(stage, [attr.GetPath()], 3.0,
                            graphModel.TANGENT_FLAT) is None,
           "no key at the frame, no edit")


def _Stage():
    stage = Usd.Stage.CreateInMemory()
    xform = UsdGeom.Xform.Define(stage, "/Ball")
    op = xform.AddTranslateOp()
    op.Set(Gf.Vec3d(0, 0, 0), 0.0)
    op.Set(Gf.Vec3d(10, 0, 0), 10.0)
    return stage, xform.GetPrim()


def TestPlainPrimTrail():
    stage, prim = _Stage()
    settings = _Settings(before=2, after=2)
    times = model.TrailTimes(5.0, settings)
    trail = model.Trail(prim.GetPath(),
                        model.BuildSamples(5.0, times, [], settings))
    model.FillWorld(stage, [trail], None)
    _Check(trail.Complete(), "an Xform answers every frame")
    xs = [s.world[0] for s in trail.samples]
    _Check(xs == [3.0, 4.0, 5.0, 6.0, 7.0], "the pivot over time: %r" % xs)


def TestHitAndSegments():
    settings = _Settings()
    trail = model.Trail(Sdf.Path("/Ball"), model.BuildSamples(
        0.0, [-1.0, 0.0, 1.0, 2.0], [2.0], settings))
    for i, sample in enumerate(trail.samples):
        sample.world = Gf.Vec3d(i, 0, 0)
    model.Project([trail], lambda w: (w[0] * 100.0, 50.0))
    hit = model.HitTest([trail], 198.0, 52.0)
    _Check(hit is not None and hit[1].time == 1.0, "nearest frame")
    _Check(model.HitTest([trail], 100.0, 50.0) is None,
           "the current frame is the gizmo's")
    _Check(model.HitTest([trail], 260.0, 50.0, radius=70.0)[1].key,
           "a key wins a close call")
    segments = list(model.Segments(trail))
    _Check(len(segments) == 3, "a segment between each pair")
    _Check(segments[0][2] == settings.beforeColor and
           segments[2][2] == settings.afterColor, "segments take the far side")


def TestShownValuesFromAnEditFrame():
    stage = Usd.Stage.CreateInMemory()
    prim = stage.DefinePrim("/Rig/Hand")
    attr = prim.CreateAttribute("avars:tx", Sdf.ValueTypeNames.Double)
    spline = Ts.Spline("double")
    for time, value in ((0.0, 0.0), (10.0, 10.0)):
        spline.SetKnot(Ts.Knot(typeName="double", time=time, value=value,
                               nextInterp=Ts.InterpLinear))
    attr.SetSpline(spline)
    sample = gizmoPreview.PreviewSample([(attr.GetPath(), 30.0)], stage, {},
                                        editTime=10.0)
    shown = onionSkinModel.PredictShownValues(sample, 5.0)
    _Check(len(shown) == 1 and abs(shown[0] - 15.0) < 1e-9,
           "frame 5 shows the curve through the edited key: %r" % shown)
    unknown = gizmoPreview.PreviewSample([(Sdf.Path("/No.avars:tx"), 3.0)],
                                         stage, {}, editTime=10.0)
    _Check(onionSkinModel.PredictShownValues(unknown, 5.0) == [3.0],
           "an untold slot keeps the dragged value")


def TestPushPreviewsTheShownFrame():
    stage = Usd.Stage.CreateInMemory()
    prim = stage.DefinePrim("/Rig/Hand")
    attr = prim.CreateAttribute("avars:tx", Sdf.ValueTypeNames.Double)
    attr.Set(0.0, 0.0)
    attr.Set(10.0, 10.0)

    class Sink(object):
        def __init__(self):
            self.samples = []

        def Begin(self, packed):
            return 1

        def Update(self, values):
            self.samples.append(list(values))
            return True

        def End(self, publish=True):
            return True

    sink = Sink()
    gizmoPreview.SetSink(sink)
    try:
        gizmoPreview.Push({attr.GetPath(): 20.0}, stage=stage, editTime=10.0,
                          shownTime=5.0)
        _Check(sink.samples == [[10.0]],
               "the shown frame interpolates to the edited key: %r"
               % sink.samples)
        last = gizmoPreview.LastSample()
        _Check(last.editTime == 10.0 and last.slots[0][1] == 20.0,
               "the sample keeps the edit frame's value")
        gizmoPreview.Push({attr.GetPath(): 20.0}, stage=stage)
        _Check(sink.samples[-1] == [20.0], "no edit frame, the value itself")
    finally:
        gizmoPreview.End()
        gizmoPreview.SetSink(None)


def main():
    TestTimesCoverTheOnionRange()
    TestFadeMatchesTheGhosts()
    TestPlainPrimTrail()
    TestWholeTimeline()
    TestTangentHandles()
    TestHitAndSegments()
    TestShownValuesFromAnEditFrame()
    TestPushPreviewsTheShownFrame()
    print("test_motion_trail_model: OK")


if __name__ == "__main__":
    main()
