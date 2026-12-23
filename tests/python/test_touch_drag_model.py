#!/usr/bin/env python
"""
Headless test for plugin/touchPose/touchDragModel.py: what a RigExecTouchDrag
under a touch region reads as, and what a pull on it does to the avars.

Everything runs on an in-memory cube and a small rig, with no Qt, no usdview
and no GL. The mouse, undo and the viewport are asserted in
tests/testUsdviewTouchDrag.py.

Usage: test_touch_drag_model.py [schema resource dir]
"""
import math
import os
import sys
import tempfile

# Sibling module: this script's own directory is sys.path[0]. It must run
# before the pxr import so pxr resolves from the configured USD install.
import rigexec_test_env

rigexec_test_env.SetupPluginTest()

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(_ROOT, "plugin", "touchPose"))

from pxr import Gf, Sdf, Usd  # noqa: E402

import touchDragModel as model  # noqa: E402
import touchPoseModel  # noqa: E402
from touchpose import usdexport  # noqa: E402


def _Check(condition, message):
    if not condition:
        raise AssertionError(message)


def _Near(a, b, slack=1e-6):
    return abs(a - b) <= slack


_STAGE = """#usda 1.0
(
    upAxis = "Y"
)
def Mesh "Body"
{
    point3f[] points = [(-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1),
        (-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1)]
    int[] faceVertexCounts = [4, 4, 4, 4, 4, 4]
    int[] faceVertexIndices = [0, 1, 2, 3, 5, 4, 7, 6, 1, 5, 6, 2,
        4, 0, 3, 7, 3, 2, 6, 7, 4, 5, 1, 0]
}
def RigExecRoot "Rig"
{
    def RigExecControl "Head"
    {
        double avars:tx = 0 (
            customData = { dictionary limits = { dictionary hard = {
                double minimum = -2
                double maximum = 2 } } }
        )
        double avars:ry = 0
        custom double avars:smile = 0 (
            customData = { dictionary limits = { dictionary hard = {
                double minimum = 0
                double maximum = 1 } } }
        )
        custom double avars:frown = 0 (
            customData = { dictionary limits = { dictionary hard = {
                double minimum = 0
                double maximum = 1 } } }
        )
        custom double avars:driven = 0
        double avars:driven.connect = </Rig/Head.dial>
        custom double avars:proxy = 0
        double avars:proxy.connect = </Rig/Head.avars:tx>
        custom double dial = 0
    }
    def RigExecTouchRegions "Touch"
    {
        rel rigExec:touch:mesh = </Body>
        def Scope "Callbacks"
        {
            def RigExecWidgetCallback "Slide"
            {
                uniform token rigExec:callback:event = "drag"
                uniform token[] rigExec:callback:ops = ["slideDelta", "clamp"]
            }
            def RigExecWidgetCallback "Turn"
            {
                uniform token rigExec:callback:event = "drag"
                uniform token[] rigExec:callback:ops = ["angleDelta", "clamp"]
            }
            def RigExecWidgetCallback "Reset"
            {
                uniform token rigExec:callback:event = "click"
                uniform token[] rigExec:callback:ops = ["reset"]
            }
        }
        def RigExecTouchRegion "Front_touch"
        {
            uniform int[] rigExec:touch:faces = [0]
            def RigExecTouchDrag "Up"
            {
                uniform double3 rigExec:touch:direction = (0, 1, 0)
                uniform double rigExec:touch:travel = 4
                rel rigExec:widget:drives = [</Rig/Head.avars:smile>,
                    </Rig/Head.avars:frown>]
                uniform double2[] rigExec:widget:driveRanges = [(-1, 1),
                    (1, -1)]
                uniform double2 rigExec:widget:range = (-1, 1)
                uniform double rigExec:widget:default = 0
                rel rigExec:widget:callbacks = [
                    </Rig/Touch/Callbacks/Slide>,
                    </Rig/Touch/Callbacks/Reset>]
            }
            def RigExecTouchDrag "Across"
            {
                rel rigExec:widget:drives = </Rig/Head.avars:ry>
                rel guide:source = </Rig/Head>
                rel rigExec:widget:callbacks = </Rig/Touch/Callbacks/Turn>
            }
        }
        def RigExecTouchRegion "Back_touch"
        {
            uniform int[] rigExec:touch:faces = [1]
            rel rigExec:touch:control = </Rig/Head>
        }
        def RigExecTouchRegion "Nothing_touch"
        {
            uniform int[] rigExec:touch:faces = [4]
        }
    }
}
"""

_FRONT = "/Rig/Touch/Front_touch"
_SMILE = Sdf.Path("/Rig/Head.avars:smile")
_FROWN = Sdf.Path("/Rig/Head.avars:frown")
_RY = Sdf.Path("/Rig/Head.avars:ry")
_WIDTH, _HEIGHT = 800, 600


# A prim does not keep its stage alive, and most tests hold only prims.
_OPEN = []


def _Stage(*edits):
    layer = Sdf.Layer.CreateAnonymous("drag.usda")
    layer.ImportFromString(_STAGE)
    stage = Usd.Stage.Open(layer)
    _OPEN.append(stage)
    for path, value in edits:
        path = Sdf.Path(path)
        prim = stage.GetPrimAtPath(path.GetPrimPath())
        relationship = prim.GetRelationship(path.name)
        if relationship:
            relationship.SetTargets([Sdf.Path(v) for v in value])
        else:
            _Check(prim.GetAttribute(path.name).Set(value), str(path))
    return stage


def _View(degrees=0.0, tilt=0.0, distance=20.0):
    """A camera orbiting the origin, looking at it."""
    turn = (Gf.Matrix4d().SetTranslate(Gf.Vec3d(0, 0, distance))
            * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), -tilt))
            * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0),
                                                  degrees)))
    frustum = Gf.Frustum()
    frustum.SetPerspective(40.0, float(_WIDTH) / _HEIGHT, 0.1, 1000.0)
    frustum.SetPositionAndRotationFromMatrix(turn)
    return model.View(frustum, _WIDTH, _HEIGHT)


def _Drag(ops=("slideDelta", "clamp"), drives=None, settings=None, **fields):
    drives = drives or [model.Drive("/Rig/Head.avars:tx", limits=(-2, 2))]
    fields.setdefault("travel", 4.0)
    return model.TouchDrag(
        "/Rig/Touch/R/D", drives=drives,
        callbacks=[model.Callback("/C", "drag", ops, settings)], **fields)


def _Pull(track, start, *amounts):
    """The values for pulls of so many units along one track."""
    gesture = model.Gesture([track], start)
    size = track.gradient[0] ** 2 + track.gradient[1] ** 2
    result = []
    for amount in amounts:
        # The shortest pixel motion worth `amount`.
        result.append(gesture.Values(track.gradient[0] * amount / size,
                                     track.gradient[1] * amount / size))
    return result


def TestReading():
    drags = model.ReadDrags(_Stage().GetPrimAtPath(_FRONT))
    _Check([d.name for d in drags] == ["Up", "Across"], "both, in order")
    _Check(not model.Report(drags), "nothing wrong: %s" % model.Report(drags))
    up, across = drags
    _Check(up.space == "surface" and up.travel == 4 and up.up == "Y",
           "the schema's fallbacks read")
    _Check([d.path for d in up.drives] == [_SMILE, _FROWN], "its drives")
    _Check([d.name for d in up.drives] == ["Head smile", "Head frown"],
           "named by control and avar: %s" % [d.name for d in up.drives])
    _Check([d.rest for d in up.drives] == [0, 0],
           "the default in the middle of the range is both avars at 0")
    _Check(across.source == "/Rig/Head" and across.answers_drag, "a turn")
    _Check(model.ClickValues(drags) == {_SMILE: 0.0, _FROWN: 0.0},
           "a click resets the avars of the drag that says so, and no more")

    touch = touchPoseModel.TouchModel.FromStage(_Stage(), "/Body")
    _Check(sorted(r.name for r in touch.regions)
           == ["Back_touch", "Front_touch"],
           "a region with drags and no control is kept, one with neither is "
           "not: %s" % [r.name for r in touch.regions])
    turn = model.ReadDrags(_Stage(
        (_FRONT + "/Across.rigExec:widget:drives", ["/Rig/Head.avars:proxy"])
    ).GetPrimAtPath(_FRONT))[1]
    _Check([d.path for d in turn.drives] == ["/Rig/Head.avars:tx"],
           "a proxy avar is moved where its value lives: %s" % turn.drives)
    print("reading: drags, their drives and control-less regions OK")


def TestProblems():
    drives = _FRONT + "/Across.rigExec:widget:drives"
    cases = [
        ((drives, []), "drives no avar"),
        ((drives, ["/Rig/Head.avars:none"]), "no avar at"),
        ((drives, ["/Rig/Head.dial"]), "not an avar"),
        ((drives, ["/Rig/Head.avars:driven"]), "a mover writes"),
        ((_FRONT + "/Across.guide:source", ["/Rig/Gone"]), "no guide:source"),
        ((_FRONT + "/Across.guide:source", []), "needs a guide:source"),
        ((_FRONT + "/Across.rigExec:widget:callbacks", []), "no callback"),
        ((_FRONT + "/Across.rigExec:touch:direction", Gf.Vec3d(0, 0, 0)),
         "no length"),
        ((_FRONT + "/Across.rigExec:touch:direction", Gf.Vec3d(0, 0, 1)),
         "only frame space"),
        ((_FRONT + "/Across.rigExec:touch:space", "sideways"), "no space"),
        ((_FRONT + "/Up.rigExec:touch:travel", 0.0), "above zero"),
        ((_FRONT + "/Up.rigExec:widget:driveRanges", [Gf.Vec2d(0, 1)]),
         "1 driveRanges for 2 drives"),
        (("/Rig/Touch/Callbacks/Turn.rigExec:callback:ops",
          ["angleDelta", "wobble"]), "no op named wobble"),
        (("/Rig/Touch/Callbacks/Turn.rigExec:callback:ops", ["grabPoint"]),
         "drawn handle"),
        (("/Rig/Touch/Callbacks/Turn.rigExec:callback:ops", ["clamp"]),
         "no change to map"),
    ]
    for edit, words in cases:
        drags = model.ReadDrags(_Stage(edit).GetPrimAtPath(_FRONT))
        dead = [d for d in drags if d.problem]
        _Check(len(dead) == 1 and words in dead[0].problem,
               "%s: expected %r, got %s" % (edit, words,
                                            [d.problem for d in dead]))
        _Check(not dead[0].answers_drag, "a drag with a problem is dead")
    print("problems: %d broken drags are dead and say why OK" % len(cases))


def TestSurfaceFeel():
    """The skin under the pointer decides, and the camera does not."""
    point, normal = Gf.Vec3d(0.2, 0.3, 1), Gf.Vec3d(0, 0, 1)
    for way, world in (((1, 0, 0), Gf.Vec3d(1, 0, 0)),
                       ((0, 1, 0), Gf.Vec3d(0, 1, 0))):
        for degrees, tilt in ((0, 0), (40, 0), (-55, 20), (10, 60)):
            view = _View(degrees, tilt)
            track = model.Track(_Drag(direction=way), view, point, normal)
            a, b = view.Project(point), view.Project(point + world * 1e-3)
            amount = track.Amount(b[0] - a[0], b[1] - a[1])
            _Check(_Near(amount, 1e-3, 1e-6),
                   "following the skin by 0.001 along %s from %s reads as "
                   "it: %g" % (way, (degrees, tilt), amount))
            other = Gf.Vec3d(world[1], world[0], 0)
            b = view.Project(point + other * 1e-3)
            _Check(abs(track.Amount(b[0] - a[0], b[1] - a[1])) < 1e-6,
                   "and a pull across it reads as nothing")

    # From behind, right on the back of the character is the character's
    # left, and it is still to the right of whoever faces the skin.
    back = model.Track(_Drag(), _View(180), Gf.Vec3d(0, 0, -1),
                       Gf.Vec3d(0, 0, -1))
    _Check(back.Amount(100, 0) > 0 and _Near(back.axis[0], -1, 1e-9),
           "x runs to the viewer's right on the back too")

    # Nearly edge on, the pull is eased and never blows up.
    face_on = model.Track(_Drag(), _View(0), point, normal)
    most = max(abs(model.Track(_Drag(), _View(d), point, normal)
                   .Amount(100, 0)) for d in range(0, 90))
    _Check(most < 3.2 * face_on.Amount(100, 0),
           "a grazing view is at most about three times as fast, got %g"
           % (most / face_on.Amount(100, 0)))

    # The top of a head faces along `up`, so the viewport says which way up.
    top = model.Track(_Drag(direction=(0, 1, 0)), _View(0, 50),
                      Gf.Vec3d(0, 1, 0), Gf.Vec3d(0, 1, 0))
    _Check(top.Amount(0, -100) > 0, "up the screen is up there")
    print("surface: same pull, same change from any camera OK")


def TestSpaces():
    point, normal = Gf.Vec3d(0, 0, 1), Gf.Vec3d(0, 0, 1)
    frame = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), 90))
    along = model.Track(_Drag(space="frame"), _View(0), point, normal, frame)
    _Check(along.Amount(0, -100) > 0 and _Near(along.Amount(100, 0), 0),
           "the frame's X points up here, so pulling up raises it")
    end_on = model.Track(_Drag(space="frame", direction=(0, 0, 1)), _View(0),
                         Gf.Vec3d(0, 0, 1), normal)
    _Check(_Near(end_on.Amount(100, 100), 0, 1e-3),
           "an axis at the camera cannot be pulled")
    for degrees in (0, 180):
        screen = model.Track(_Drag(space="screen"), _View(degrees), point,
                             normal)
        _Check(screen.Amount(50, 0) > 0 and _Near(screen.Amount(0, 50), 0),
               "screen space is the viewport's from %s" % degrees)
    _Check(model.Track(_Drag(space="screen", direction=(0, 1, 0)), _View(0),
                       point, normal).Amount(0, -50) > 0, "and Y is up")

    # A drag along each axis: together they carry the point to the pointer.
    for degrees, tilt in ((0, 0), (40, 25), (75, -10), (180, 60)):
        view = _View(degrees, tilt)
        axes = [Gf.Vec3d(1, 0, 0), Gf.Vec3d(0, 1, 0), Gf.Vec3d(0, 0, 1)]
        tracks = [model.Track(_Drag(space="frame", direction=tuple(a)), view,
                              point, normal) for a in axes]
        model.Gesture(tracks, {"/Rig/Head.avars:tx": 0.0})
        for dx, dy in ((3.0, 0.0), (0.0, 3.0), (2.0, -2.0)):
            moved = point
            for axis, track in zip(axes, tracks):
                moved = moved + axis * track.Amount(dx, dy)
            a, b = view.Project(point), view.Project(moved)
            _Check(_Near(b[0] - a[0], dx, 0.05)
                   and _Near(b[1] - a[1], dy, 0.05),
                   "the point follows the pointer from %s, %s: %s"
                   % (degrees, tilt, (b[0] - a[0], b[1] - a[1])))
    twice = [model.Track(_Drag(space="frame", direction=(x, 0, 0)), _View(0),
                         point, normal) for x in (1, -1)]
    alone = twice[0].Amount(100, 0)
    model.Gesture(twice, {"/Rig/Head.avars:tx": 0.0})
    _Check(_Near(twice[0].Amount(100, 0), alone)
           and _Near(twice[1].Amount(100, 0), -alone),
           "two drags along one axis each get all of it")
    print("spaces: frame and screen OK")


def TestSlide():
    track = model.Track(_Drag(), _View(0), Gf.Vec3d(0, 0, 1),
                        Gf.Vec3d(0, 0, 1))
    path = Sdf.Path("/Rig/Head.avars:tx")
    out = _Pull(track, {path: 0.5}, 1, -1, 100, -100, 0)
    _Check(all(_Near(v[path], e) for v, e in
               zip(out, (1.5, -0.5, 2, -2, 0.5))),
           "a travel of 4 crosses a span of 4, clamps at both limits and "
           "comes back: %s" % out)
    _Check(model.Gesture([track], {path: 0.5}).Values(0, 0) == {},
           "a press that does not move writes nothing")
    # Outside the limits already: a pull may bring it back, not jump it.
    out = _Pull(track, {path: 3.0}, 0.001, -0.5)
    _Check(out[1][path] <= 2.5, "back towards the range: %s" % out)
    # A mesh drawn twice as large takes twice the pull.
    large = model.Track(_Drag(), _View(0), Gf.Vec3d(0, 0, 1),
                        Gf.Vec3d(0, 0, 1), scale=2.0)
    _Check(_Near(_Pull(large, {path: 0.0}, 1)[0][path], 0.5),
           "travel is in the mesh's own units")
    snapped = model.Track(
        _Drag(("slideDelta", "snap"), settings={("snap", "step"): 0.5}),
        _View(0), Gf.Vec3d(0, 0, 1), Gf.Vec3d(0, 0, 1))
    _Check(_Near(_Pull(snapped, {path: 0.0}, 0.7)[0][path], 0.5), "snap")
    print("slide: range, limits, scale, snap OK")


def TestTwoWays():
    """Up raises one shape and down another, through the resting pose."""
    up = model.ReadDrags(_Stage().GetPrimAtPath(_FRONT))[0]
    track = model.Track(up, _View(0), Gf.Vec3d(0, 0, 1), Gf.Vec3d(0, 0, 1))
    rest = {_SMILE: 0.0, _FROWN: 0.0}
    out = _Pull(track, rest, 1, 2, -1, -2, 0)
    _Check([(round(v.get(_SMILE, 0), 6), round(v.get(_FROWN, 0), 6))
            for v in out] == [(0.5, 0), (1, 0), (0, 0.5), (0, 1), (0, 0)],
           "half up, all up, half down, all down, back: %s" % out)
    # Starting from a smile, a pull down first undoes it.
    out = _Pull(track, {_SMILE: 0.5, _FROWN: 0.0}, -1, -2)
    _Check(_Near(out[0][_SMILE], 0) and _Near(out[0].get(_FROWN, 0), 0)
           and _Near(out[1][_FROWN], 0.5),
           "through the middle with nothing lost: %s" % out)
    ends = model.Gesture([track], rest).Ends()[0]
    _Check([(d.path, s) for d, s in ends[1]] == [(_SMILE, 1)]
           and [(d.path, s) for d, s in ends[2]] == [(_FROWN, 1)],
           "and the hint names each end's own avar")
    full = model.Gesture([track], {_SMILE: 1.0, _FROWN: 0.0}).Ends()[0]
    _Check(full[1] == [], "an end with nowhere to go is empty")
    print("two ways: opposite avars on one drag OK")


def TestTurn():
    """angleDelta turns the avar by what the skin itself would turn."""
    drag = _Drag(("angleDelta", "clamp"), source="/Rig/Head", travel=0.0,
                 drives=[model.Drive(_RY)])
    for radius in (1.0, 3.0):
        track = model.Track(drag, _View(0), Gf.Vec3d(0, 0, radius),
                            Gf.Vec3d(0, 0, 1))
        got = _Pull(track, {_RY: 10.0}, 0.1)[0][_RY]
        _Check(_Near(got, 10.0 + math.degrees(0.1 / radius), 1e-6),
               "an arc of 0.1 at %g: %g" % (radius, got))
    near = model.Track(drag, _View(0), Gf.Vec3d(0, 0, 0.01),
                       Gf.Vec3d(0, 0, 1), reach=2.0)
    _Check(_Near(near.Angle(0.1), math.degrees(0.1 / (model.NEAR * 2.0)),
                 1e-6), "skin at the joint does not spin it")
    print("turn: the skin keeps up with the pointer OK")


def TestGesture():
    """Two drags of one region answer together; fine control never jumps."""
    drags = model.ReadDrags(_Stage().GetPrimAtPath(_FRONT))
    view = _View(0)
    tracks = [model.Track(d, view, Gf.Vec3d(0, 0, 1), Gf.Vec3d(0, 0, 1))
              for d in drags]
    start = {_SMILE: 0.0, _FROWN: 0.0, _RY: 0.0}
    gesture = model.Gesture(tracks, start)
    _Check([d.path for d in gesture.drives] == [_SMILE, _FROWN, _RY],
           "every avar, once")
    both = gesture.Values(30, -30)
    _Check(both[_SMILE] > 0 and both[_RY] > 0, "a diagonal does both")
    gesture = model.Gesture(tracks, start)
    before = gesture.MoveTo(40, 0)[_RY]
    _Check(_Near(gesture.MoveTo(40, 0, True)[_RY], before),
           "pressing the fine key moves nothing")
    after = gesture.MoveTo(50, 0, True)[_RY]
    _Check(_Near(after - before, before / 40 * 10 * model.FINE, 1e-9),
           "and slows what follows")
    # Two drags on one avar add.
    twice = [tracks[1], model.Track(drags[1], view, Gf.Vec3d(0, 0, 1),
                                    Gf.Vec3d(0, 0, 1))]
    _Check(_Near(model.Gesture(twice, start).Values(10, 0)[_RY],
                 2 * model.Gesture(tracks, start).Values(10, 0)[_RY]),
           "changes on one avar add")
    print("gesture: two drags, fine control, sums OK")


def TestMeshFrame():
    stage = _Stage()
    matrix, scale = model.MeshFrame(stage, "/Body", Usd.TimeCode.Default())
    _Check(matrix == Gf.Matrix4d(1.0) and _Near(scale, 1), "an unmoved mesh")
    normal = model.FaceNormal([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)],
                              matrix)
    _Check(_Near(normal[2], 1), "a face's own winding: %s" % normal)
    _Check(model.FaceNormal([(0, 0, 0)] * 3, matrix) is None,
           "a face with no area has none")
    touch = touchPoseModel.TouchModel.FromStage(stage, "/Body")
    _Check([tuple(p) for p in touch.FacePoints(2)]
           == [(1, -1, 1), (1, -1, -1), (1, 1, -1), (1, 1, 1)],
           "a face's points, by its index: %s" % (touch.FacePoints(2),))
    print("mesh: frames and face normals OK")


def TestSaveKeepsDrags():
    """Repainting a file must not lose the drags authored in it."""
    with tempfile.TemporaryDirectory() as folder:
        path = os.path.join(folder, "regions.usda")
        layer = Sdf.Layer.CreateNew(path)
        layer.ImportFromString(_STAGE)
        layer.Save()
        stage = Usd.Stage.Open(layer)
        before = model.ReadDrags(stage.GetPrimAtPath(_FRONT))
        color = Gf.Vec3f(1, 0, 0)
        usdexport.save_regions(
            path, "/Body", [("Front_touch", None, color, 0, [0, 2])],
            scope_path="/Rig/Touch")
        del stage, layer
        saved = Sdf.Layer.FindOrOpen(path)
        scope = saved.GetPrimAtPath("/Rig/Touch")
        front = saved.GetPrimAtPath(_FRONT)
        _Check(list(front.properties["rigExec:touch:faces"].default)
               == [0, 2], "the painted faces are saved")
        _Check([c.name for c in front.nameChildren] == ["Up", "Across"],
               "with both drags: %s" % [c.name for c in front.nameChildren])
        _Check("Callbacks" in scope.nameChildren
               and len(scope.nameChildren["Callbacks"].nameChildren) == 3,
               "and the callbacks they share")
        _Check("Back_touch" not in scope.nameChildren,
               "a region dropped by the save stays dropped")
        up = front.nameChildren["Up"]
        _Check(up.properties["rigExec:touch:travel"].default == 4
               and len(before) == 2, "value for value")
    print("save: repainting keeps the drags OK")


def main():
    TestReading()
    TestProblems()
    TestSurfaceFeel()
    TestSpaces()
    TestSlide()
    TestTwoWays()
    TestTurn()
    TestGesture()
    TestMeshFrame()
    TestSaveKeepsDrags()
    print("OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
