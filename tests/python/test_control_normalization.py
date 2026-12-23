#
# Control normalization: rigexec.set_control_normalization and
# rigexec.calibrate_control.
#
# A normalized control is authored in control units and read by the rig in
# rig units, converted by math movers on its own avars. Applying an offset
# with its values preserved leaves every evaluated frame and every reader of
# the avars where it was, and re-expresses defaults, time samples, splines
# and limits; without it the control's effect scales. Calibration finds a
# factor for a measured amount through interactive overrides and authors
# nothing.
#
import math
import sys

import rigexec_test_env
rigexec_test_env.SetupPluginTest()

from pxr import Plug, Sdf, Usd  # noqa: E402

import rigexec  # noqa: E402

_STAGE = '''#usda 1.0
(
    endTimeCode = 3
    startTimeCode = 1
)
def RigExecRoot "Rig"
{
    def RigExecControl "Ctl"
    {
        double avars:tx = 4 (
            customData = {
                dictionary limits = {
                    dictionary soft = {
                        double minimum = -2
                        double maximum = 6
                    }
                }
            }
        )
        double avars:ty.timeSamples = {1: 2, 3: 6}
        double avars:tz.spline = {
            1: 0; post curve (1, 3),
            3: 8; pre (1, 0),
        }
        double avars:rz = 30
        double rest:tx = 1

        def RigExecControl "Child"
        {
            double rest:ty = 3
        }
    }
    def RigExecControl "Lid"
    {
        double rest:tx = 2
    }
    def RigExecControl "Out"
    {
        custom double avars:raw = 0
        custom double avars:final = 0
    }
    def RigExecJoint "Follower"
    {
    }
    def Scope "Early"
    {
    }
    def Scope "Movers"
    {
        def RigExecParentConstraint "Follow" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Rig/Follower>
            rel rigExec:sources = </Rig/Ctl>
        }
        def RigExecFloatMathMover "Raw" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Rig/Out.avars:raw>
            uniform token rigExec:operation = "blend"
            float inputs:value.connect = </Rig/Ctl.avars:tx>
        }
        def RigExecFloatMathMover "Final" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Rig/Out.avars:final>
            uniform token rigExec:operation = "blend"
            float inputs:value (
                rigExecReadPhase = "final"
            )
            float inputs:value.connect = </Rig/Ctl.avars:ty>
        }
        def RigExecFloatMathMover "Drive" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Rig/Lid.avars:ty>
            uniform token rigExec:operation = "add"
            float inputs:value = 0.5
        }
    }
}
'''

_TIMES = (1.0, 2.0, 3.0)
_FRAMES = (("control", "/Rig/Ctl"), ("control", "/Rig/Ctl/Child"),
           ("joint", "/Rig/Follower"))


def _Check(condition, message):
    if not condition:
        raise AssertionError(message)


def _RegisterSchema():
    if len(sys.argv) > 1:
        Plug.Registry().RegisterPlugins(sys.argv[1])
    _Check(Usd.SchemaRegistry().IsConcrete("RigExecControl"),
           "RigExecControl schema is not registered")


def _Stage():
    layer = Sdf.Layer.CreateAnonymous("normalization.usda")
    layer.ImportFromString(_STAGE)
    return Usd.Stage.Open(layer)


def _Rig(stage):
    rig = rigexec.Rig(stage, "/Rig")
    rig.compile()
    return rig


def _Results(stage):
    """Every frame origin and X axis, and both readers, over the timeline."""
    rig = _Rig(stage)
    results = []
    for time in _TIMES:
        pose = rig.evaluate(time)
        _Check(pose.valid, "invalid pose: %s" % (pose.diagnostics,))
        for kind, path in _FRAMES:
            frame = (pose.control_frame(path) if kind == "control"
                     else pose.joint_frame(path, True))
            results.extend(frame.origin)
            results.extend(frame.x_axis)
        results.append(pose.moved_property("/Rig/Out.avars:raw"))
        results.append(pose.moved_property("/Rig/Out.avars:final"))
    return results


def _Near(a, b, tolerance=1e-5):
    return len(a) == len(b) and all(
        abs(x - y) <= tolerance for x, y in zip(a, b))


def TestOffsetFactors():
    _Check(rigexec.offset_factors() == ((1.0, 1.0, 1.0), (1.0, 1.0, 1.0)),
           "the identity")
    _Check(rigexec.offset_factors(0.2, (180, 0, 0))
           == ((0.2, -0.2, -0.2), (1.0, -1.0, -1.0)), "a half turn about X")
    _Check(rigexec.offset_factors((0.3, 0.3, 2.0), (0, 180, 0))
           == ((-0.3, 0.3, -2.0), (-1.0, 1.0, -1.0)), "a half turn about Y")
    _Check(rigexec.offset_factors(1.0, (0, 180, 180))[1]
           == (1.0, -1.0, -1.0), "Y then Z is a half turn about X")
    for scale, rotate in ((0.0, (0, 0, 0)), (float("nan"), (0, 0, 0)),
                          ((1, 2), (0, 0, 0)), (1.0, (90, 0, 0)),
                          (1.0, (0, 45, 0))):
        try:
            rigexec.offset_factors(scale, rotate)
        except ValueError:
            continue
        raise AssertionError("%r, %r was accepted" % (scale, rotate))


def TestPreserve():
    stage = _Stage()
    ctl = stage.GetPrimAtPath("/Rig/Ctl")
    before = _Results(stage)
    _Check(rigexec.control_normalization(ctl).identity, "no normalization")

    edit = rigexec.set_control_normalization(
        ctl, (0.25, 0.5, 2.0), (180, 0, 0))
    found = rigexec.control_normalization(ctl)
    _Check(found == edit.normalization and edit.previous.identity
           and _Near(found.translate, (0.25, -0.5, -2.0))
           and found.rotate == (1.0, -1.0, -1.0)
           and found.prim == Sdf.Path("/Rig/Normalization/Ctl"),
           "the normalization reads back: %r" % (found,))
    _Check(stage.GetPrimAtPath("/Rig").GetChildrenNames()[-1]
           == "Normalization", "its movers run before every other mover")
    _Check(_Near([edit.value_scale[n] for n in rigexec.normalization
                  .CONVERTED_AVARS if n in edit.value_scale],
                 (4.0, -2.0, -0.5, -1.0, -1.0))
           and "avars:rx" not in edit.value_scale,
           "the value scales: %r" % (edit.value_scale,))
    tx = ctl.GetAttribute("avars:tx")
    _Check(tx.Get() == 16.0, "the default")
    soft = tx.GetCustomDataByKey("limits")["soft"]
    _Check(soft["minimum"] == -8.0 and soft["maximum"] == 24.0,
           "the limits: %r" % (soft,))
    _Check(ctl.GetAttribute("avars:ty").Get(3) == -12.0
           and ctl.GetAttribute("avars:ty").Get(2) == -8.0, "the time samples")
    tz = ctl.GetAttribute("avars:tz")
    _Check(abs(tz.Get(3) + 4.0) < 1e-9 and tz.Get(1) == 0.0, "the knots")
    _Check(ctl.GetAttribute("avars:rz").Get() == -30.0, "a mirrored rotation")
    _Check(len(edit.rescaled) == 4 and not edit.untouched,
           "four specs re-expressed: %r" % (edit,))
    _Check(edit.declared == (Sdf.Path("/Rig/Movers/Raw.inputs:value"),)
           and edit.phased == (Sdf.Path("/Rig/Movers/Final.inputs:value"),)
           and not edit.proxies and not edit.writers,
           "the readers: %r" % (edit,))
    _Check(stage.GetAttributeAtPath("/Rig/Movers/Raw.inputs:value")
           .GetMetadata("rigExecReadPhase") == "/Rig/Normalization/Ctl",
           "an undeclared reader now reads the converted value")
    _Check(_Near(_Results(stage), before),
           "every frame and both readers stay where they were")

    lower = rigexec.set_control_normalization(
        ctl, (0.25, 0.25, 2.0), (180, 0, 0))
    _Check(_Near([lower.value_scale["avars:ty"]], [2.0])
           and len(lower.value_scale) == 1
           and ctl.GetAttribute("avars:ty").Get(3) == -24.0,
           "a second offset replaces the first: %r" % (lower,))
    _Check(_Near(_Results(stage), before), "and still nothing moved")

    again = rigexec.set_control_normalization(
        ctl, 0.5, preserve=False)
    _Check(not again.value_scale and not again.rescaled
           and tx.Get() == 16.0, "values stand: %r" % (again,))
    _Check(_Near(rigexec.control_normalization(ctl).translate,
                 (0.5, 0.5, 0.5))
           and rigexec.control_normalization(ctl).rotate == (1.0, 1.0, 1.0),
           "the offset is replaced, its mirror included")
    pose = _Rig(stage).evaluate(1)
    _Check(abs(pose.control_frame("/Rig/Ctl").origin[0] - 9.0) < 1e-5
           and abs(pose.moved_property("/Rig/Out.avars:raw") - 8.0) < 1e-5,
           "the control and its reader both travel twice as far")


def TestRepeat():
    # The factor is stored in single precision: a repeated call changes
    # nothing, and a new one re-expresses from the factor as requested.
    stage = _Stage()
    ctl = stage.GetPrimAtPath("/Rig/Ctl")
    ty = ctl.GetAttribute("avars:ty")
    rigexec.set_control_normalization(ctl, 0.2)
    _Check(ty.Get(1) == 10.0 and ty.Get(3) == 30.0,
           "the time samples: %r" % (ty.GetTimeSamples(),))
    before = stage.GetRootLayer().ExportToString()
    again = rigexec.set_control_normalization(ctl, 0.2)
    _Check(not again.value_scale and not again.rescaled
           and stage.GetRootLayer().ExportToString() == before,
           "the same offset again changes nothing: %r" % (again,))
    rigexec.set_control_normalization(ctl, 0.1)
    _Check(ty.Get(1) == 20.0 and ty.Get(3) == 60.0
           and ty.GetTimeSamples() == [1.0, 3.0],
           "a new offset re-scales the samples: %r"
           % ([ty.Get(t) for t in ty.GetTimeSamples()],))


def TestWriters():
    stage = _Stage()
    lid = stage.GetPrimAtPath("/Rig/Lid")
    drive = Sdf.Path("/Rig/Movers/Drive")
    edit = rigexec.set_control_normalization(lid, 0.2)
    _Check(edit.writers == (drive,) and not edit.writers_before,
           "a rig mover on the avar runs after the conversion: %r" % (edit,))
    pose = _Rig(stage).evaluate(1)
    _Check(abs(pose.control_frame("/Rig/Lid").origin[1] - 0.5) < 1e-5,
           "so its rig units are not converted")
    stage = _Stage()
    lid = stage.GetPrimAtPath("/Rig/Lid")
    edit = rigexec.set_control_normalization(
        lid, 0.2, parent=stage.GetPrimAtPath("/Rig/Early"))
    _Check(edit.writers == (drive,) and edit.writers_before == (drive,)
           and edit.normalization.prim == Sdf.Path("/Rig/Early/Lid"),
           "movers placed after it are reported: %r" % (edit,))
    pose = _Rig(stage).evaluate(1)
    _Check(abs(pose.control_frame("/Rig/Lid").origin[1] - 0.1) < 1e-5,
           "there the rig's value is converted with the animator's")


def TestAnimationLayers():
    # An animation layer holds control units: it runs before the
    # conversion, whichever of the two was authored first.
    def Layered(stage):
        stage.DefinePrim("/Rig/AnimLayers", "Scope")
        stage.DefinePrim("/Rig/AnimLayers/Fix", "RigExecAnimLayer")
        mover = stage.DefinePrim("/Rig/AnimLayers/Fix/Lid_ty",
                                 "RigExecFloatMathMover")
        mover.AddAppliedSchema("RigExecMoverAPI")
        mover.GetRelationship("rigExec:moves").SetTargets(
            ["/Rig/Lid.avars:ty"])
        mover.GetAttribute("rigExec:operation").Set("add")
        mover.GetAttribute("inputs:value").Set(10.0)
        return mover.GetPath()

    for layers_first in (True, False):
        stage = _Stage()
        if layers_first:
            layer = Layered(stage)
        edit = rigexec.set_control_normalization(
            stage.GetPrimAtPath("/Rig/Lid"), 0.2)
        if not layers_first:
            layer = Layered(stage)
            edit = rigexec.set_control_normalization(
                stage.GetPrimAtPath("/Rig/Lid"), 0.2)
        _Check(edit.layers == (layer,) and not edit.layers_after
               and edit.writers == (Sdf.Path("/Rig/Movers/Drive"),)
               and not edit.writers_before,
               "the layer runs before the conversion: %r" % (edit,))
        pose = _Rig(stage).evaluate(1)
        _Check(abs(pose.control_frame("/Rig/Lid").origin[1] - 2.5) < 1e-5,
               "ten layered units are two rig units, plus the rig's half")

    # A layer added to a scope that already ran after the conversion is
    # put ahead of it again by the next call.
    stage = _Stage()
    stage.DefinePrim("/Rig/AnimLayers", "Scope")
    rigexec.set_control_normalization(stage.GetPrimAtPath("/Rig/Lid"), 0.2)
    _Check(stage.GetPrimAtPath("/Rig").GetChildrenNames()[-1]
           == "Normalization", "no layer yet, so the order stands")
    layer = Layered(stage)
    edit = rigexec.set_control_normalization(
        stage.GetPrimAtPath("/Rig/Lid"), 0.2)
    names = stage.GetPrimAtPath("/Rig").GetChildrenNames()
    _Check(names.index("Normalization") < names.index("AnimLayers")
           and edit.layers == (layer,) and not edit.layers_after,
           "the layer runs before the conversion: %r, %r" % (names, edit))
    pose = _Rig(stage).evaluate(1)
    _Check(abs(pose.control_frame("/Rig/Lid").origin[1] - 2.5) < 1e-5,
           "and reads control units")


def TestLayers():
    stage = _Stage()
    ctl = stage.GetPrimAtPath("/Rig/Ctl")
    session = stage.GetSessionLayer()
    with Usd.EditContext(stage, session):
        ctl.GetAttribute("avars:tx").Set(10.0)
    edit = rigexec.set_control_normalization(ctl, 2.0)
    _Check(len(edit.untouched) == 1
           and edit.untouched[0][0] == session.identifier,
           "an opinion in another layer is reported: %r" % (edit,))
    _Check(ctl.GetAttribute("avars:tx").Get() == 10.0,
           "and is not re-expressed")
    stage = _Stage()
    ctl = stage.GetPrimAtPath("/Rig/Ctl")
    session = stage.GetSessionLayer()
    with Usd.EditContext(stage, session):
        ctl.GetAttribute("avars:tx").Set(10.0)
    edit = rigexec.set_control_normalization(
        ctl, 2.0, layers=(stage.GetRootLayer(), session))
    _Check(not edit.untouched and ctl.GetAttribute("avars:tx").Get() == 5.0,
           "named layers are re-expressed: %r" % (edit,))


def TestRefusals():
    stage = _Stage()
    ctl = stage.GetPrimAtPath("/Rig/Ctl")
    for prim, scale, rotate in (
            (ctl, 0.0, (0, 0, 0)), (ctl, 1.0, (90, 0, 0)),
            (stage.GetPrimAtPath("/Rig/Movers"), 2.0, (0, 0, 0)),
            (stage.GetPrimAtPath("/Rig/Follower"), 2.0, (0, 0, 0))):
        try:
            rigexec.set_control_normalization(prim, scale, rotate)
        except ValueError:
            continue
        raise AssertionError("%s, %r, %r was accepted"
                             % (prim.GetPath(), scale, rotate))
    _Check(rigexec.control_normalization(ctl).identity
           and not stage.GetPrimAtPath("/Rig/Normalization"),
           "a refusal authors nothing")
    child = stage.GetPrimAtPath("/Rig/Ctl/Child")
    child.GetAttribute("avars:tx").AddConnection("/Rig/Ctl.avars:tx")
    try:
        rigexec.set_control_normalization(child, 2.0)
    except ValueError:
        pass
    else:
        raise AssertionError("a proxy's values were re-expressed")
    edit = rigexec.set_control_normalization(ctl, 2.0)
    _Check(edit.proxies == (Sdf.Path("/Rig/Ctl/Child.avars:tx"),)
           and not child.GetAttribute("avars:tx")
           .HasAuthoredMetadata("rigExecReadPhase"),
           "a proxy of a normalized avar is reported, not rewired")


def TestProxy():
    # A proxy shows the animator's number: it reads control units, so its
    # own control moves by them while the source keeps its place.
    stage = _Stage()
    lid = stage.GetPrimAtPath("/Rig/Lid")
    out = stage.GetPrimAtPath("/Rig/Out")
    lid.GetAttribute("avars:tx").Set(1.0)
    out.GetAttribute("avars:tx").AddConnection("/Rig/Lid.avars:tx")

    def Origins():
        pose = _Rig(stage).evaluate(1)
        _Check(pose.valid, "invalid pose: %s" % (pose.diagnostics,))
        return (pose.control_frame("/Rig/Lid").origin[0],
                pose.control_frame("/Rig/Out").origin[0])

    _Check(_Near(Origins(), (3.0, 1.0)), "the proxy follows its source")
    edit = rigexec.set_control_normalization(lid, 0.2)
    _Check(edit.proxies == (Sdf.Path("/Rig/Out.avars:tx"),)
           and lid.GetAttribute("avars:tx").Get() == 5.0
           and not out.GetAttribute("avars:tx")
           .HasAuthoredMetadata("rigExecReadPhase"),
           "the proxy is reported and left alone: %r" % (edit,))
    _Check(_Near(Origins(), (3.0, 5.0)),
           "the source stays, the proxy moves by control units")


def TestCalibrate():
    stage = _Stage()
    ctl = stage.GetPrimAtPath("/Rig/Ctl")
    before = stage.GetRootLayer().ExportToString()
    rig = _Rig(stage)

    def Height(pose):
        return pose.joint_frame("/Rig/Follower", True).origin[1]

    found = rigexec.calibrate_control(rig, ctl, "ty", 10.0, 0.4, Height,
                                      time=1)
    _Check(found.converged and abs(found.factor - 0.04) < 1e-6
           and abs(found.measured - 0.4) < 1e-6 and found.previous == 1.0,
           "ten units move the follower 0.4: %r" % (found,))
    _Check(not rig.has_interactive_overrides
           and stage.GetRootLayer().ExportToString() == before
           and stage.GetSessionLayer().empty,
           "calibration authored nothing and left no override")

    # A quantity a connection to the avar drives calibrates the same way.
    def Raw(pose):
        return pose.moved_property("/Rig/Out.avars:raw")

    read = rigexec.calibrate_control(rig, ctl, "tx", 10.0, -2.0, Raw)
    _Check(read.converged and abs(read.factor + 0.2) < 1e-6,
           "a mirrored reader: %r" % (read,))

    # A response that is not linear is refined.
    def Bent(pose):
        y = Height(pose)
        return y + 0.5 * y * y

    bent = rigexec.calibrate_control(rig, ctl, "avars:ty", 10.0, 0.4, Bent,
                                     time=1, max_iterations=20)
    wanted = (math.sqrt(1.8) - 1.0) / 10.0
    _Check(bent.converged and abs(bent.factor - wanted) < 1e-6,
           "a bent measure: %r wanted %r" % (bent, wanted))

    for channel, measure in (("tx", lambda pose: 1.0), ("avars:sx", Height),
                             ("avars:raw", Height)):
        try:
            rigexec.calibrate_control(rig, ctl, channel, 10.0, 0.4, measure)
        except ValueError:
            continue
        raise AssertionError("%s was calibrated" % channel)
    _Check(not rig.has_interactive_overrides, "a refusal clears the overrides")

    rigexec.set_control_normalization(ctl, (1.0, found.factor, 1.0))
    _Check(abs(ctl.GetAttribute("avars:ty").Get(1) - 50.0) < 1e-3,
           "the stored value is re-expressed")
    rig = _Rig(stage)
    rig.set_interactive_overrides([("/Rig/Ctl", "avars:ty", 10.0)])
    _Check(abs(Height(rig.evaluate(1)) - 0.4) < 1e-5,
           "and ten units now move the follower 0.4")
    again = rigexec.calibrate_control(rig, ctl, "ty", 5.0, 0.4, Height)
    _Check(abs(again.previous - 0.04) < 1e-6
           and abs(again.factor - 0.08) < 1e-6,
           "a normalized control calibrates from its factor: %r" % (again,))


def main():
    _RegisterSchema()
    groups = [
        ("offset factors", TestOffsetFactors),
        ("preserved values", TestPreserve),
        ("repeated offsets", TestRepeat),
        ("other writers", TestWriters),
        ("animation layers", TestAnimationLayers),
        ("layers", TestLayers),
        ("refusals", TestRefusals),
        ("proxies", TestProxy),
        ("calibration", TestCalibrate),
    ]
    for name, fn in groups:
        fn()
        print("  ok: %s" % name)
    print("RIGEXEC_CONTROL_NORMALIZATION_OK (%d groups)" % len(groups))
    return 0


if __name__ == "__main__":
    sys.exit(main())
