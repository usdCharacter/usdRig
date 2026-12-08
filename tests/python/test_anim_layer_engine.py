#
# Animation layers, checked against RigExec itself.
#
# The usdview Animation Layers panel (plugin/rigExecUsdview/animLayerModel.py)
# authors each layer as float math movers that RigExec runs live. The model
# also computes the blend in Python, for the Avar Editor and the gizmo's
# readouts, and solves each key so the blend shows what the artist set.
# Both are only right if they agree with the evaluator. This checks:
#
#   - tests/fixtures/anim_layers.usda blends in RigExec as the model says,
#     at several frames, with an animated influence and a disabled mover;
#   - a key routed through the stack (as the gizmo and the Avar Editor key,
#     inside one Sdf.ChangeBlock) makes RigExec show the keyed value, on a
#     layer that already animates the avar and on one that gets a new mover;
#   - a drag preview's overrides (the layer movers held at zero weight, the
#     avar at the dragged value) make RigExec show the dragged value.
#
# argv[1]: the RigExec schema resources directory.
#
import os
import sys

import rigexec_test_env

rigexec_test_env.SetupPluginTest()

from pxr import Plug, Sdf, Usd  # noqa: E402

import animLayerModel as model  # noqa: E402

FIXTURE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       os.pardir, "fixtures", "anim_layers.usda")
RIG = Sdf.Path("/LayerAsset/Rig")
CTRL = Sdf.Path("/LayerAsset/Rig/Controls/Ctrl")
TX = CTRL.AppendProperty("avars:tx")
TY = CTRL.AppendProperty("avars:ty")
SX = CTRL.AppendProperty("avars:sx")
FRAMES = (1.0, 2.5, 5.5, 10.0)
# The movers compute in float.
TOLERANCE = 1e-4


def _Check(condition, message):
    if not condition:
        raise AssertionError(message)


def _Stage():
    """The fixture, with edits going to its session layer."""
    stage = Usd.Stage.Open(FIXTURE)
    _Check(stage, "the fixture opens")
    stage.SetEditTarget(Usd.EditTarget(stage.GetSessionLayer()))
    return stage


def _Rig(stage):
    import _rigexec
    rig = _rigexec.Rig(stage, str(RIG))
    # compile() raises with the compiler's errors when the rig fails.
    rig.compile()
    return rig


def _Final(stage, pose, path, time):
    """The avar as every reader sees it: moved, else authored."""
    _Check(pose.valid, "the pose at %g is valid" % time)
    moved = pose.moved_properties()
    if str(path) in moved:
        return float(moved[str(path)])
    return float(stage.GetAttributeAtPath(path).Get(Usd.TimeCode(time)))


def _Close(got, want, what):
    _Check(abs(got - want) <= TOLERANCE,
           "%s: RigExec %r, expected %r" % (what, got, want))


def TestFixtureMatchesTheModel():
    stage = _Stage()
    stack = model.Find(stage, RIG)
    _Check(stack is not None, "the fixture has a layer stack")
    _Check([l.name for l in stack.Layers()] == ["Base", "Fix"],
           "Base is the bottom layer, Fix the top")
    rig = _Rig(stage)
    for t in FRAMES:
        pose = rig.evaluate(t)
        w = (t - 1.0) / 9.0
        expected = {TX: (t - 1.0) + 0.5 * (4.0 - (t - 1.0)) + 2.0 * w,
                    SX: 1.0 + w,
                    TY: 0.0}
        for path, want in expected.items():
            got = _Final(stage, pose, path, t)
            _Close(got, want, "%s at %g" % (path.name, t))
            _Close(float(stack.Evaluate(path, t)), got,
                   "the model's %s at %g" % (path.name, t))
    print("  ok: the fixture blends in RigExec as the model computes it")


def _RoutedKey(stage, path, value, time):
    """Key as the gizmo and the Avar Editor do: plan, then write inside
    one change block."""
    routed = model.RoutedWrites(stage.GetAttributeAtPath(path), value,
                                Usd.TimeCode(time))
    _Check(routed is not None, "the stack routes a key on %s" % path)
    writes, warning = routed
    with Sdf.ChangeBlock():
        for write in writes:
            write()
    _Check(warning() is None, "the key on %s was made: %s"
           % (path, warning()))


def TestKeysShowInRigExec():
    stage = _Stage()
    stack = model.Find(stage, RIG)

    # Fix (the active combine layer) already animates tx; its influence is
    # 4/9 at frame 5.
    _RoutedKey(stage, TX, 20.0, 5.0)
    # Base (replace, half influence) has no mover on ty yet.
    stack.SetActive(stack.Layers()[0].key)
    _RoutedKey(stage, TY, 5.0, 3.0)
    _Check(model.Find(stage, RIG).Layers()[0].Movers().get(TY) is not None,
           "the key made a mover for ty on Base")

    rig = _Rig(stage)
    _Close(_Final(stage, rig.evaluate(5.0), TX, 5.0), 20.0,
           "tx keyed to 20 at 5")
    _Close(_Final(stage, rig.evaluate(3.0), TY, 3.0), 5.0,
           "ty keyed to 5 at 3")
    stack = model.Find(stage, RIG)
    for t in FRAMES:
        pose = rig.evaluate(t)
        for path in (TX, TY, SX):
            _Close(float(stack.Evaluate(path, t)),
                   _Final(stage, pose, path, t),
                   "the model's %s at %g after keying" % (path.name, t))
    print("  ok: routed keys show in RigExec, on old and new movers")


def TestDragPreview():
    stage = _Stage()
    rig = _Rig(stage)
    dragged = 30.0
    extra = model.PreviewOverrides({TX: dragged}, stage)
    _Check(len(extra) == 2, "both layers' tx movers are held: %r" % extra)
    overrides = [(str(path.GetPrimPath()), path.name, float(value))
                 for path, value in extra.items()]
    overrides.append((str(CTRL), TX.name, dragged))
    rig.set_interactive_overrides(overrides)
    _Close(_Final(stage, rig.evaluate(5.0), TX, 5.0), dragged,
           "the dragged tx")
    rig.set_interactive_overrides([])
    _Check(abs(_Final(stage, rig.evaluate(5.0), TX, 5.0) - dragged) > 1.0,
           "clearing the overrides brings the layers back")
    print("  ok: a drag previews the dragged value through the layers")


def TestInfluencePreviewMatchesCommit():
    """An influence scrub's preview (each mover's weight overridden) shows
    what committing that influence makes RigExec compute."""
    for name, value, time in (("Base", 0.25, None), ("Fix", 0.3, 5.5)):
        stage = _Stage()
        stack = model.Find(stage, RIG)
        preview = model.InfluencePreview(stack, name, value)
        _Check(preview, "%s has movers to preview" % name)
        rig = _Rig(stage)
        rig.set_interactive_overrides([
            (str(path.GetPrimPath()), path.name, float(v))
            for path, v in preview.items()])
        frames = FRAMES if time is None else (time,)
        previewed = {t: rig.evaluate(t) for t in frames}

        committed = _Stage()
        model.Find(committed, RIG).SetInfluence(
            name, value, None if time is None else Usd.TimeCode(time))
        after = _Rig(committed)
        for t in frames:
            pose = after.evaluate(t)
            for path in (TX, SX):
                _Close(_Final(stage, previewed[t], path, t),
                       _Final(committed, pose, path, t),
                       "%s at influence %g, %s at %g" % (name, value,
                                                         path.name, t))
    print("  ok: an influence preview shows what its commit computes")


def main():
    if len(sys.argv) > 1:
        Plug.Registry().RegisterPlugins(sys.argv[1])
    TestFixtureMatchesTheModel()
    TestKeysShowInRigExec()
    TestDragPreview()
    TestInfluencePreviewMatchesCommit()
    print("ANIM_LAYER_ENGINE_OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
