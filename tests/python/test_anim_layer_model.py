#!/usr/bin/env python
"""
Headless test for plugin/rigExecUsdview/animLayerModel.py: the animation
layer stack on a USD stage -- the mix layer in the session layer, keys
routed to a layer and solved so the mix shows the keyed value, blend
modes and influence, mute, solo and lock, a full-influence replace layer
blocking keys below it, merge down, adoption of the shot's own keys,
undo, and export.

Everything here runs on an in-memory stage -- no Qt, no usdview.

Usage: test_anim_layer_model.py
"""
import math
import os
import shutil
import tempfile

# Sibling module: this script's own directory is sys.path[0]. It must run
# before the pxr import so pxr resolves from the configured USD install.
import rigexec_test_env

rigexec_test_env.SetupPluginTest()

from pxr import Gf, Sdf, Usd  # noqa: E402

import animLayerMath as alm  # noqa: E402
import animLayerModel as model  # noqa: E402
import rigExecUndo  # noqa: E402

CTRL = Sdf.Path("/Rig/Ctrl")
TX = CTRL.AppendProperty("avars:tx")
TY = CTRL.AppendProperty("avars:ty")
TZ = CTRL.AppendProperty("avars:tz")
SCALE = CTRL.AppendProperty("xformOp:scale")
ROT = CTRL.AppendProperty("avars:orient")


def _Check(condition, message):
    if not condition:
        raise AssertionError(message)


def _Close(a, b, tol=1e-5):
    if a is None or b is None:
        return False
    try:
        return all(abs(x - y) <= tol for x, y in zip(a, b))
    except TypeError:
        return abs(a - b) <= tol


def _Stage():
    """A rig control with a few channels, a frame range, and usdview's
    session layer as the edit target. avars:tz is keyed in the file."""
    fileLayer = Sdf.Layer.CreateAnonymous("rig.usda")
    fileLayer.ImportFromString('''#usda 1.0
(
    startTimeCode = 1
    endTimeCode = 10
)
def Xform "Rig"
{
    def Xform "Ctrl"
    {
        custom double avars:tx = 0
        custom double avars:ty = 0
        custom double avars:tz = 0
        double avars:tz.timeSamples = {
            1: 0,
            10: 9,
        }
        double3 xformOp:scale = (1, 1, 1)
        custom quatf avars:orient = (1, 0, 0, 0)
    }
}
''')
    stage = Usd.Stage.Open(fileLayer)
    stage.SetEditTarget(Usd.EditTarget(stage.GetSessionLayer()))
    return stage


def _Key(stage, path, value, time):
    """Key through the route the avar editor and the gizmo take; returns
    the warning, or None."""
    attr = stage.GetAttributeAtPath(path)
    routed = model.RoutedWrites(attr, value, Usd.TimeCode(time))
    _Check(routed is not None, "a stack routes the key on %s" % path)
    writes, warning = routed
    with Sdf.ChangeBlock():
        for write in writes:
            write()
    return warning()


def _Get(stage, path, time):
    return stage.GetAttributeAtPath(path).Get(time)


def _Axis(degrees):
    half = math.radians(degrees) / 2.0
    return Gf.Quatf(math.cos(half), Gf.Vec3f(0, 0, math.sin(half)))


def TestChannelKind():
    names = Sdf.ValueTypeNames
    _Check(model.ChannelKind("avars:tx", names.Double) == alm.KIND_ADD,
           "a float avar adds")
    _Check(model.ChannelKind("avars:sx", names.Double) == alm.KIND_MULTIPLY,
           "a scale avar multiplies")
    _Check(model.ChannelKind("xformOp:scale", names.Double3) ==
           alm.KIND_MULTIPLY, "a scale op multiplies")
    _Check(model.ChannelKind("xformOp:scale:pivot", names.Float3) ==
           alm.KIND_MULTIPLY, "a suffixed scale op multiplies")
    _Check(model.ChannelKind("xformOp:orient", names.Quatf) ==
           alm.KIND_QUAT, "a quaternion composes")
    _Check(model.ChannelKind("visibility", names.Token) == alm.KIND_STEP,
           "a token steps")
    _Check(model.ChannelKind("avars:rotationOrder", names.Double) ==
           alm.KIND_STEP, "the rotation order steps")
    _Check(model.ChannelKind("points", names.Point3fArray) == alm.KIND_STEP,
           "an array steps")


def TestNoStackNoRouting():
    stage = _Stage()
    attr = stage.GetAttributeAtPath(TX)
    _Check(model.Find(stage) is None, "a fresh stage has no stack")
    _Check(model.RoutedWrites(attr, 1.0, Usd.TimeCode(1)) is None,
           "without a stack keys are authored as before")


def TestCreate():
    stage = _Stage()
    stack = model.Create(stage)
    session = stage.GetSessionLayer()
    _Check(session.subLayerPaths[0] == stack.mix.identifier,
           "the mix is the session layer's strongest sublayer")
    _Check(model.Find(stage) is stack, "Find returns the live stack")
    _Check(model.Create(stage) is stack, "Create twice is one stack")
    layers = stack.Layers()
    _Check([l.name for l in layers] == [model.BASE_NAME],
           "a new stack has one Base layer")
    _Check(stack.ActiveKey() == layers[0].key, "Base is active")
    _Check(layers[0].blend == alm.BLEND_REPLACE and
           layers[0].influence == 1.0, "Base replaces at full influence")
    attr = stage.GetAttributeAtPath(TX)
    _Check(model.RoutedWrites(attr, 1.0, Usd.TimeCode.Default()) is None,
           "a default write is not routed")


def TestKeyAndBlend():
    stage = _Stage()
    stack = model.Create(stage)
    base = stack.ActiveKey()
    _Check(_Key(stage, TX, 3.0, 5) is None, "keying Base works")
    _Check(_Close(_Get(stage, TX, 5), 3.0), "the stage shows the key")
    _Check(model.Animates(stack.Layer(base).layer, TX),
           "the key is on Base")
    _Check(stack.mix.ListTimeSamplesForPath(TX),
           "the mix carries samples")
    _Check(not stage.GetSessionLayer().GetAttributeAtPath(TX),
           "nothing was written to the edit target")

    over = stack.AddLayer("Polish", above=base)
    _Check(stack.ActiveKey() == over, "a new layer is active")
    _Check(stack.Layer(over).blend == alm.BLEND_COMBINE,
           "a layer above Base combines")
    _Check(_Key(stage, TX, 5.0, 5) is None, "keying Polish works")
    _Check(_Close(_Get(stage, TX, 5), 5.0), "the mix shows what was keyed")
    _Check(_Close(model.LayerValue(stack.Layer(over).layer, TX, 5,
                                   alm.KIND_ADD), 2.0),
           "Polish holds the offset, not the value")

    stack.SetLayerSettings(over, influence=0.5)
    _Check(_Close(_Get(stage, TX, 5), 4.0), "half influence, half offset")
    stack.SetLayerSettings(over, influence=1.0)

    stack.SetLayerSettings(over, mute=True)
    _Check(_Close(_Get(stage, TX, 5), 3.0), "a muted layer drops out")
    stack.SetLayerSettings(over, mute=False)
    stack.SetLayerSettings(base, solo=True)
    _Check(_Close(_Get(stage, TX, 5), 3.0), "a solo silences the rest")
    stack.SetLayerSettings(base, solo=False)
    _Check(_Close(_Get(stage, TX, 5), 5.0), "unsolo brings it back")
    _Check(_Close(stack.Evaluate(TX, 5), 5.0), "Evaluate agrees")


def TestMuteRemovesChannel():
    stage = _Stage()
    stack = model.Create(stage)
    over = stack.AddLayer("Only here")
    _Check(_Key(stage, TY, 4.0, 3) is None, "key a channel on one layer")
    _Check(_Close(_Get(stage, TY, 3), 4.0), "it shows")
    stack.SetLayerSettings(over, mute=True)
    _Check(not stack.mix.GetAttributeAtPath(TY),
           "muting the only layer animating it takes it out of the mix")
    _Check(_Close(_Get(stage, TY, 3), 0.0), "the shot's value shows again")
    stack.SetLayerSettings(over, mute=False, influence=0.0)
    _Check(stack.mix.GetAttributeAtPath(TY),
           "influence 0 still animates the channel, to the rest value")
    _Check(_Close(_Get(stage, TY, 3), 0.0), "and the rest value shows")


def TestScaleAndRotation():
    stage = _Stage()
    stack = model.Create(stage)
    _Check(_Key(stage, SCALE, Gf.Vec3d(2, 2, 2), 1) is None, "scale on Base")
    stack.AddLayer("Bigger")
    _Check(_Key(stage, SCALE, Gf.Vec3d(6, 6, 6), 1) is None,
           "scale on a combine layer")
    _Check(_Close(_Get(stage, SCALE, 1), (6, 6, 6)), "scales multiply")
    layer = stack.Layer(stack.ActiveKey()).layer
    _Check(_Close(model.LayerValue(layer, SCALE, 1, alm.KIND_MULTIPLY),
                  (3, 3, 3)), "the layer holds the factor")

    _Check(_Key(stage, ROT, _Axis(30), 1) is None, "rotation on the layer")
    stack.SetActive(stack.Layers()[0].key)
    _Check(_Key(stage, ROT, _Axis(90), 1) is None, "rotation on Base")
    q = _Get(stage, ROT, 1)
    _Check(alm.QuatClose(model.ToMath(q), model.ToMath(_Axis(90)), 1e-4),
           "rotations compose to what was keyed, got %s" % q)


def TestBlockedAndLocked():
    stage = _Stage()
    stack = model.Create(stage)
    base = stack.ActiveKey()
    _Key(stage, TX, 1.0, 5)
    top = stack.AddLayer("Override",
                         settings=dict(blend=alm.BLEND_REPLACE))
    _Check(_Key(stage, TX, 10.0, 5) is None, "keying the replace layer")
    _Check(_Close(_Get(stage, TX, 5), 10.0), "a full replace wins")
    stack.SetActive(base)
    warning = _Key(stage, TX, 7.0, 5)
    _Check(warning and "full-influence replace" in warning,
           "a key under a full replace is refused, got %r" % warning)
    _Check(_Close(_Get(stage, TX, 5), 10.0), "and nothing changed")
    _Check(_Close(model.LayerValue(stack.Layer(base).layer, TX, 5,
                                   alm.KIND_ADD), 1.0), "Base is untouched")

    stack.SetActive(top)
    stack.SetLayerSettings(top, lock=True)
    warning = _Key(stage, TX, 3.0, 5)
    _Check(warning, "a locked active layer refuses the key")

    stack.SetLayerSettings(top, lock=False)
    stack.SetKeyAnimatingLayer(True)
    stack.SetActive(base)
    _Key(stage, TY, 2.0, 5)
    _Check(model.Animates(stack.Layer(base).layer, TY),
           "nothing animates it: the active layer takes the key")


def TestAdoptAndSessionOpinion():
    stage = _Stage()
    # A key the artist made in the session before turning layers on.
    session = stage.GetSessionLayer()
    stage.GetAttributeAtPath(TX).Set(8.0, Usd.TimeCode(2))
    stack = model.Create(stage)
    base = stack.ActiveKey()
    _Check(_Key(stage, TZ, 100.0, 5) is None, "key the file-animated tz")
    _Check(_Close(_Get(stage, TZ, 5), 100.0), "the key shows")
    _Check(_Close(_Get(stage, TZ, 10), 9.0),
           "the file's own keys were adopted, not flattened")

    _Check(_Key(stage, TX, 1.0, 5) is None, "key tx, which the session keys")
    spec = session.GetAttributeAtPath(TX)
    _Check(spec is None or not session.ListTimeSamplesForPath(TX),
           "the session sample that would hide the mix is gone")
    _Check(_Close(_Get(stage, TX, 5), 1.0), "the mix shows")
    _Check(_Close(model.LayerValue(stack.Layer(base).layer, TX, 2,
                                   alm.KIND_ADD), 8.0),
           "the session's key was adopted into Base")


def TestUndoOfRoutedKey():
    stage = _Stage()
    model.Create(stage)
    _Key(stage, TX, 2.0, 5)
    recorder = rigExecUndo.EditRecorder(stage, [TX])
    recorder.Begin()
    _Key(stage, TX, 6.0, 5)
    edit = recorder.Commit("Key tx")
    _Check(edit is not None, "the routed key is one undoable edit")
    _Check(_Close(_Get(stage, TX, 5), 6.0), "keyed")
    edit.Undo()
    _Check(_Close(_Get(stage, TX, 5), 2.0), "undo puts the mix back")
    edit.Redo()
    _Check(_Close(_Get(stage, TX, 5), 6.0), "redo keys it again")


def TestStructureAndUndo():
    stage = _Stage()
    stack = model.Create(stage)
    undo = rigExecUndo.UndoStack()
    base = stack.ActiveKey()
    _Key(stage, TX, 3.0, 5)
    with model.Recording(stack, undo, "Duplicate"):
        copy = stack.DuplicateLayer(base)
    _Check(len(stack.Layers()) == 2, "duplicated")
    _Check(stack.Layer(copy).name == "Base copy", "named as a copy")
    _Check(_Close(_Get(stage, TX, 5), 3.0),
           "a full replace copy of Base shows the same value")
    with model.Recording(stack, undo, "Move"):
        stack.MoveLayer(copy, -1)
    _Check([l.key for l in stack.Layers()] == [copy, base], "moved down")
    undo.Undo()
    _Check([l.key for l in stack.Layers()] == [base, copy], "undo the move")
    undo.Undo()
    _Check([l.key for l in stack.Layers()] == [base],
           "undo the duplicate")
    try:
        stack.RemoveLayer(base)
    except ValueError:
        pass
    else:
        raise AssertionError("the last layer cannot be removed")
    try:
        stack.SetLayerSettings(base, blend="overlay")
    except ValueError:
        pass
    else:
        raise AssertionError("an unknown blend mode is refused")


def TestMergeDown():
    stage = _Stage()
    stack = model.Create(stage)
    base = stack.ActiveKey()
    _Key(stage, TX, 1.0, 1)
    _Key(stage, TX, 4.0, 10)
    over = stack.AddLayer("Offset", settings=dict(influence=0.5))
    _Key(stage, TX, 3.0, 5)
    before = [_Get(stage, TX, t) for t in range(1, 11)]
    merged = stack.MergeDown(over)
    _Check(merged == base, "merged into Base")
    _Check([l.key for l in stack.Layers()] == [base], "Offset is gone")
    after = [_Get(stage, TX, t) for t in range(1, 11)]
    _Check(all(_Close(a, b) for a, b in zip(before, after)),
           "merging changes no frame: %s vs %s" % (before, after))
    try:
        stack.MergeDown(base)
    except ValueError:
        pass
    else:
        raise AssertionError("the bottom layer has nothing to merge into")


def TestExport():
    stage = _Stage()
    stack = model.Create(stage)
    _Key(stage, TX, 3.0, 5)
    stack.AddLayer("Polish")
    _Key(stage, TX, 5.0, 5)
    directory = tempfile.mkdtemp()
    try:
        mixPath = stack.Export(directory, "shot")
        _Check(os.path.exists(mixPath), "the mix file is written")
        other = Usd.Stage.CreateInMemory()
        other.GetRootLayer().subLayerPaths.append(mixPath)
        other.GetRootLayer().subLayerPaths.append(
            stage.GetRootLayer().identifier)
        found = model.Find(other)
        _Check(found is not None, "a sublayered mix file is a stack")
        layers = found.Layers()
        _Check([l.name for l in layers] == [model.BASE_NAME, "Polish"],
               "with its layers")
        _Check(not any(l.missing for l in layers), "and their files")
        _Check(_Close(found.Evaluate(TX, 5), 5.0), "and the same mix")
    finally:
        shutil.rmtree(directory)


def main():
    for name, test in sorted(globals().items()):
        if name.startswith("Test") and callable(test):
            test()
    print("test_anim_layer_model: ok")


if __name__ == "__main__":
    main()
