#!/usr/bin/env python
import rigexec_test_env

rigexec_test_env.SetupPluginTest()

from pxr import Sdf, Ts, Usd  # noqa: E402

import rigExecUndo  # noqa: E402
import timelineKeysModel as model  # noqa: E402


def _Check(condition, message):
    if not condition:
        raise AssertionError(message)


def _Spline(points):
    spline = Ts.Spline("double")
    for time, value in points:
        spline.SetKnot(Ts.Knot(typeName="double", time=time, value=value,
                               nextInterp=Ts.InterpLinear))
    return spline


def _Stage():
    stage = Usd.Stage.CreateInMemory()
    control = stage.DefinePrim("/Rig/Hand")
    tx = control.CreateAttribute("avars:tx", Sdf.ValueTypeNames.Double)
    tx.SetSpline(_Spline(((1, 0.0), (10, 2.0), (20, 1.0))))
    ty = control.CreateAttribute("avars:ty", Sdf.ValueTypeNames.Double)
    ty.SetSpline(_Spline(((1, 0.0), (15, 3.0))))
    tz = control.CreateAttribute("avars:tz", Sdf.ValueTypeNames.Double)
    tz.Set(4.0)
    sampled = stage.DefinePrim("/Rig/Elbow").CreateAttribute(
        "avars:rx", Sdf.ValueTypeNames.Double)
    sampled.Set(1.0, 5)
    sampled.Set(2.0, 8)
    stage.SetEditTarget(stage.GetSessionLayer())
    return stage


def _Times(stage, path):
    return [knot.GetTime() for knot in
            stage.GetAttributeAtPath(path).GetSpline().GetKnots().values()]


def TestKeyedCurves():
    stage = _Stage()
    paths = model.KeyedCurves(stage, [], ["/Rig/Hand"])
    _Check(paths == [Sdf.Path("/Rig/Hand.avars:tx"),
                     Sdf.Path("/Rig/Hand.avars:ty")],
           "only the selection's keyed attributes: %s" % (paths,))
    _Check(model.KeyFrames(stage, paths) == [1, 10, 15, 20],
           "every curve's keys, once each")
    _Check(model.KeyedCurves(stage, ["/Rig/Hand.avars:ty"], ["/Rig/Hand"]) ==
           [Sdf.Path("/Rig/Hand.avars:ty")],
           "a selected property narrows the keys")
    elbow = model.KeyedCurves(stage, [], ["/Rig/Elbow"])
    _Check(model.KeyFrames(stage, elbow) == [5, 8], "time samples are keys")
    _Check(model.KeyedCurves(stage, [], []) == [] and
           model.KeyedCurves(None, [], ["/Rig/Hand"]) == [],
           "no selection, no keys")
    _Check(model.WatchedPrims(["/Rig/Hand"], elbow) ==
           {Sdf.Path("/Rig/Hand"), Sdf.Path("/Rig/Elbow")},
           "selected prims and curve owners are watched")


def TestMoveKeys():
    stage = _Stage()
    undo = rigExecUndo.UndoStack()
    paths = model.KeyedCurves(stage, [], ["/Rig/Hand"])
    tx, ty = paths
    root = stage.GetRootLayer().ExportToString()

    edit = model.MoveKeys(stage, paths, 10, 12, undo)
    _Check(edit is not None and undo.CanUndo(), "a move is one undo step")
    _Check(_Times(stage, tx) == [1, 12, 20] and _Times(stage, ty) == [1, 15],
           "only curves keyed on the frame move")
    _Check(stage.GetAttributeAtPath(tx).Get(12) == 2.0,
           "the key keeps its value")
    _Check(stage.GetRootLayer().ExportToString() == root,
           "the move lands in the edit target")

    model.MoveKeys(stage, paths, 1, 25, undo)
    _Check(_Times(stage, tx) == [12, 20, 25] and
           _Times(stage, ty) == [15, 25], "a key may pass its neighbours")
    undo.Undo()
    _Check(_Times(stage, tx) == [1, 12, 20] and _Times(stage, ty) == [1, 15],
           "undo puts every curve back")

    try:
        model.MoveKeys(stage, paths, 1, 15, undo)
        _Check(False, "a frame held by another key refuses the move")
    except model.Occupied as error:
        _Check(error.time == 15, "the refusal names the frame")
    _Check(_Times(stage, tx) == [1, 12, 20] and _Times(stage, ty) == [1, 15],
           "a refused move changes no curve")

    _Check(model.MoveKeys(stage, paths, 12, 12, undo) is None and
           model.MoveKeys(stage, paths, 7, 9, undo) is None,
           "nothing to move pushes nothing")
    undo.Undo()
    _Check(_Times(stage, tx) == [1, 10, 20], "the first move undoes")

    elbow = model.KeyedCurves(stage, [], ["/Rig/Elbow"])
    model.MoveKeys(stage, elbow, 8, 11, undo)
    attr = stage.GetAttributeAtPath(elbow[0])
    _Check(attr.GetTimeSamples() == [5, 11] and attr.Get(11) == 2.0 and
           not attr.HasSpline(), "sampled keys stay samples")


def TestCopyKeys():
    stage = _Stage()
    undo = rigExecUndo.UndoStack()
    paths = model.KeyedCurves(stage, [], ["/Rig/Hand"])
    tx, ty = paths
    edit = model.CopyKeys(stage, paths, 10, 12, undo)
    _Check(edit is not None and undo.UndoText() == model.COPY_LABEL,
           "a copy is one undo step: %r" % (undo.UndoText(),))
    _Check(_Times(stage, tx) == [1, 10, 12, 20] and
           _Times(stage, ty) == [1, 15], "the key stays and a copy lands")
    attr = stage.GetAttributeAtPath(tx)
    _Check(attr.Get(12) == attr.Get(10) == 2.0, "the copy keeps the value")
    try:
        model.CopyKeys(stage, paths, 1, 20, undo)
        _Check(False, "a held frame refuses the copy")
    except model.Occupied:
        pass
    undo.Undo()
    _Check(_Times(stage, tx) == [1, 10, 20], "undo removes the copy")
    elbow = model.KeyedCurves(stage, [], ["/Rig/Elbow"])
    model.CopyKeys(stage, elbow, 8, 11, undo)
    attr = stage.GetAttributeAtPath(elbow[0])
    _Check(attr.GetTimeSamples() == [5, 8, 11] and attr.Get(11) == 2.0,
           "sampled keys copy as samples")


def TestMoveKeysBy():
    stage = _Stage()
    undo = rigExecUndo.UndoStack()
    paths = model.KeyedCurves(stage, [], ["/Rig/Hand"])
    tx, ty = paths
    _Check(model.SelectedFrames([1, 10, 15, 20], (5, 15)) == [10, 15] and
           model.SelectedFrames([1, 10], None) == [],
           "the selection holds the keys inside its frames")

    edit = model.MoveKeysBy(stage, paths, [10, 15], 3, undo)
    _Check(edit is not None and undo.UndoText() == model.MOVE_LABEL,
           "a selection moves as one undo step")
    _Check(_Times(stage, tx) == [1, 13, 20] and _Times(stage, ty) == [1, 18],
           "every selected key shifts by the offset")
    undo.Undo()
    _Check(_Times(stage, tx) == [1, 10, 20] and _Times(stage, ty) == [1, 15],
           "undo puts the selection back")

    model.MoveKeysBy(stage, paths, [1, 10, 20], 10, undo)
    _Check(_Times(stage, tx) == [11, 20, 30] and
           _Times(stage, ty) == [11, 15],
           "keys may land where other selected keys leave")
    undo.Undo()

    try:
        model.MoveKeysBy(stage, paths, [1, 10], 10, undo)
        _Check(False, "a key outside the selection refuses the move")
    except model.Occupied as error:
        _Check(error.time == 20, "the refusal names the frame")
    _Check(_Times(stage, tx) == [1, 10, 20], "a refused move changes nothing")

    model.CopyKeysBy(stage, paths, [1, 10], 2, undo)
    _Check(undo.UndoText() == model.COPY_LABEL and
           _Times(stage, tx) == [1, 3, 10, 12, 20] and
           _Times(stage, ty) == [1, 3, 15], "a selection copies")
    attr = stage.GetAttributeAtPath(tx)
    _Check(attr.Get(12) == attr.Get(10), "copies keep their values")
    undo.Undo()
    try:
        model.CopyKeysBy(stage, paths, [1, 10], 9, undo)
        _Check(False, "a copy cannot land on a selected key")
    except model.Occupied:
        pass
    _Check(model.MoveKeysBy(stage, paths, [10], 0, undo) is None and
           model.MoveKeysBy(stage, paths, [], 4, undo) is None,
           "nothing to move pushes nothing")


def TestSliderMath():
    samples = [1001.0 + i for i in range(48)]
    _Check(model.SlotOf(1001, samples) == 0 and
           model.SlotOf(1048, samples) == 47 and
           model.SlotOf(1024.5, samples) == 23.5, "frames map onto slots")
    _Check(model.SlotOf(1000, samples) is None and
           model.SlotOf(1049, samples) is None and
           model.SlotOf(5, []) is None, "frames off the slider have no slot")
    _Check(model.SlotOf(3, [1.0, 3.0, 5.0]) == 1, "stepped samples")
    _Check(model.PixelOf(0, 48, 10, 480) == 10 and
           model.PixelOf(47, 48, 10, 480) == 480 and
           model.PixelOf(0, 1, 10, 480) == 245, "slots map onto pixels")
    for slot in (0, 13, 47):
        _Check(model.SlotAt(model.PixelOf(slot, 48, 10, 480), 48, 10, 480)
               == slot, "pixels map back onto slot %d" % slot)
    _Check(model.SlotAt(-50, 48, 10, 480) == 0 and
           model.SlotAt(900, 48, 10, 480) == 47 and
           model.SlotAt(100, 1, 10, 480) == 0, "pixels clamp to the slider")
    positions = [(1001.0, 10.0), (1024.0, 240.0), (1026.0, 260.0)]
    _Check(model.HitFrame(243, positions, 5) == 1024 and
           model.HitFrame(251, positions, 12) == 1026 and
           model.HitFrame(120, positions, 5) is None,
           "a press takes the nearest key in reach")


def main():
    TestKeyedCurves()
    TestMoveKeys()
    TestCopyKeys()
    TestMoveKeysBy()
    TestSliderMath()
    print("test_timeline_keys_model: OK")


if __name__ == "__main__":
    main()
