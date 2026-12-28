"""The Shape Editor's Shapes tab, without its Qt half.

Headless test for plugin/shapeEditor/shapeSculptModel.py on
examples/posed_shapes:

  1. The listing: every shape with the weight it has, heaviest first.
  2. Every edit is one undo step that gives the layer back to the byte, and a
     refusal is the engine's own text and changes nothing.
  3. A stroke on a posed sample moves the deformed mesh where the brush did,
     previews on the way, and is one undo step; so is one on a joint.
  4. A stroke's record plays again to the same bits, from its text alone and
     from another pose, and says so when the mesh began elsewhere.

Usage: test_shape_sculpt_model.py [<generated schema resources dir>]
"""
import json
import os
import subprocess
import sys
import tempfile

# Sibling module: this script's own directory is sys.path[0]. It must run
# before the pxr import so pxr resolves from the configured USD install.
import rigexec_test_env

rigexec_test_env.SetupPluginTest()
_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(_ROOT, "plugin", "shapeEditor"))

import numpy as np  # noqa: E402
from pxr import Plug, Tf, Usd  # noqa: E402

import rigExecUndo  # noqa: E402
import shapeSculptModel as model  # noqa: E402

EXAMPLE = os.path.join(_ROOT, "examples", "posed_shapes",
                       "PosedShapes.usda").replace("\\", "/")
ELBOW = "/ArmAsset/Rig/Controls/Elbow"
SHOULDER = "/ArmAsset/Rig/Controls/Shoulder"

_failures = []


def _Check(condition, message):
    if not condition:
        _failures.append(message)
        print("FAIL: %s" % message)


def _Refusal(call, *args, **kwargs):
    try:
        call(*args, **kwargs)
    except ValueError as error:
        return str(error)
    return ""


def _Open():
    """The example under an empty layer, so nothing edits its file."""
    stage = Usd.Stage.CreateInMemory()
    stage.GetRootLayer().subLayerPaths.append(EXAMPLE)
    return stage, model.RiggedMesh.Find(stage), rigExecUndo.UndoStack()


def _Text(stage):
    return stage.GetRootLayer().ExportToString()


def _Bend(stage, elbow=90.0, shoulder=0.0):
    stage.GetAttributeAtPath(ELBOW + ".avars:rz").Set(elbow)
    stage.GetAttributeAtPath(SHOULDER + ".avars:rz").Set(shoulder)


def _Undone(stage, undo, before, what):
    """One step back is `before`, one forward is where it stood."""
    after = _Text(stage)
    _Check(after != before, "%s changes the layer" % what)
    _Check(undo.Undo() and _Text(stage) == before,
           "%s is one undo step, back to the byte" % what)
    _Check(undo.Redo() and _Text(stage) == after, "%s redoes" % what)


def _Samples(rigged, points, start=0.0, count=8):
    """Pointer samples along the top of the bent elbow."""
    from rigexec import sculpt
    surface = rigged.Surface(points)
    middle = points[16 * 16:17 * 16].mean(axis=0)
    out = []
    for i in range(count):
        aim = middle + (0.05 * i - 0.2, 0.0, 0.0)
        hit = surface.raycast(aim + (0, 0, 10), (0, 0, -1))
        out.append(sculpt.Sample(hit["position"], normal=hit["normal"],
                                 view=(0, 0, -1), time=start + i / 60.0))
    return out


def test_listing():
    stage, rigged, _ = _Open()
    _Check(rigged is not None and rigged.mesh == "/ArmAsset/Geom/Arm",
           "the mesh is found without a selection")
    under = model.RiggedMesh.Find(stage, stage.GetPrimAtPath(rigged.mesh))
    _Check(under is not None and under.mesh == rigged.mesh,
           "and from a selection")
    out = rigged.rest * (0, 1, 1)
    _Check(((rigged.Normals(rigged.rest) * out).sum(axis=1) > 0).all(),
           "the arm's faces look outward")
    _Check([s.weight for s in rigged.Shapes()] == [0.0, 0.0],
           "nothing fires at rest")
    _Bend(stage, 90.0, 0.0)
    shapes = rigged.Shapes()
    _Check(shapes[0].name == "ElbowBend" and
           abs(shapes[0].weight - 1.0) < 1e-5 and shapes[1].weight < 1e-3,
           "the elbow's shape leads at its pose: %s"
           % [(s.name, s.weight) for s in shapes])
    joints = rigged.Joints()
    _Check([j.name for j in joints] == ["Upper", "Fore"],
           "the skin's joints: %s" % [j.path for j in joints])
    _Check(rigged.Controls() == {ELBOW + ".avars:rz": 90.0},
           "the avars away from their default: %s" % rigged.Controls())


def test_edits():
    stage, rigged, undo = _Open()
    elbow = next(s for s in rigged.Shapes() if s.name == "ElbowBend")
    shoulder = next(s for s in rigged.Shapes() if s.name == "ShoulderRaise")

    before = _Text(stage)
    reach = model.GoToPose(rigged, elbow, undo)
    _Check(abs(reach["weight"] - 1.0) < 1e-3, "the pose is reached")
    _Undone(stage, undo, before, "going to a pose")

    turned = model.TurnedChannels([stage.GetPrimAtPath(ELBOW)])
    _Check(turned == [ELBOW + ".avars:rz"], "only the turned channel counts")
    refused = _Refusal(model.NewShapeHere, rigged, turned, "Again", undo)
    _Check("ElbowBend" in refused or "pose" in refused,
           "a pose on top of another is refused: %r" % refused)
    _Check(_Refusal(model.NewShapeHere, rigged, [], "None", undo),
           "a new shape needs a control")

    _Bend(stage, 45.0)
    before = _Text(stage)
    added = model.NewShapeHere(rigged, turned, "Half", undo)
    _Undone(stage, undo, before, "a new shape")
    top = rigged.Shapes()[0]
    _Check(top.path == added["shape"] and abs(top.weight - 1.0) < 1e-4,
           "the new shape fires where it was made: %s %s"
           % (top.path, top.weight))
    undo.Undo()

    # Half way along the elbow shape.
    elbow = next(s for s in rigged.Shapes() if s.name == "ElbowBend")
    before = _Text(stage)
    between = model.AddInBetween(rigged, elbow, "", undo)
    _Undone(stage, undo, before, "an in-between")
    elbow = next(s for s in rigged.Shapes() if s.name == "ElbowBend")
    _Check(between in [s["path"] for s in elbow.samples],
           "the in-between is listed")
    before = _Text(stage)
    steps = undo.LastEdit()
    refused = _Refusal(model.AddInBetween, rigged, elbow, "", undo)
    _Check(refused and _Text(stage) == before and undo.LastEdit() is steps,
           "a second in-between there is refused, and nothing changes: %r"
           % refused)
    _Bend(stage, 0.0)

    before = _Text(stage)
    rounds = []
    key = Tf.Notice.Register(Usd.Notice.ObjectsChanged,
                             lambda *unused: rounds.append(1), stage)
    made = model.Combine(rigged, [elbow, shoulder], "Both", "product", undo)
    key.Revoke()
    _Check(len(rounds) == 1,
           "a combination is one change, which a viewport compiles the rig "
           "for once: %d" % len(rounds))
    _Undone(stage, undo, before, "a combination")
    _Bend(stage, 90.0, 60.0)
    both = next(s for s in rigged.Shapes() if s.path == made)
    _Check(abs(both.weight - 1.0) < 1e-3 and len(both.combined) == 2,
           "it fires at both poses: %s" % both.weight)
    refused = _Refusal(model.GoToPose, rigged, both, undo)
    _Check("ElbowBend" in refused, "it has no pose to go to: %r" % refused)
    # The first half of a combination goes when the second is refused.
    before = _Text(stage)
    refused = _Refusal(model.Combine, rigged, [elbow], "Alone", "product",
                       undo)
    _Check(refused and _Text(stage) == before,
           "a combination of one is refused, and leaves no shape: %r"
           % refused)


def test_private_stage():
    """A sculpting session has a stage of its own, whose notices reach the
    panels' global listeners without one."""
    import animLayerModel
    stage, rigged, undo = _Open()
    _Bend(stage)
    animLayerModel._Index(stage)
    shape = rigged.Shapes()[0]
    rigged.Posed(shape.samples[-1]["path"])
    mark = Tf.Error.Mark()
    mark.SetMark()
    model.AddInBetween(rigged, shape, "", None) if shape.weight < 0.99 else \
        model.Combine(rigged, rigged.Shapes(), "Both", "product", None)
    clean = mark.IsClean()
    mark.Clear()
    _Check(clean, "a listener failed on a notice without a stage")


def test_mirror():
    from rigexec import shapes
    stage, rigged, undo = _Open()
    shape = rigged.Shapes()[0]
    sample = shape.samples[-1]["path"]
    pairs = rigged.MirrorMap(2)
    side = np.nonzero(rigged.rest[:, 2] > pairs.plane + 0.05)[0][:3]
    shapes.add_deltas(stage, sample, side, np.tile((0, 0.1, 0.2), (3, 1)))
    before = _Text(stage)
    moved, unmatched, wrote = model.Mirror(rigged, shape, sample, 2,
                                           model.MIRROR_HALF, undo)
    _Check(moved == 6 and not unmatched and wrote == sample,
           "three points reach the other half: %s" % moved)
    _Undone(stage, undo, before, "a mirror")
    indices, offsets = shapes.read_deltas(stage, sample)
    held = dict(zip(indices.tolist(), offsets.tolist()))
    _Check(np.allclose(held[int(pairs.partner[side[0]])], (0, 0.1, -0.2)),
           "reflected")
    refused = _Refusal(model.Mirror, rigged, shape, sample, 2,
                       model.MIRROR_OTHER, undo)
    _Check("ElbowBend" in refused or "ShoulderRaise" in refused,
           "no other side: %r" % refused)


def _Stroke(rigged, stroke, brush, axis=None, undo=None, preview=True):
    stroke.Begin(brush, axis)
    # The stroke holds the surface, so the path is laid out before on a copy.
    for sample in stroke.path:
        stroke.Dab([sample])
        if preview:
            stroke.Preview()
    return stroke.End(undo)


def test_point_stroke():
    from rigexec import sculpt
    stage, rigged, undo = _Open()
    _Bend(stage)
    shape = rigged.Shapes()[0]
    sample = shape.samples[-1]["path"]
    before = _Text(stage)
    start = rigged.Points()
    path = _Samples(rigged, start)
    brush = sculpt.PointBrush("draw", 0.4, strength=0.6)

    stroke = model.PointStroke(rigged, shape, sample)
    stroke.path = path
    report = _Stroke(rigged, stroke, brush, None, undo)
    wanted = stroke.surface.points
    got = rigged.Points()
    _Check(np.abs(wanted - start).max() > 0.02, "the brush moves the mesh")
    _Check(np.abs(got - wanted).max() < 2e-4,
           "the deformed mesh is where the brush put it: %g"
           % np.abs(got - wanted).max())
    _Check(report["ok"] and undo.UndoText() == "Sculpt ElbowBend",
           "undo names it: %r" % undo.UndoText())
    _Undone(stage, undo, before, "a stroke")
    drawn = _Text(stage)
    undo.Undo()

    # Previews change nothing about the outcome.
    plain = model.PointStroke(rigged, shape, sample)
    plain.path = path
    _Stroke(rigged, plain, brush, None, undo, preview=False)
    _Check(_Text(stage) == drawn, "previews leave no trace")
    undo.Undo()

    # Cancelled half way, with a preview on the stage.
    stroke.Begin(brush)
    stroke.Dab(path[:4])
    stroke.Preview()
    _Check(_Text(stage) != before, "a preview shows")
    stroke.Cancel()
    _Check(_Text(stage) == before, "a cancelled stroke is gone")

    # A brush that works on the offset takes it away again.
    undo.Redo()
    eraser = model.PointStroke(rigged, shape, sample)
    eraser.path = path
    _Stroke(rigged, eraser, sculpt.PointBrush("eraseDelta", 5.0, strength=1.0,
                                              profile="constant"), None, undo)
    _Check(np.abs(rigged.Points() - start).max() <
           0.5 * np.abs(wanted - start).max(), "erasing brings the mesh back")

    # Off its pose the shape cannot be sculpted; the engine says why.
    _Bend(stage, 0.0)
    before = _Text(stage)
    refused = _Refusal(stroke.Begin, brush)
    _Check(refused and _Text(stage) == before,
           "a shape that is off is refused: %r" % refused)


def test_several():
    """A stroke on two shapes that fire and one that does not."""
    from rigexec import sculpt, shapes
    stage, rigged, undo = _Open()
    _Bend(stage)
    mover = rigged.Mover()
    for name, weight in (("Half", 0.5), ("Off", 0.0)):
        made = shapes.create_shape(stage, mover, name)
        stage.GetAttributeAtPath(made + ".inputs:weight").Set(weight)
    found = {s.name: s for s in rigged.Shapes()}
    lead, *others = [found[n] for n in ("ElbowBend", "Half", "Off")]
    also = [(s, s.samples[-1]["path"]) for s in others]
    sample = lead.samples[-1]["path"]
    samples = [sample] + [path for _, path in also]
    # Something of its own in each, below where the brush goes.
    middle = 16 * 16
    for k, path in enumerate(samples):
        shapes.add_deltas(stage, path, [middle + k], [(0.0, 0.1 * (k + 1), 0)])
    before = _Text(stage)

    def Held():
        out = []
        for path in samples:
            dense = np.zeros_like(rigged.rest)
            indices, offsets = shapes.read_deltas(stage, path)
            dense[indices] = offsets
            out.append(dense)
        return out
    first = Held()
    path = _Samples(rigged, rigged.Points())

    def Draw(brush, preview=True, axis=None):
        stroke = model.PointStroke(rigged, lead, sample, also=also)
        stroke.path = path
        return stroke, _Stroke(rigged, stroke, brush, axis, undo, preview)

    draw = sculpt.PointBrush("draw", 0.4, strength=0.6)
    stroke, report = Draw(draw)
    _Check(not stroke.left_out and stroke.samples == samples, "all take part")
    _Check(np.abs(rigged.Points() - stroke.surface.points).max() < 2e-4,
           "together they put the mesh where it was drawn")
    given = [now - then for now, then in zip(Held(), first)]
    _Check(np.abs(given[0]).max() > 0.01 and
           max(np.abs(given[0] - g).max() for g in given) < 1e-6,
           "each got the same offsets")
    _Check(undo.UndoText() == "Sculpt ElbowBend and 2 More",
           "undo names them: %r" % undo.UndoText())
    drawn = _Text(stage)
    record = model.ReadRecord(model.WriteRecord(stroke.record))
    _Undone(stage, undo, before, "a stroke on several")
    undo.Undo()
    Draw(draw, preview=False)
    _Check(_Text(stage) == drawn, "previews leave no trace on several")
    undo.Undo()
    again = model.Replay(stage, record, undo)
    _Check(again["same_start"] and again["same_result"] and
           _Text(stage) == drawn, "and the record plays on all of them")
    undo.Undo()

    # Erase takes the same share off each one's own, the one that is off too.
    stroke, report = Draw(sculpt.PointBrush(
        "eraseDelta", 5.0, strength=0.5, profile="constant"))
    kept = [now[middle + k, 1] / then[middle + k, 1]
            for k, (now, then) in enumerate(zip(Held(), first))]
    _Check(report is None and kept[0] < 0.9 and np.ptp(kept) < 1e-4,
           "an erased share is the same of each: %s" % kept)
    _Check(np.abs(rigged.Points() - stroke.surface.points).max() < 2e-4,
           "and the mesh is as erased")
    _Undone(stage, undo, before, "erasing several")
    undo.Undo()

    edits = model.Clear(rigged, samples + [mover], undo)
    _Check([e["done"] for e in edits] == [True] * 3 + [False] and
           edits[3]["reason"], "what cannot be cleared is said")
    _Check(not any(held.any() for held in Held()), "the rest are empty")
    _Undone(stage, undo, before, "clearing several")


def test_weight_stroke():
    from rigexec import sculpt
    stage, rigged, undo = _Open()
    _Bend(stage)
    fore = rigged.Joints()[1]
    before = _Text(stage)
    path = _Samples(rigged, rigged.Points())
    stroke = model.WeightStroke(rigged, fore)
    stroke.path = path
    brush = sculpt.WeightBrush("replace", 0.4, strength=1.0, value=0.25)
    _Stroke(rigged, stroke, brush, 2, undo)
    weights = stroke.Weights()
    _Check(stroke.stroke.report["changed"] > 5, "points are painted")
    pairs = rigged.MirrorMap(2).partner
    paired = pairs >= 0
    _Check(np.allclose(weights[paired], weights[pairs[paired]], atol=1e-5),
           "on both sides")
    from rigexec import shapes
    _Check(np.allclose(shapes.read_skin_weights(stage, fore.mover)[1]
                       .sum(axis=1), 1.0, atol=1e-5), "rows sum to one")
    _Check(undo.UndoText() == "Paint Fore", "undo names it")
    _Undone(stage, undo, before, "a weight stroke")


def test_records():
    from rigexec import sculpt
    for paints in (False, True):
        stage, rigged, undo = _Open()
        _Bend(stage, 90.0, 10.0)
        shape = rigged.Shapes()[0]
        before = _Text(stage)
        path = _Samples(rigged, rigged.Points())
        if paints:
            stroke = model.WeightStroke(rigged, rigged.Joints()[1])
            brush = sculpt.WeightBrush("add", 0.4, strength=0.5, value=0.5)
        else:
            stroke = model.PointStroke(rigged, shape,
                                       shape.samples[-1]["path"])
            brush = sculpt.PointBrush("inflate", 0.4, strength=0.6)
        stroke.path = path
        _Stroke(rigged, stroke, brush, 2, undo)
        drawn = _Text(stage)
        text = model.WriteRecord(stroke.record)
        what = "a %s record" % ("weight" if paints else "point")

        # On top of itself the mesh starts elsewhere, and that is said.
        again = model.Replay(stage, model.ReadRecord(text), undo)
        _Check(paints or not again["same_start"],
               "%s says when the mesh began elsewhere" % what)
        undo.Undo()
        undo.Undo()
        _Check(_Text(stage) == before, "%s is one undo step" % what)

        # From another pose, on a stage of its own, from the text alone.
        fresh, _, steps = _Open()
        _Bend(fresh, 20.0, 0.0)
        there = _Text(fresh)
        again = model.Replay(fresh, model.ReadRecord(text), steps)
        _Check(again["same_start"] and again["same_result"] and
               not again["missing"], "%s plays to the same bits: %s"
               % (what, {k: again[k] for k in ("same_start", "same_result")}))
        _Check(_Text(fresh) == drawn, "%s authors the same layer" % what)
        steps.Undo()
        _Check(_Text(fresh) == there and not steps.CanUndo(),
               "%s undoes with its pose" % what)
        moved = model.Replay(fresh, model.ReadRecord(text), steps, pose=False) \
            if paints else None
        _Check(moved is None or not moved["same_start"],
               "without its pose %s starts elsewhere" % what)

        with tempfile.TemporaryDirectory() as folder:
            source = os.path.join(folder, "stroke.json")
            with open(source, "w", encoding="utf-8") as out:
                out.write(text)
            ran = subprocess.run(
                [sys.executable, model.__file__, EXAMPLE, source,
                 os.path.join(folder, "out.usda")],
                env=dict(os.environ, PYTHONPATH=os.pathsep.join(sys.path)),
                capture_output=True, text=True)
            _Check(ran.returncode == 0 and "same result: True" in ran.stdout,
                   "%s plays from the command line: %s %s"
                   % (what, ran.stdout, ran.stderr[-800:]))

    record = json.loads(text)
    for broken, why in ((dict(record, version=9), "version"),
                        (dict(record, format="?"), "record")):
        refused = _Refusal(model.ReadRecord, json.dumps(broken))
        _Check(why in refused, "a wrong %s is refused: %r" % (why, refused))
    _Check(_Refusal(model.ReadRecord, "nonsense"), "and so is any text")
    refused = _Refusal(model.Replay, stage, dict(record, mesh="/None"))
    _Check("/None" in refused, "and a mesh that is not there: %r" % refused)
    before = _Text(stage)
    refused = _Refusal(model.Replay, stage, dict(record, stroke="nonsense"))
    _Check(refused and _Text(stage) == before,
           "a stroke that cannot be read leaves the pose too: %r" % refused)


def main():
    if len(sys.argv) > 1:
        Plug.Registry().RegisterPlugins(sys.argv[1])
    for test in (test_listing, test_edits, test_private_stage, test_mirror, test_point_stroke,
                 test_several,
                 test_weight_stroke, test_records):
        test()
    if _failures:
        print("%d FAILURE(S)" % len(_failures))
        return 1
    print("shape sculpt model: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
