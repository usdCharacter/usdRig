"""rigexec.shapes: shapes, poses and weights authored and evaluated from
Python, over the arm that examples/python/make_posed_shapes.py builds, and
the script that sculpts it."""

import pathlib
import sys
import tempfile
import threading
import time

from test_rigexec_python import _setup_environment
_setup_environment()

import numpy as np  # noqa: E402
from pxr import Sdf, Tf, Usd  # noqa: E402
import rigexec  # noqa: E402
from rigexec import shapes  # noqa: E402

EXAMPLES = pathlib.Path(__file__).resolve().parents[2] / "examples"
sys.path.insert(0, str(EXAMPLES / "python"))
import make_posed_shapes  # noqa: E402
import sculpt_posed_shapes  # noqa: E402

RIG = make_posed_shapes.RIG
MESH = make_posed_shapes.MESH
SHOULDER = make_posed_shapes.SHOULDER
ELBOW = make_posed_shapes.ELBOW_BEND


def raises(error, call, *args, **kwargs):
    try:
        call(*args, **kwargs)
    except error:
        return True
    return False


def character():
    """The example under an empty root layer, so nothing edits its file."""
    stage = Usd.Stage.CreateInMemory()
    stage.GetRootLayer().subLayerPaths.append(
        (EXAMPLES / "posed_shapes" / "PosedShapes.usda").as_posix())
    return stage


def test_example():
    with tempfile.TemporaryDirectory() as folder:
        made = pathlib.Path(folder) / "made.usda"
        make_posed_shapes.make(made)
        shipped = EXAMPLES / "posed_shapes" / "PosedShapes.usda"
        assert made.read_text() == shipped.read_text(), "example is stale"
        out = pathlib.Path(folder) / "sculpted.usda"
        errors = sculpt_posed_shapes.run(out)
        assert len(errors) == 5 and max(errors) < 1e-5, errors
        stage = Usd.Stage.Open(str(out))
        firing = shapes.RigWatcher(stage, RIG).firing(MESH)
        assert len(firing) == 3
        assert all(abs(f["weight"] - 1) < 1e-5 for f in firing), firing
        del stage


def test_shapes():
    stage = character()
    mover = shapes.find_mover(stage, RIG, MESH)
    assert mover == shapes.ensure_mover(stage, RIG, MESH)
    shape = shapes.create_shape(stage, mover, "Puff")
    listed = shapes.list_shapes(stage, mover)
    sample = listed[-1]["samples"][-1]["path"]
    assert listed[-1]["path"] == shape

    offsets = np.array([[0, 1, 0], [0, 0, 2]], np.float32)
    assert shapes.add_deltas(stage, sample, [3, 5], offsets) == 2
    indices, read = shapes.read_deltas(stage, Sdf.Path(sample))
    assert indices.tolist() == [3, 5] and (read == offsets).all()
    shapes.scale_deltas(stage, sample, 0.5)
    assert (shapes.read_deltas(stage, sample)[1] == offsets / 2).all()
    assert shapes.erase_deltas(stage, sample, [3]) == 1
    assert raises(ValueError, shapes.add_deltas, stage, sample, [1, 2], [1.0])
    assert raises(ValueError, shapes.add_deltas, stage, "/None", [1], [0, 0, 1])

    # No points is not every point, and a cut or wrapped index is no point.
    assert shapes.add_deltas(stage, sample, [7], [0, 1, 0]) == 2
    held = shapes.read_deltas(stage, sample)[1]
    assert shapes.scale_deltas(stage, sample, 0, points=[]) == 2
    assert shapes.copy_deltas(stage, sample, sample, add=True, points=[]) == 2
    assert (shapes.read_deltas(stage, sample)[1] == held).all()
    mask = np.zeros(33 * 16, bool)
    mask[5] = True
    before = stage.GetRootLayer().ExportToString()
    assert raises(TypeError, shapes.erase_deltas, stage, sample, mask)
    assert raises(TypeError, shapes.add_deltas, stage, sample, [9.9],
                  [0, 1, 0])
    for wide in (np.array([2**32 + 7]), np.array([-2**31 - 1]),
                 np.array([2**63 + 7], np.uint64)):
        assert raises(ValueError, shapes.add_deltas, stage, sample, wide,
                      [0, 1, 0])
    assert raises(ValueError, shapes.add_deltas, stage, sample, [1, 2],
                  np.ones((3, 2)))
    assert stage.GetRootLayer().ExportToString() == before
    assert raises(TypeError, shapes.list_shapes, None, mover)
    assert shapes.erase_deltas(stage, sample, np.array([7], np.uint8)) == 1

    # The points opposite each other across the arm; 5 has none here.
    opposite = np.arange(33 * 16)
    opposite[5] = -1
    _, unmatched = shapes.mirror_deltas(stage, sample, opposite, 2,
                                        mode="flip")
    assert unmatched.tolist() == [5]

    shape = shapes.rename_shape(stage, shape, "Swell")
    copy = shapes.duplicate_shape(stage, shape, "Copy")
    shapes.remove_shape(stage, copy)
    assert [s["path"].rpartition("/")[2] for s in
            shapes.list_shapes(stage, mover)][-1] == "Swell"
    shapes.remove_shape(stage, shape)


def test_several():
    """Several samples in one change; what one cannot, the rest still do."""
    stage = character()
    mover = shapes.find_mover(stage, RIG, MESH)
    listed = shapes.list_shapes(stage, mover)
    elbow, shoulder = (s["path"] for s in listed)
    samples = [s["samples"][-1]["path"] for s in listed]
    assert all(s["on"] for s in listed)
    assert stage.GetPrimAtPath(listed[0]["interpolator"]).GetTypeName() == \
        "RigExecPoseInterpolator"
    rounds = []
    key = Tf.Notice.Register(Usd.Notice.ObjectsChanged,
                             lambda *args: rounds.append(1), stage)

    def once(edits, done):
        assert len(rounds) == 1, len(rounds)
        rounds.clear()
        assert [e["done"] for e in edits] == done, edits
        assert all(bool(e["reason"]) != e["done"] for e in edits)
        return edits
    up = np.array([[0, 1, 0]], np.float32)
    edits = once(shapes.add_deltas(stage, samples + ["/None"], [3], up),
                 [True, True, False])
    assert [e["path"] for e in edits] == samples + ["/None"]
    assert "/None" in edits[2]["reason"] and edits[0]["points"] == 1
    once(shapes.add_each(stage, samples, [([4], up), ([5, 6], [up, up])]),
         [True] * 2)
    assert shapes.read_deltas(stage, samples[1])[0].tolist() == [3, 5, 6]
    once(shapes.scale_deltas(stage, tuple(samples), 2.0), [True] * 2)
    once(shapes.erase_deltas(stage, samples, [3], [0.75]), [True] * 2)
    assert (shapes.read_deltas(stage, samples[0])[1][0] == up / 2).all()
    once(shapes.prune_deltas(stage, samples, 1.0), [True] * 2)
    assert shapes.read_deltas(stage, samples[0])[0].tolist() == [4]
    once(shapes.replace_each(stage, samples, [([3], up), ([5], up)],
                             whole_shape=True), [True] * 2)
    opposite = np.arange(33 * 16)
    opposite[5] = -1
    edits = once(shapes.mirror_each(
        stage, [(samples[0], samples[1]), (samples[1], samples[0])], opposite,
        2, mode="flip"), [True] * 2)
    assert edits[1]["unmatched"].tolist() == [5]
    assert shapes.read_deltas(stage, samples[1])[0].tolist() == [3, 5]
    assert raises(ValueError, shapes.add_each, stage, samples, [([4], up)])
    assert not rounds

    # Off, a shape stays listed with what drives it.
    before = stage.GetRootLayer().ExportToString()
    once(shapes.set_shapes_on(stage, [elbow], False), [True])
    last = shapes.list_shapes(stage, mover)[-1]
    assert last["path"] == elbow and not last["on"] and last["weight_source"]
    once(shapes.set_shapes_on(stage, [elbow], True), [True])
    assert shapes.list_shapes(stage, mover)[0]["path"] == elbow

    edits = once(shapes.duplicate_shapes(
        stage, [(elbow, "One"), (shoulder, "Two"), (mover, "Three")]),
        [True, True, False])
    made = [e["made"] for e in edits[:2]]
    once(shapes.remove_shapes(stage, made + [mover]), [True, True, False])
    assert len(shapes.list_shapes(stage, mover)) == 2
    key.Revoke()

    # Sculpted together, with one that is off, and one that is no sample.
    off = shapes.create_shape(stage, mover, "Off")
    chosen = samples + [off + "/Full", elbow]
    stage.GetAttributeAtPath(ELBOW).Set(90.0)
    stage.GetAttributeAtPath(SHOULDER).Set(60.0)
    before = [dict(zip(i.tolist(), o.tolist())) for i, o in
              (shapes.read_deltas(stage, s) for s in chosen[:3])]
    session = shapes.SculptSession(stage, RIG)
    posed = session.open(chosen)
    assert posed.samples == chosen[:3] and list(posed.refused) == [elbow]
    measured = posed.measure()
    assert measured["ok"] and np.allclose(measured["shares"], [1, 1, 0],
                                          atol=1e-4)
    assert (posed.scaled_points(1.0) == posed.points).all()
    wanted = posed.points
    indices = np.arange(16 * 16, 17 * 16)
    moves = np.tile(np.float32([0, 0.1, 0.05]), (16, 1))
    wanted[indices] += moves
    result = posed.refine(indices, moves)
    edits = shapes.add_deltas(stage, posed.samples, result["indices"],
                              result["offsets"])
    assert all(e["done"] for e in edits)
    got = shapes.RigWatcher(stage, RIG).points(MESH)
    assert np.abs(got - wanted).max() < 1e-4
    for sample, then in zip(chosen, before):
        now = dict(zip(*(a.tolist() for a in shapes.read_deltas(stage,
                                                                sample))))
        for k, index in enumerate(result["indices"].tolist()):
            assert np.allclose(np.subtract(now[index], then.get(index, [0] * 3)),
                               result["offsets"][k], atol=1e-6)
    assert raises(ValueError, session.open, [elbow, mover])


def test_one_edit():
    """Each operation is one change of the stage, and one_edit makes several
    so; a call that raises is none."""
    stage = character()
    mover = shapes.find_mover(stage, RIG, MESH)
    elbow, shoulder = (s["path"] for s in shapes.list_shapes(stage, mover))
    rounds = []
    key = Tf.Notice.Register(Usd.Notice.ObjectsChanged,
                             lambda *args: rounds.append(1), stage)
    shapes.create_shape(stage, mover, "Puff")
    assert len(rounds) == 1

    def both(private, others=(elbow, shoulder)):
        made = shapes.create_shape(private, mover, "Both")
        shapes.combine_shapes(private, made, others)
        assert private.GetPrimAtPath(made) and not stage.GetPrimAtPath(made)
        return made
    before = stage.GetRootLayer().ExportToString()
    assert raises(ValueError, shapes.one_edit, stage,
                  lambda private: both(private, [elbow]))
    assert len(rounds) == 1
    assert stage.GetRootLayer().ExportToString() == before
    made = shapes.one_edit(stage, both)
    assert len(rounds) == 2 and stage.GetPrimAtPath(made)
    key.Revoke()


def test_poses():
    stage = character()
    mover = shapes.find_mover(stage, RIG, MESH)
    elbow, _ = shapes.list_shapes(stage, mover)
    pose = elbow["weight_source"].partition(".")[0]
    values, refused = shapes.read_pose_goal(stage, pose, 0.5)
    assert values == {ELBOW: 45} and not refused

    watcher = shapes.RigWatcher(stage, RIG)
    weights = watcher.weight_along_pose(pose, 4)
    assert len(weights) == 5
    assert abs(weights[0]) < 1e-5 and abs(weights[-1] - 1) < 1e-5
    assert abs(watcher.measure_driver(RIG + "/Joints/Upper/Fore",
                                      overrides={ELBOW: 90})["angle"] -
               np.pi / 2) < 1e-5
    assert watcher.find_turned_joint([ELBOW], overrides={ELBOW: 30}).endswith(
        "/Fore")
    assert shapes.find_joint_controls(
        stage, RIG, RIG + "/Joints/Upper/Fore")[0]

    # Muted, a shape leaves the mesh and the other shapes keep their weights.
    shapes.add_deltas(stage, elbow["samples"][-1]["path"], [100], [0, 1, 0])
    watcher = shapes.RigWatcher(stage, RIG)
    before = stage.GetRootLayer().ExportToString()
    bent = {ELBOW: 90, SHOULDER: 60}
    mute = shapes.mute_shapes([elbow["path"]])
    shown = watcher.points(MESH, overrides=bent)
    hidden = watcher.points(MESH, overrides={**bent, **mute})
    assert abs(np.linalg.norm(shown[100] - hidden[100]) - 1) < 1e-5
    assert (np.delete(shown, 100, 0) == np.delete(hidden, 100, 0)).all()
    left = watcher.firing(MESH, overrides={**bent, **mute})
    assert len(left) == 1 and abs(left[0]["weight"] - 1) < 1e-5
    assert stage.GetRootLayer().ExportToString() == before
    # No combination reads it, so turning it off looks the same as muting it.
    assert watcher.preview_off([elbow["path"]], overrides=bent) == mute
    assert stage.GetRootLayer().ExportToString() == before

    # A pose where the rig stands, and its shape; first as a proposal.
    there = {ELBOW: 45}
    args = dict(name="Half", overrides=there)
    planned = watcher.add_pose_here([ELBOW], mover, propose=True, **args)
    assert stage.GetRootLayer().ExportToString() == before
    added = watcher.add_pose_here([ELBOW], mover, **args)
    assert added["pose"] == planned["pose"]
    assert not added["new_interpolator"]
    assert shapes.read_pose_goal(stage, added["pose"])[0] == there
    assert shapes.RigWatcher(stage, RIG).firing(
        MESH, overrides=there)[0]["shape"] == added["shape"]
    # A second pose there would be the same one.
    assert raises(ValueError, shapes.RigWatcher(stage, RIG).add_pose_here,
                  [ELBOW], mover, name="Again", overrides=there)


    # The recorded values reach the pose; with other values recorded the
    # controls are corrected, and set in one edit.
    watcher = shapes.RigWatcher(stage, RIG)
    reach = watcher.reach_pose(pose)
    assert reach["values"] == {ELBOW: 90} and reach["evaluations"] == 1
    stage.GetAttributeAtPath(pose + ".rigExec:poseControlValues").Set([70.0])
    reach = watcher.go_to_pose(pose)
    assert reach["recorded_weight"] < 0.99
    assert abs(reach["weight"] - 1) < 1e-3
    assert abs(stage.GetAttributeAtPath(ELBOW).Get() - 90) < 0.1
    assert shapes.read_pose_goal(stage, pose, 0, rest={ELBOW: 20})[0] == {
        ELBOW: 20}
    assert raises(TypeError, shapes.RigWatcher, None, RIG)


def test_sculpt():
    stage = character()
    mover = shapes.find_mover(stage, RIG, MESH)
    sample = shapes.list_shapes(stage, mover)[0]["samples"][-1]["path"]
    posed = shapes.PosedShape(stage, RIG, sample)
    assert not posed.measure(points=[], overrides={ELBOW: 90})["ok"]
    measured = posed.measure(overrides={ELBOW: 90})
    assert measured["ok"] and measured["limited"].size == 0
    result = posed.refine([5], [[0.1, 0, 0]])
    assert result["ok"] and result["unreached"].size == 0

    # One session for every sample, and it follows the edits.
    session = shapes.SculptSession(stage, RIG)
    first = session.open(sample)
    assert (first.measure(overrides={ELBOW: 90})["ok"]
            and (first.points == posed.points).all())
    other = shapes.create_shape(stage, mover, "Second") + "/Full"
    shapes.add_deltas(stage, other, [5], [0, 1, 0])
    assert session.prepare()
    builds = session.build_count
    second = session.open(other)
    on = {other.rsplit("/", 1)[0] + ".inputs:weight": 1.0}
    assert second.measure(overrides=on)["ok"]
    assert (second.points[5] != first.points[5]).any()
    assert first.measure(overrides={ELBOW: 90})["ok"]
    assert (first.points == posed.points).all()
    assert raises(ValueError, session.open, mover)
    assert raises(ValueError, shapes.SculptSession, stage, mover)
    assert session.build_count >= builds

    # Other Python threads run while the rig evaluates. The interpreter would
    # not switch by itself for so long, only where the call lets go of it.
    ran = []
    stop = threading.Event()

    def count():
        while not stop.is_set():
            ran.append(1)
            time.sleep(0)

    interval = sys.getswitchinterval()
    sys.setswitchinterval(100)
    thread = threading.Thread(target=count)
    thread.start()
    try:
        inside = 0
        for _ in range(20):
            before = len(ran)
            posed.measure(overrides={ELBOW: 90})
            inside += len(ran) - before
        assert inside > 0
    finally:
        stop.set()
        sys.setswitchinterval(interval)
        thread.join()


def test_weights():
    stage = character()
    skin = next(str(p.GetPath()) for p in stage.Traverse()
                if p.GetTypeName() == "RigExecSkinMover")
    indices, weights = shapes.read_skin_weights(stage, skin)
    assert indices.shape == weights.shape == (33 * 16, 2)
    shapes.apply_skin_edit(stage, skin, 1, [0, 1], [0.25, 0.5])
    held = shapes.influences_at(stage, skin, 0)
    assert held[0][0].endswith("/Upper") and abs(held[0][1] - 0.75) < 1e-6
    shapes.write_skin_weights(stage, skin, indices, weights)
    assert (shapes.read_skin_weights(stage, skin)[1] == weights).all()
    assert raises(ValueError, shapes.write_skin_weights, stage, skin,
                  indices[:, :1], weights)

    # Blocked arrays, whatever the element size says.
    for name in ("jointIndices", "jointWeights"):
        stage.GetAttributeAtPath(skin + ".rigExec:" + name).Block()
    stage.GetAttributeAtPath(skin + ".rigExec:elementSize").Set(0)
    assert shapes.read_skin_weights(stage, skin)[0].size == 0
    assert raises(ValueError, shapes.influences_at, stage, skin, 0)

    mover = shapes.find_mover(stage, RIG, MESH)
    shapes.apply_weight_edit(stage, RIG, mover, "add", text="painted",
                             point_count=33 * 16)
    tree = shapes.read_weight_tree(stage, mover)
    assert [node["kind"] for node in tree] == ["static"]
    assert raises(ValueError, shapes.apply_weight_edit, stage, RIG, mover,
                  "strength", node=tree[0]["path"], values=[0.5])
    assert shapes.read_static_weight(stage, tree[0]["path"],
                                     33 * 16).shape == (33 * 16,)


def main():
    rigexec.load_schema_plugin(sys.argv[1] if len(sys.argv) > 1 else None)
    test_example()
    test_shapes()
    test_several()
    test_one_edit()
    test_poses()
    test_sculpt()
    test_weights()
    print("rigexec.shapes: ok")


if __name__ == "__main__":
    main()
