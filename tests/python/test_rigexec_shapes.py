"""rigexec.shapes: shapes, poses and weights authored and evaluated from
Python, over the arm that examples/python/make_posed_shapes.py builds, and
the script that sculpts it."""

import pathlib
import sys
import tempfile

from test_rigexec_python import _setup_environment
_setup_environment()

import numpy as np  # noqa: E402
from pxr import Sdf, Usd  # noqa: E402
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
        assert len(errors) == 4 and max(errors) < 1e-5, errors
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
    test_poses()
    test_weights()
    print("rigexec.shapes: ok")


if __name__ == "__main__":
    main()
