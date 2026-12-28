"""rigexec.sculpt: strokes on points, fields and skins, from numpy and Vt."""

from test_rigexec_python import _setup_environment
_setup_environment()

import numpy as np
from pxr import Gf, Vt

from rigexec import sculpt

SIDE = 21


def raises(error, call, *args, **kwargs):
    try:
        call(*args, **kwargs)
    except error:
        return True
    return False


def grid():
    ticks = np.linspace(-1, 1, SIDE, dtype=np.float32)
    x, y = np.meshgrid(ticks, ticks)
    points = np.stack([x.ravel(), y.ravel(), np.zeros(SIDE * SIDE)], axis=1)
    corners = [(j * SIDE + i, j * SIDE + i + 1, (j + 1) * SIDE + i + 1,
                (j + 1) * SIDE + i)
               for j in range(SIDE - 1) for i in range(SIDE - 1)]
    return points.astype(np.float32), [4] * len(corners), np.ravel(corners)


def path(a, b, count=9):
    return [sculpt.Sample(tuple(np.add(a, np.subtract(b, a) * t)),
                          normal=(0, 0, 1), time=float(t))
            for t in np.linspace(0, 1, count)]


def main():
    points, counts, corners = grid()
    count = len(points)
    topology = sculpt.Topology(count, Vt.IntArray(counts), corners)
    assert topology.point_count == count and topology.face_count == len(counts)
    assert list(topology.neighbors(0)) == [1, SIDE]
    assert raises(ValueError, sculpt.Topology, 2, [3], [0, 1, 2])

    # A Vt array, a list and a numpy array all do for points.
    vt = Vt.Vec3fArray.FromNumpy(points)
    surface = sculpt.Surface(topology, vt, threads=4)
    assert np.array_equal(surface.points, points)
    assert raises(ValueError, sculpt.Surface, topology, points[1:])
    hit = surface.raycast(Gf.Vec3f(0.03, 0.02, 5), (0, 0, -1))
    assert abs(hit["distance"] - 5) < 1e-5 and hit["normal"][2] > 0.99
    assert surface.raycast((0, 0, 5), (0, 0, 1)) is None
    near, far = surface.points_along((0, 0, 0), 0.42)
    assert len(near) == len(far) > 30 and far.max() <= 0.4201
    assert len(surface.points_in_radius((0, 0, 0), 0.42)) == len(near)

    mirror = sculpt.MirrorMap(points)
    assert mirror.unmatched_count == 0 and mirror.seam_count == SIDE

    # Every brush by name, each with its keywords.
    stroke = sculpt.PointStroke()
    lifted = points + (0, 0, 0.1)
    for name, info in sculpt.point_brushes().items():
        surface.points, surface.mask = points, None
        brush = sculpt.PointBrush(name, 0.5, strength=0.7)
        assert brush.kind == name and abs(brush.strength - 0.7) < 1e-6
        stroke.begin(surface, brush, base=lifted, source=lifted, mirror=mirror)
        for sample in path((-0.3, 0, 0), (0.3, 0.2, 0.1)):
            sample_changes, values = stroke.dab(sample)
            assert len(sample_changes) == len(values)
        stroke.end()
        assert stroke.report["dabs"] > 0, name
        assert (len(surface.mask) > 0) == info["paints_mask"], name

    surface.points, surface.mask = points, None
    brush = sculpt.PointBrush("draw", 0.5, distance="volume", profile="linear")
    stroke.begin(surface, brush, mirror=mirror)
    assert raises(ValueError, stroke.begin, surface, brush)
    stroke.dab(path((-0.3, 0, 0), (0.3, 0.2, 0)))
    changed, deltas = stroke.end()
    after = points.copy()
    after[changed] += deltas
    assert np.allclose(after, surface.points, atol=1e-6)
    assert deltas[:, 2].max() > 0.01
    assert stroke.report["changed"] == len(changed)
    flipped = surface.points[mirror.partner] * (-1, 1, 1)
    assert np.allclose(flipped, surface.points, atol=1e-5)

    # The stroke as text plays again to the same bits.
    drawn, text = surface.points, stroke.record()
    surface.points = points
    stroke.replay(text, surface, mirror=mirror)
    stroke.end()
    assert np.array_equal(surface.points, drawn)
    stroke.replay(text, surface)
    stroke.cancel()
    assert np.array_equal(surface.points, drawn)
    assert raises(ValueError, stroke.replay, "nonsense", surface)

    assert raises(ValueError, sculpt.PointBrush, "nosuch", 1.0)
    assert raises(TypeError, sculpt.PointBrush, "draw", 1.0, width=2)
    assert raises(ValueError, sculpt.PointBrush, "draw", 1.0, profile="odd")
    assert raises(ValueError, stroke.begin, surface,
                  sculpt.PointBrush("eraseDelta", 1.0))

    # A field, in place.
    surface.points = points
    field = np.zeros(count, np.float32)
    paint = sculpt.WeightStroke()
    add = sculpt.WeightBrush("add", 0.5, strength=1.0, value=0.5)
    paint.begin(surface, field, add)
    paint.dab(path((0, 0, 0), (0.2, 0, 0)))
    changed, now, before = paint.end()
    assert np.array_equal(field[changed], now) and not before.any()
    assert abs(field.max() - 0.5) < 1e-5
    assert raises(TypeError, paint.begin, surface, [0.0] * count, add)
    assert raises(TypeError, paint.begin, surface, np.zeros(count), add)

    # A skin: rows keep their sum, a lock keeps its weight, old rows undo.
    x = (points[:, 0] + 1) / 2
    weights = np.stack([1 - x, x * 0.5, x * 0.5], axis=1).astype(np.float32)
    indices = np.tile([0, 1, 2], (count, 1))
    skin = sculpt.SkinTable(indices, weights, 3, 4, [False, True, False, False])
    paint.begin(surface, skin, add, influence=3)
    paint.dab(path((0, 0, 0), (0.2, 0, 0)))
    changed, ids, now, old_ids, old = paint.end()
    assert now.shape == (len(changed), 3) and ids.shape == now.shape
    assert np.allclose(skin.weights.sum(axis=1), 1, atol=1e-5)
    assert np.array_equal(skin.influence_weights(1), weights[:, 1])
    assert skin.influence_weights(3).max() > 0.3
    assert np.array_equal(old, weights[changed])
    assert paint.report["unnormalized"] == 0
    assert raises(ValueError, paint.begin, surface, skin, add, influence=9)

    pairs = sculpt.pair_influences(
        [(0, 0, 0), (1, 2, 0), (1, 2, 0), (-1, 2, 0), (-1, 2, 0), (2, 1, 0)],
        ["root", "arm_l", "arm_l_twist", "arm_r_twist", "arm_r", "bag_l"])
    assert pairs.tolist() == [0, 4, 3, 2, 1, -1]
    assert len(sculpt.pair_influences(np.zeros((0, 3), np.float32))) == 0
    assert raises(ValueError, sculpt.pair_influences, [(1, 0, 0)], ["a", "b"])

    # What a stroke borrows stays as it is until the stroke is over.
    def refuses(change, *args):
        assert raises(ValueError, change, *args), change
    wide = sculpt.WeightBrush("replace", 2.0, value=0.4)
    before = skin.weights
    paint.begin(surface, skin, wide, influence=0)
    paint.dab(path((0, 0, 0), (0.2, 0, 0)))
    refuses(skin.set_element_size, 1)
    refuses(skin.set_weights, 0, [0], [0.5])
    refuses(skin.normalize)
    refuses(setattr, skin, "locked", [])
    refuses(setattr, surface, "mask", None)
    refuses(setattr, surface, "points", points)
    refuses(stroke.begin, surface, brush)
    paint.dab(path((0.2, 0, 0), (0.5, 0.5, 0)))
    paint.cancel()
    assert np.array_equal(skin.weights, before)
    clone = sculpt.WeightBrush("clone", 0.5)
    source = sculpt.SkinTable(indices, weights, 3, 4)
    paint.begin(surface, skin, clone, influence=0, source=source)
    refuses(source.set_element_size, 1)
    paint.end()
    source.set_element_size(4)
    stroke.begin(surface, sculpt.PointBrush("mask", 0.5))
    stroke.dab(path((0, 0, 0), (0.2, 0, 0)))
    refuses(setattr, surface, "mask", None)
    stroke.dab(path((0.2, 0, 0), (0.5, 0.5, 0)))
    stroke.end()
    surface.mask = None
    # One dropped half way lets go too.
    gone = sculpt.PointStroke()
    gone.begin(surface, brush, mirror=mirror)
    del gone
    surface.points = points

    # Several influences as one, and a group's operations.
    skin.locked = [False, True, False, False]
    whole = sculpt.WeightBrush("replace", 2.0, value=0.4, strength=1.0)
    paint.begin(surface, skin, whole, influence=np.array([2, 3]))
    paint.dab(path((0, 0, 0), (0.2, 0, 0)))
    text = paint.record()
    paint.end()
    assert "influences 2 2 3" in text
    total = skin.group_weights([2, 3])
    assert abs(total[count // 2] - 0.4) < 1e-5
    assert np.allclose(skin.weights.sum(axis=1), 1, atol=1e-5)
    assert np.array_equal(skin.influence_weights(1), weights[:, 1])
    painted = skin.weights
    assert raises(ValueError, paint.begin, surface, skin, whole, influence=[])
    clip = skin.copy_influences([2, 3])
    assert clip.influences == [2, 3]
    assert clip.weights.shape == (len(clip.points), 2)
    report = skin.remove_influences(topology, [2, 1, 3])
    assert [r["outcome"] for r in report["influences"]] == [
        "changed", "locked", "changed"]
    assert report["changed"] == len(report["points"])
    assert np.array_equal(report["old_weights"], painted[report["points"]])
    assert np.array_equal(report["weights"], skin.weights[report["points"]])
    assert set(np.flatnonzero(skin.group_weights([2, 3]))) == set(
        report["stuck"])
    skin.paste_influences(clip, [2, 3])
    assert abs(skin.group_weights([2, 3])[count // 2] - 0.4) < 1e-4
    skin.smooth_influences(topology, 2, strength=0.5, iterations=2)
    skin.prune_influences([2, 3], 0.05)
    report = skin.mirror_influences(mirror, points, "positiveToNegative",
                                    [0, 1, 3, -1], [2, 3])
    assert report["influences"][1]["outcome"] == "noOtherSide"
    shares = skin.influences_at([count // 2, count // 2 + 1])
    assert abs(sum(s["mean"] for s in shares) - 1) < 1e-5
    assert shares == sorted(shares, key=lambda s: -s["mean"])
    assert 1 in [s["influence"] for s in skin.influences_beside([0, 2])]
    assert raises(ValueError, skin.prune_influences, [7], 0.1)

    # Whole-mesh operations say what they did.
    skin.locked = []
    assert skin.limit(2)["unnormalized"] == 0
    assert (np.count_nonzero(skin.weights, axis=1) <= 2).all()
    for report in (skin.prune(0.05), skin.normalize(),
                   skin.hammer(topology, [5, 6]),
                   skin.flood(topology, 0, sculpt.WeightBrush("smooth", 1.0)),
                   skin.mirror(mirror, points, "positiveToNegative",
                               [0, 1, 2, 3]),
                   skin.set_weights(3, [0, 1], [0.5, 0.25])):
        assert report["unnormalized"] == 0
    assert abs(skin.influence_weights(3)[0] - 0.5) < 1e-6
    flooded = sculpt.flood_weights(topology, field,
                                   sculpt.WeightBrush("replace", 1.0, value=0.2,
                                                      strength=1.0))
    assert np.allclose(flooded, 0.2)
    halves = np.where(points[:, 0] > 0, 1, 0.5).astype(np.float32)
    assert sculpt.mirror_weights(mirror, points, "negativeToPositive",
                                 halves).max() == 0.5
    assert sculpt.prune_weights([0.1, 0.5], 0.2).tolist() == [0, 0.5]
    assert raises(ValueError, sculpt.prune_weights, [0.1], float("nan"))
    assert sculpt.normalize_weights([0.1, 0.5]).max() == 1
    assert abs(sculpt.hammer_weights(topology, [0], halves)[0] - 0.5) < 1e-6
    print("rigexec.sculpt: ok")


if __name__ == "__main__":
    main()
