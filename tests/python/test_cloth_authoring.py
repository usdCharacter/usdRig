"""rigexec's authoring helpers and reports, on two strips under a moving box.

A box hangs under an Xform that a control turns; two strips run from a still
point to it. Covers add_wrap (rest pose kept, rigid motion followed, tubes
matched to their own strip), pin_to_part (pins, weights, order, errors),
start_cloth (neighbouring frames continue one simulation), the colliders
(closed outward shells, moving with the part, a still one not setting the
cloth aside, soft contact linked once), the misspelled-property error (raised
for a real mistake, silent on every example rig) and explain and check.

Usage: test_cloth_authoring.py [<generated schema resources dir>]
"""

import math
import pathlib
import sys
import unittest

from test_rigexec_python import _setup_environment
_setup_environment()

from pxr import Gf, Usd, UsdGeom, Vt  # noqa: E402
import rigexec  # noqa: E402

try:
    import numpy as np
except ImportError:
    print("SKIP: numpy is not installed")
    sys.exit(0)

_RESOURCES = None
for _argument in list(sys.argv[1:]):
    if (pathlib.Path(_argument) / "plugInfo.json").is_file():
        _RESOURCES = _argument
        sys.argv.remove(_argument)
rigexec.load_schema_plugin(_RESOURCES)

_REPO = pathlib.Path(__file__).resolve().parents[2]
RIG = "/M/Rig"
STRIPS = "/M/Strips"
TUBES = "/M/Tubes"
ROWS = 12


def _mesh(stage, path, points, counts, indices):
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(
        Vt.Vec3fArray.FromNumpy(np.array(points, np.float32)))
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    return mesh


def _box(stage, path, lo, hi):
    corners = [[(lo, hi)[(k >> a) & 1][a] for a in range(3)] for k in range(8)]
    return _mesh(stage, path, corners, [4] * 6, [
        0, 2, 3, 1, 4, 5, 7, 6, 0, 1, 5, 4, 2, 6, 7, 3, 0, 4, 6, 2, 1, 3, 7, 5])


def _model():
    """Strips along X at y = 0 and y = 0.08; square tubes round each; a box
    under /M/Arm from x = 1.0, with a second box on a nested part."""
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(24)
    stage.SetStartTimeCode(1)
    stage.SetEndTimeCode(12)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/M").GetPrim())
    UsdGeom.Xform.Define(stage, "/M/Arm")
    UsdGeom.Xform.Define(stage, "/M/Arm/Tip")
    _box(stage, "/M/Arm/Shape", (1.0, -0.2, 0.9), (1.6, 0.3, 1.1))
    _box(stage, "/M/Arm/Tip/Shape", (1.6, -0.1, 0.0), (1.8, 0.2, 1.0))
    points, counts, indices = [], [], []
    tubes, sides, corners = [], [], []
    for number in range(2):
        first, base = len(points), len(tubes)
        for row in range(ROWS):
            x = row / (ROWS - 1.0)
            z = 1.0 - 0.8 * x * (1 - x)
            for across in (-1, 0, 1):
                points.append((x, 0.08 * number + 0.02 * across, z))
            for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                tubes.append((x, 0.08 * number + 0.025 * a, z + 0.025 * b))
        for row in range(ROWS - 1):
            for k in range(2):
                p = first + 3 * row + k
                counts.append(4)
                indices += [p, p + 1, p + 4, p + 3]
            for k in range(4):
                p, q = base + 4 * row + k, base + 4 * row + (k + 1) % 4
                sides.append(4)
                corners += [p, q, q + 4, p + 4]
    _mesh(stage, STRIPS, points, counts, indices)
    _mesh(stage, TUBES, tubes, sides, corners)
    return stage


def _translate(x, y, z):
    return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1]


def _rig(stage, carry=True):
    builder = rigexec.Builder.create(stage, RIG, "M")
    arm = builder.add_control("Arm", _translate(1, 0, 1))
    tip = builder.add_control("Tip", _translate(0.6, 0, 0), parent=arm.path)
    chain = builder.new_mover_chain("Movers")
    if carry:
        chain.add_matrix_mover("ArmCarry", arm.path, None, "/M/Arm",
                               read_phase="final")
        chain.add_matrix_mover("TipCarry", tip.path, None, "/M/Arm/Tip",
                               read_phase="final")
    turn = stage.GetAttributeAtPath(arm.path + ".avars:ry")
    turn.Set(0.0, 1)
    turn.Set(40.0, 12)
    return chain, arm.path, tip.path


def _cloth(stage, chain):
    cloth = chain.add_cloth_mover("Cloth", 1.0, STRIPS + ".points")
    cloth.set_gravity(0, 0, -9.81)
    cloth.set_thickness(0.02)
    cloth.set_collision_depth(0.05)
    cloth.set_tethers(False)
    return cloth.path


def _ends(near):
    """Point numbers of both strips' first or last two rows."""
    rows = range(0, 2) if near else range(ROWS - 2, ROWS)
    return [3 * (ROWS * strip + row) + k
            for strip in range(2) for row in rows for k in range(3)]


def _full():
    """The whole recipe on the model."""
    stage = _model()
    chain, arm, tip = _rig(stage)
    cloth = _cloth(stage, chain)
    rigexec.pin_to_part(stage, cloth, _ends(True))
    rigexec.pin_to_part(stage, cloth, _ends(False), arm)
    rigexec.start_cloth(stage, cloth, -10)
    rigexec.add_part_collider(stage, cloth, "/M/Arm", arm)
    rigexec.add_floor_collider(stage, cloth)
    rigexec.add_wrap(stage, RIG + "/Movers/Wrap", TUBES, STRIPS)
    return stage, cloth, arm


def _points(pose, path):
    return np.frombuffer(pose.moved_points_bytes(path + ".points"),
                         np.float32).reshape(-1, 3).astype(float)


def _rest(stage, path):
    return np.array(UsdGeom.Mesh.Get(stage, path).GetPointsAttr().Get(), float)


def _signed_volume(points, mesh):
    volume, at = 0.0, 0
    order = list(mesh.GetFaceVertexIndicesAttr().Get())
    for count in mesh.GetFaceVertexCountsAttr().Get():
        face = order[at:at + count]
        at += count
        for k in range(1, count - 1):
            a, b, c = (points[face[j]] for j in (0, k, k + 1))
            volume += np.dot(a, np.cross(b, c)) / 6
    return volume


class WrapTest(unittest.TestCase):

    def _wrapped(self):
        stage = _model()
        chain, arm, _ = _rig(stage)
        # The driver is carried rigidly, so the wrap has an exact answer.
        chain.add_matrix_mover("Rigid", arm, None, STRIPS + ".points",
                               read_phase="final")
        found = rigexec.add_wrap(stage, RIG + "/Movers/Wrap", TUBES, STRIPS)
        rig = rigexec.Rig(stage, RIG)
        rig.compile()
        self.assertEqual(rig.skipped_operations(), {})
        return stage, rig, found

    def test_keeps_the_rest_and_follows_rigidly(self):
        stage, rig, found = self._wrapped()
        self.assertEqual((found["target_pieces"], found["driver_pieces"]),
                         (2, 2))
        rest = _rest(stage, TUBES)
        np.testing.assert_allclose(_points(rig.evaluate(1.0), TUBES), rest,
                                   atol=1e-5)
        angle = math.radians(40.0)
        at = rest - (1, 0, 1)
        turned = np.stack([
            at[:, 0] * math.cos(angle) + at[:, 2] * math.sin(angle),
            at[:, 1],
            at[:, 2] * math.cos(angle) - at[:, 0] * math.sin(angle)], 1)
        np.testing.assert_allclose(_points(rig.evaluate(12.0), TUBES),
                                   turned + (1, 0, 1), atol=1e-4)

    def test_each_piece_binds_to_its_own_strip(self):
        stage = _model()
        strips, tubes = _rest(stage, STRIPS), _rest(stage, TUBES)
        strip = UsdGeom.Mesh.Get(stage, STRIPS)
        tube = UsdGeom.Mesh.Get(stage, TUBES)
        bound = rigexec.bind_wrap(
            tubes, (tube.GetFaceVertexCountsAttr().Get(),
                    tube.GetFaceVertexIndicesAttr().Get()),
            strips, (strip.GetFaceVertexCountsAttr().Get(),
                     strip.GetFaceVertexIndicesAttr().Get()))
        vertices = np.array(bound["pointIndices"])
        points = np.array(bound["vertices"])
        # Every driver point a tube binds to is on the same strip as the tube.
        offsets = list(bound["polygonOffsets"]) + [len(vertices)]
        starts = list(bound["vertexOffsets"]) + [len(offsets) - 1]
        for k, point in enumerate(points):
            used = vertices[offsets[starts[k]]:offsets[starts[k + 1]]]
            self.assertTrue(np.all(used // (3 * ROWS) == point // (4 * ROWS)))


class PinTest(unittest.TestCase):

    def test_pins_follow_their_part(self):
        stage = _model()
        chain, arm, _ = _rig(stage)
        cloth = _cloth(stage, chain)
        self.assertIsNone(rigexec.pin_to_part(stage, cloth, _ends(True)))
        mover = rigexec.pin_to_part(stage, cloth, _ends(False), arm)
        self.assertTrue(stage.GetPrimAtPath(mover))
        rig = rigexec.Rig(stage, RIG)
        rig.compile()
        order = [m["path"] for m in rig.mover_order()]
        self.assertLess(order.index(mover), order.index(cloth))
        rest, now = _rest(stage, STRIPS), _points(rig.evaluate(12.0), STRIPS)
        np.testing.assert_allclose(now[_ends(True)], rest[_ends(True)],
                                   atol=1e-6)
        moved = np.linalg.norm(now[_ends(False)] - rest[_ends(False)], axis=1)
        self.assertGreater(moved.max(), 0.01)

    def test_errors(self):
        stage = _model()
        chain, arm, tip = _rig(stage)
        cloth = _cloth(stage, chain)
        rigexec.pin_to_part(stage, cloth, [0, 1], arm)
        with self.assertRaisesRegex(ValueError, "already pinned"):
            rigexec.pin_to_part(stage, cloth, [1, 2], tip)
        with self.assertRaisesRegex(ValueError, "in one call"):
            rigexec.pin_to_part(stage, cloth, [5], arm)
        with self.assertRaisesRegex(ValueError, "from 0 to"):
            rigexec.pin_to_part(stage, cloth, [10 ** 6], tip)


class StartTest(unittest.TestCase):

    def test_neighbouring_frames_continue_one_simulation(self):
        """The start frame shows the shape entering the cloth, and the frames
        after it fall from there, whichever is asked for first."""
        stage, cloth, _ = _full()
        prim = stage.GetPrimAtPath(cloth)
        self.assertEqual(prim.GetAttribute("rigExec:windowFrames").Get(), 23)
        self.assertEqual(rigexec.start_cloth(stage, cloth, 4), 9)
        prim.GetAttribute("rigExec:pinWeights").Set([0.0] * (6 * ROWS))
        rest = _rest(stage, STRIPS)
        for order in ((4, 5, 6), (6, 4, 5)):
            rig = rigexec.Rig(stage, RIG)
            rig.compile()
            fall = {f: (rest - _points(rig.evaluate(float(f)), STRIPS))[:3, 2]
                    .mean() for f in order}
            self.assertAlmostEqual(fall[4], 0.0, places=5)
            # Free fall, g t^2 / 2, after one and two frames.
            self.assertAlmostEqual(fall[5], 9.81 / 2 / 24 ** 2, delta=0.003)
            self.assertAlmostEqual(fall[6], 9.81 * 2 / 24 ** 2, delta=0.006)

    def test_refuses_a_window_the_solver_cannot_hold(self):
        stage = _model()
        chain, _, _ = _rig(stage)
        cloth = _cloth(stage, chain)
        with self.assertRaisesRegex(ValueError, "1 to 1024"):
            rigexec.start_cloth(stage, cloth, -2000)


class ColliderTest(unittest.TestCase):

    def test_shells(self):
        stage, cloth, arm = _full()
        rel = stage.GetPrimAtPath(cloth).GetRelationship("rigExec:colliders")
        self.assertEqual([str(t) for t in rel.GetTargets()],
                         [RIG + "/Colliders/Arm", RIG + "/Colliders/Floor"])
        shell = UsdGeom.Mesh.Get(stage, RIG + "/Colliders/Arm")
        points = np.array(shell.GetPointsAttr().Get(), float)
        self.assertGreater(_signed_volume(points, shell), 0)
        # The nested part moves by itself, so its box is not in this shell.
        self.assertGreater(points[:, 2].min(), 0.7)
        links = stage.GetPrimAtPath(cloth).GetRelationship(
            "rigExec:constraints").GetTargets()
        self.assertEqual(len(links), 1)
        contact = stage.GetPrimAtPath(links[0])
        self.assertEqual(contact.GetAttribute("rigExec:mode").Get(), "soft")
        self.assertAlmostEqual(
            contact.GetAttribute("inputs:thickness").Get(), 0.02)

    def test_a_still_collider_does_not_set_the_cloth_aside(self):
        stage, cloth, _ = _full()
        rig = rigexec.Rig(stage, RIG)
        rig.compile()
        self.assertEqual(rig.skipped_operations(), {})
        pose = rig.evaluate(12.0)
        floor = RIG + "/Colliders/Floor"
        np.testing.assert_allclose(_points(pose, floor), _rest(stage, floor))
        shell = RIG + "/Colliders/Arm"
        self.assertGreater(np.abs(
            _points(pose, shell) - _rest(stage, shell)).max(), 0.1)

    def test_needs_the_parts_carried_first(self):
        stage = _model()
        chain, arm, _ = _rig(stage, carry=False)
        cloth = _cloth(stage, chain)
        with self.assertRaisesRegex(ValueError, "nothing moves /M/Arm yet"):
            rigexec.add_part_collider(stage, cloth, "/M/Arm", arm)


class ReportTest(unittest.TestCase):

    def test_compile_refuses_a_misspelled_property(self):
        stage, cloth, arm = _full()
        weight = stage.GetPrimAtPath(
            stage.GetPrimAtPath(cloth).GetParent().GetPath().AppendChild(
                "ClothPinArmWeight"))
        values = weight.GetAttribute("rigExec:values")
        weight.CreateAttribute("rigExec:weights", values.GetTypeName()).Set(
            values.Get())
        weight.RemoveProperty("rigExec:values")
        rig = rigexec.Rig(stage, RIG)
        with self.assertRaisesRegex(ValueError, "did you mean rigExec:values"):
            rig.compile()
        rig.compile(allow_unknown=True)
        report = rigexec.explain(stage, RIG, rig=rig)
        self.assertEqual(len(report["skipped"]), 1)
        self.assertIn("set aside, does not run", str(report))
        self.assertIn("did you mean rigExec:values", str(report))

    def test_no_false_alarm_on_the_examples(self):
        rigs = 0
        for folder in ("examples", "docs/examples", "tests/fixtures"):
            for path in sorted((_REPO / folder).glob("*.usda")):
                stage = Usd.Stage.Open(str(path))
                for prim in stage.Traverse():
                    if prim.GetTypeName() == "RigExecRoot":
                        rigs += 1
                        self.assertEqual(rigexec.report.misspelled(
                            stage, prim.GetPath()), [], str(path))
        self.assertGreater(rigs, 50)

    def test_explain_names_the_known_traps(self):
        stage, cloth, arm = _full()
        self.assertEqual(rigexec.explain(stage, RIG)["advice"], [])
        prim = stage.GetPrimAtPath(cloth)
        prim.GetAttribute("inputs:attract").Set(0.05)
        prim.GetAttribute("rigExec:tethers").Set(True)
        prim.GetAttribute("inputs:gravity").Set(Gf.Vec3f(0, -981, 0))
        prim.GetAttribute("inputs:enabled").Clear()
        prim.GetRelationship("rigExec:constraints").SetTargets([])
        prim.GetRelationship("rigExec:colliders").AddTarget("/M/Arm/Shape")
        advice = "\n".join(rigexec.explain(stage, RIG)["advice"])
        for part in ("inputs:attract 0.05", "real gravity", "start_cloth",
                     "contact is hard", "/M/Arm/Shape hangs under /M/Arm",
                     "rigExec:restShape"):
            self.assertIn(part, advice)

    def test_check_measures_a_good_and_a_loose_rig(self):
        stage, cloth, arm = _full()
        report = rigexec.check(stage, RIG, samples=3, solid="/M/Arm")
        data = report["cloth"][cloth]
        self.assertLess(data["pin_drift"], 1e-5)
        self.assertLess(abs(data["stretch"]["piece_total"]), 0.1)
        self.assertEqual(data["pieces"], 2)
        self.assertIn(RIG + "/Movers/Wrap", report["wrap"])
        loose = [0.0] * (6 * ROWS)
        stage.GetPrimAtPath(cloth).GetAttribute("rigExec:pinWeights").Set(loose)
        report = rigexec.check(stage, RIG, samples=2)
        self.assertGreater(report["cloth"][cloth]["start"]["worst"], 0.4)
        self.assertTrue(any("pinned at every end" in line
                            for line in report["look_at"]))

    def test_posed_points_of_a_carried_part(self):
        stage, _, _ = _full()
        rig = rigexec.Rig(stage, RIG)
        rig.compile()
        now = rigexec.posed_points(stage, rig.evaluate(12.0), "/M/Arm/Shape")
        rest = _rest(stage, "/M/Arm/Shape")
        angle = math.radians(40.0)
        at = rest - (1, 0, 1)
        np.testing.assert_allclose(now[:, 0] - 1, at[:, 0] * math.cos(angle) +
                                   at[:, 2] * math.sin(angle), atol=1e-4)


if __name__ == "__main__":
    unittest.main()
