"""The biped's left and right face controls mirror for equal values.

Headless test for the face layers of examples/biped/Biped_stack.usda: the
same step on a left and a right face control moves and turns the two as
mirror images, on every translate and rotate channel. The eyes' ty, tz and rx
do too; their tx, ry and rz are the same on both sides, so that equal values
turn both eyes the same way.

The poses are applied to the session layer, never saved.

Usage: test_biped_face_mirror.py [<generated schema resources dir>]
"""
import math
import os
import struct
import sys

import rigexec_test_env

rigexec_test_env.SetupPluginTest()
_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

from pxr import Gf, Usd  # noqa: E402

import rigexec  # noqa: E402

RIG = "/Biped/Rig"
HEAD = "/M_Head/"
STEPS = {"tx": 2.0, "ty": 2.0, "tz": 2.0, "rx": 20.0, "ry": 20.0, "rz": 20.0}
SAME = {("Eye", "tx"), ("Eye", "ry"), ("Eye", "rz")}
# Frames are single precision about 160 units up; a wrong side is off by
# twice the step, at least 0.14 units or 20 degrees.
MOVE_TOLERANCE = 2e-3
TURN_TOLERANCE = 0.05

_failures = []


def _Check(condition, message):
    if not condition:
        _failures.append(message)
        print("FAIL: %s" % message)


def _Frames(rig, paths):
    raw = rig.evaluate(1.0).control_matrices_bytes(paths)
    values = struct.unpack("<%dd" % (16 * len(paths)), raw)
    return [Gf.Matrix4d(*values[16 * i:16 * i + 16])
            for i in range(len(paths))]


def _Response(rig, stage, path, channel, rest):
    """How far the control moves, and its turn in world space."""
    attribute = stage.GetAttributeAtPath("%s.avars:%s" % (path, channel))
    attribute.Set((attribute.Get() or 0.0) + STEPS[channel])
    after = _Frames(rig, [path])[0]
    attribute.Clear()
    return (after.ExtractTranslation() - rest.ExtractTranslation(),
            rest.GetOrthonormalized().GetInverse()
            * after.GetOrthonormalized())


def _Degrees(a, b):
    """The angle between two turns."""
    trace = sum(a[i][j] * b[i][j] for i in range(3) for j in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0))))


def main():
    stage = Usd.Stage.Open(
        os.path.join(_ROOT, "examples", "biped", "Biped_stack.usda"))
    stage.SetEditTarget(stage.GetSessionLayer())
    controls = {prim.GetName(): str(prim.GetPath())
                for prim in stage.Traverse()
                if prim.GetTypeName() == "RigExecControl"
                and HEAD in str(prim.GetPath())}
    pairs = sorted((name[2:], controls[name], controls["R_" + name[2:]])
                   for name in controls
                   if name.startswith("L_") and "R_" + name[2:] in controls)
    _Check(len(pairs) >= 53, "only %d pairs of face controls" % len(pairs))
    rig = rigexec.Rig(stage, RIG)
    rig.compile()
    reflect = Gf.Matrix4d(1.0).SetScale(Gf.Vec3d(-1, 1, 1))
    for name, left, right in pairs:
        rests = _Frames(rig, [left, right])
        for channel in STEPS:
            move, turn = _Response(rig, stage, left, channel, rests[0])
            other, otherTurn = _Response(rig, stage, right, channel, rests[1])
            same = (name, channel) in SAME
            if not same:
                move = Gf.Vec3d(-move[0], move[1], move[2])
                turn = reflect * turn * reflect
            off, angle = (move - other).GetLength(), _Degrees(turn, otherTurn)
            _Check(off < MOVE_TOLERANCE and angle < TURN_TOLERANCE,
                   "%s %s %s on the right: off by %.3g units, %.3g deg" % (
                       name, channel,
                       "is not the same" if same else "does not mirror",
                       off, angle))
    if _failures:
        print("%d failure(s)" % len(_failures))
        return 1
    print("test_biped_face_mirror: %d pairs, all checks passed" % len(pairs))
    return 0


if __name__ == "__main__":
    sys.exit(main())
