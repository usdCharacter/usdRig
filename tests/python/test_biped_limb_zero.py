"""The biped's limb controls share one zero and mirror by their frames.

Headless test for examples/biped/Biped_limb_zero.usda:

  1. At the authored defaults the limb joints are at their rest, in FK and
     in an IK arm that matches it (no soft stretch, unit segment scales),
     and the IK and pole controls are at theirs.
  2. With every FK limb control at zero the arms lie along +X and -X and
     the legs along -Y; left and right FK controls share their defaults.
  3. With every IK and pole control at zero, and no auto clavicle or soft
     stretch, the IK control sits on the wrist or ankle of that same pose.
  4. Equal values on a left and a right FK, shoulder or hip control give
     mirror-image motion on every rotate and translate channel. Equal
     values on a left and a right IK or pole control give the same motion
     in rig space, measured from zero. Both hold with the rig's Main
     control moved and turned.

The poses are applied as interactive overrides, never authored.

Usage: test_biped_limb_zero.py [<generated schema resources dir>]
"""
import math
import os
import sys

import rigexec_test_env

rigexec_test_env.SetupPluginTest()
_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

from pxr import Gf, Usd  # noqa: E402

import rigexec_test_tol  # noqa: E402

_failures = []
_EXTENT = 384.8
_LENGTH = rigexec_test_tol.Length(1e-5, _EXTENT)
_AXES = rigexec_test_tol.ByReal(1e-9, rigexec_test_tol.Loose)
CHANNELS = ("rx", "ry", "rz", "tx", "ty", "tz")

RIG = "/Biped/Rig"
MAIN = RIG + "/Main"
AUX = MAIN + "/Shot/Aux"
C = AUX + "/Controls"
CHEST = C + "/M_Body/M_Torso/M_Chest/M_ChestTop"
HIPS = C + "/M_Body/M_HipSwivel/M_BodyGimbal"
SPINE = (AUX + "/Joints/hips_def/spine_0_def/spine_1_def/spine_2_def/"
         "spine_3_def/spine_4_def/spine_5_def/chest_def")


def _Check(condition, message):
    if not condition:
        _failures.append(message)
        print("FAIL: %s" % message)


class _Limb(object):
    def __init__(self, side, arm):
        s, j = side, side.lower()
        self.name = "%s_%s" % (s, "Arm" if arm else "Leg")
        self.switch = C + "/" + self.name
        if arm:
            self.girdle = "%s/%s_Shldr" % (CHEST, s)
            names = ["%s_UpArmSwing", "%s_UpArm", "%s_LoArm", "%s_Hand"]
            self.ik, self.pole = "%s/%s_ArmIK" % (C, s), "%s/%s_ArmPV" % (C, s)
            top = "%s/clavicle_%s_def/shoulder_%s_def" % (SPINE, j, j)
            self.joints = [top, top + "/elbow_%s_def" % j,
                           top + "/elbow_%s_def/wrist_%s_def" % (j, j)]
            self.along = Gf.Vec3d(1 if s == "L" else -1, 0, 0)
        else:
            self.girdle = "%s/%s_Hip" % (HIPS, s)
            names = ["%s_UpLegSwing", "%s_UpLeg", "%s_LoLeg", "%s_Foot"]
            self.ik, self.pole = "%s/%s_LegIK" % (C, s), "%s/%s_LegPV" % (C, s)
            top = "%s/Joints/hips_def/pelvis_%s_def/thigh_%s_def" % (AUX, j, j)
            self.joints = [top, top + "/knee_%s_def" % j,
                           top + "/knee_%s_def/ankle_%s_def" % (j, j)]
            self.along = Gf.Vec3d(0, -1, 0)
        self.fk = []
        parent = self.girdle
        for n in names:
            parent = "%s/%s" % (parent, n % s)
            self.fk.append(parent)


LIMBS = [_Limb(s, arm) for arm in (True, False) for s in ("L", "R")]
PAIRS = [(LIMBS[0], LIMBS[1]), (LIMBS[2], LIMBS[3])]


class _Session(object):
    def __init__(self):
        import _rigexec
        self.stage = Usd.Stage.Open(os.path.join(
            _ROOT, "examples", "biped", "Biped_stack.usda"))
        self.rig = _rigexec.Rig(self.stage, RIG)
        self.rig.compile()
        self.rig.publish_weight_fields = False

    def Pose(self, overrides):
        self.rig.set_interactive_overrides(
            [(path, "avars:" + name, float(value))
             for (path, name), value in overrides.items()])
        return self.rig.evaluate(1.0)

    def Default(self, path, name):
        value = self.stage.GetPrimAtPath(path).GetAttribute(
            "avars:" + name).Get()
        return float(value) if value is not None else 0.0

    def RestWorld(self, path):
        m = Gf.Matrix4d(1.0)
        prim = self.stage.GetPrimAtPath(path)
        while prim and not prim.IsPseudoRoot():
            if prim.GetTypeName() in ("RigExecControl", "RigExecJoint"):
                m = m * prim.GetAttribute("rest:space").Get()
            prim = prim.GetParent()
        return m


def _Joint(pose, path):
    return Gf.Matrix4d(*pose.joint_frame(path, True).to_matrix4())


def _Control(pose, path):
    return Gf.Matrix4d(*pose.control_frame(path).to_matrix4())


def _Apart(a, b):
    """Origin distance and axis distance, each over its tolerance: below 1
    is a match."""
    origin = (a.ExtractTranslation() - b.ExtractTranslation()).GetLength()
    axes = 0.0
    for axis in (Gf.Vec3d(1, 0, 0), Gf.Vec3d(0, 1, 0), Gf.Vec3d(0, 0, 1)):
        axes = max(axes, (a.TransformDir(axis) -
                          b.TransformDir(axis)).GetLength())
    return max(origin / _LENGTH, axes / _AXES)


def _Angle(a, b, direction):
    bone = (b.ExtractTranslation() - a.ExtractTranslation()).GetNormalized()
    return math.degrees(math.atan2(Gf.Cross(bone, direction).GetLength(),
                                   bone * direction))


def _Modes(fk):
    plain = {}
    for limb in LIMBS:
        plain[(limb.switch, "ikfk")] = 0.0 if fk else 1.0
        plain[(limb.switch, "softStretch")] = 0.0
        plain[(limb.switch, "stretchTop")] = 1.0
        plain[(limb.switch, "stretchBottom")] = 1.0
    return plain


def TestRestIsTheDefault(session):
    for fk in (True, False):
        pose = session.Pose(_Modes(fk))
        for limb in LIMBS:
            # A leg's IK is tuned to its soft stretch and does not sit
            # exactly on the FK leg at rest.
            if not fk and limb.name.endswith("Leg"):
                continue
            for j in limb.joints:
                apart = _Apart(_Joint(pose, j), session.RestWorld(j))
                _Check(apart < 1.0, "%s %s: %s is off its rest (%.3g)"
                       % (limb.name, "FK" if fk else "IK",
                          j.rsplit("/", 1)[1], apart))
    pose = session.Pose(_Modes(False))
    for limb in LIMBS:
        for c in (limb.ik, limb.pole):
            apart = _Apart(_Control(pose, c), session.RestWorld(c))
            _Check(apart < 1.0, "%s is off its rest (%.3g)"
                   % (c.rsplit("/", 1)[1], apart))


def TestZeroIsT(session):
    zero = _Modes(True)
    for limb in LIMBS:
        for c in limb.fk:
            for ch in ("rx", "ry", "rz"):
                zero[(c, ch)] = 0.0
    pose = session.Pose(zero)
    for limb in LIMBS:
        frames = [_Joint(pose, j) for j in limb.joints]
        for n in (0, 1):
            angle = _Angle(frames[n], frames[n + 1], limb.along)
            _Check(angle < math.degrees(_AXES),
                   "%s bone %d is %.3g deg off its zero direction"
                   % (limb.name, n, angle))
    for left, right in PAIRS:
        for cl, cr in zip(left.fk, right.fk):
            for ch in CHANNELS:
                l, r = session.Default(cl, ch), session.Default(cr, ch)
                _Check(abs(l - r) < 1e-9,
                       "%s and its right twin differ in %s (%g, %g)"
                       % (cl.rsplit("/", 1)[1], ch, l, r))
    bent = [limb.name for limb in LIMBS
            if max(abs(session.Default(c, ch)) for c in limb.fk
                   for ch in ("rx", "ry", "rz")) < 0.1]
    _Check(not bent, "the rest pose is authored as defaults: %r" % bent)


def TestIkZero(session):
    zero = _Modes(False)
    for limb in LIMBS:
        if limb.name.endswith("Arm"):
            zero[(limb.girdle, "autoClav")] = 0.0
        for c in (limb.ik, limb.pole):
            for ch in CHANNELS:
                zero[(c, ch)] = 0.0
    pose = session.Pose(zero)
    aux = _Control(pose, AUX)
    for limb in LIMBS:
        ik = _Control(pose, limb.ik)
        end = _Joint(pose, limb.joints[2])
        gap = (ik.ExtractTranslation() - end.ExtractTranslation()).GetLength()
        _Check(gap < _LENGTH, "%s: the limb does not reach its IK control "
               "at zero (%.3g)" % (limb.name, gap))
        apart = _Apart(Gf.Matrix4d(1.0).SetRotate(ik.ExtractRotationMatrix()),
                       Gf.Matrix4d(1.0).SetRotate(aux.ExtractRotationMatrix()))
        _Check(apart < 1.0, "%s is not rig-space aligned at zero (%.3g)"
               % (limb.ik.rsplit("/", 1)[1], apart))
        top = _Joint(pose, limb.joints[0])
        # A straight two-bone solve turns roundoff in the reach into a
        # visible bend, so the direction is held to a loose angle.
        angle = _Angle(top, end, limb.along)
        _Check(angle < 0.5, "%s is %.3g deg off its zero direction in IK"
               % (limb.name, angle))


def _Responses(session, base, left, right, channel, space):
    """World-space change of each control's frame, in the rig space
    `space`, for one step of `channel` on the left and on the right."""
    step = 20.0 if channel[0] == "r" else 2.0
    inverse = space.GetInverse()
    rest = session.Pose(base)
    out = []
    for path in (left, right):
        pose = dict(base)
        pose[(path, channel)] = base.get(
            (path, channel), session.Default(path, channel)) + step
        before = _Control(rest, path) * inverse
        after = _Control(session.Pose(pose), path) * inverse
        turn = before.GetInverse() * after
        turn.SetTranslateOnly(after.ExtractTranslation() -
                              before.ExtractTranslation())
        out.append(turn)
    return out


def TestMirrorAndRigSpace(session):
    reflect = Gf.Matrix4d(1.0).SetScale(Gf.Vec3d(-1, 1, 1))
    moved = {(MAIN, "tx"): 12.0, (MAIN, "ty"): -3.0, (MAIN, "ry"): 35.0,
             (MAIN, "rz"): 10.0}
    for label, extra in (("", {}), (" with Main moved", moved)):
        for fk in (True, False):
            base = _Modes(fk)
            base.update(extra)
            space = _Control(session.Pose(base), AUX)
            for left, right in PAIRS:
                if fk:
                    mirrored = [(left.girdle, right.girdle)] + \
                        list(zip(left.fk, right.fk))
                    same = []
                else:
                    mirrored = []
                    same = [(left.ik, right.ik), (left.pole, right.pole)]
                for pairs, mirror in ((mirrored, True), (same, False)):
                    for cl, cr in pairs:
                        start = dict(base)
                        if not mirror:
                            # From zero, where both frames are the rig's:
                            # the rest poses of the two sides are mirror
                            # images, and a turn composes onto them.
                            start.update({(c, ch): 0.0 for c in (cl, cr)
                                          for ch in CHANNELS})
                        for ch in CHANNELS:
                            l, r = _Responses(session, start, cl, cr, ch,
                                              space)
                            want = reflect * l * reflect if mirror else l
                            apart = _Apart(want, r)
                            _Check(apart < 1.0, "%s %s %s on the right%s "
                                   "(%.3g)" % (
                                       cl.rsplit("/", 1)[1], ch,
                                       "does not mirror" if mirror else
                                       "is not the same rig-space motion",
                                       label, apart))


def main():
    session = _Session()
    TestRestIsTheDefault(session)
    TestZeroIsT(session)
    TestIkZero(session)
    TestMirrorAndRigSpace(session)
    if _failures:
        print("%d failure(s)" % len(_failures))
        return 1
    print("test_biped_limb_zero: all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
