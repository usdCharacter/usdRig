"""A limb's controls take a shared zero pose and keep their rest pose.

Headless test for rigexec.set_limb_zero_pose and
rigexec.mirror_control_frames on two arms built in different poses and
proportions (an A pose and a T pose), each an FK chain driving three
joints, an IK control with its effector, and a pole control:

  1. At the authored defaults every joint and control is where it was
     before: the rest pose is the default.
  2. With every FK control at zero the bones lie along the zero
     orientation; the same avar values pose both arms the same way.
  3. An arm built in the zero pose gets all-zero defaults, and authoring
     twice authors the same values.
  4. At zero the IK control sits at the end FK control's zero position in
     its parent's orientation and its effector takes the limb's
     orientation; the pole control keeps its place beside the chain.
  5. A right arm made the behaviour mirror of the left keeps its rest
     pose, and equal values on both sides give mirror-image joints on
     every rotate and translate channel.
  6. A malformed limb raises ValueError and authors nothing.

Usage: test_limb_zero_pose.py [<generated schema resources dir>]
"""
import math
import sys

import rigexec_test_env

rigexec_test_env.SetupPluginTest()

from pxr import Gf, Sdf, Usd  # noqa: E402

import rigexec  # noqa: E402
import rigexec_test_tol  # noqa: E402

_failures = []
_EXTENT = 200.0
_LENGTH = rigexec_test_tol.Length(1e-9, _EXTENT)
_AXES = rigexec_test_tol.ByReal(1e-9, rigexec_test_tol.Compose)
_AUTHORED = 1e-9
CHANNELS = ("rx", "ry", "rz", "tx", "ty", "tz")


def _Check(condition, message):
    if not condition:
        _failures.append(message)
        print("FAIL: %s" % message)


def _Rotate(axis, degrees):
    return Gf.Matrix4d(Gf.Rotation(Gf.Vec3d(*axis), degrees), Gf.Vec3d(0))


def _Euler(rx, ry, rz):
    return (_Rotate((1, 0, 0), rx) * _Rotate((0, 1, 0), ry) *
            _Rotate((0, 0, 1), rz))


def _Translate(x, y, z):
    return Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(x, y, z))


def _Define(stage, path, kind, rest):
    prim = stage.DefinePrim(path, kind)
    prim.CreateAttribute("rest:space", Sdf.ValueTypeNames.Matrix4d).Set(rest)
    return prim


class _Arm(object):
    """An arm under /Rig/<name>: shoulder at `origin`, the upper bone turned
    by `aim` (Euler XYZ), an elbow bend and a wrist turn. `mirrored` builds
    it reflected across YZ."""

    def __init__(self, stage, name, origin, aim, lengths, bend, wrist,
                 mirrored=False):
        self.stage = stage
        root = "/Rig/%s" % name
        reflect = Gf.Matrix4d(1.0).SetScale(Gf.Vec3d(-1, 1, 1))
        shoulder = _Euler(*aim) * _Translate(*origin)
        elbow = _Euler(0, 0, bend) * _Translate(lengths[0], 0, 0) * shoulder
        hand = _Euler(*wrist) * _Translate(lengths[1], 0, 0) * elbow
        worlds = [shoulder, shoulder, elbow, hand]
        if mirrored:
            # The reflected frame with Z negated: a rotation, but not the
            # behaviour mirror, which negates Y as well.
            flip = Gf.Matrix4d(1.0).SetScale(Gf.Vec3d(1, 1, -1))
            worlds = [flip * reflect * w * reflect for w in worlds]
        names = ["Swing", "Up", "Lo", "Hand"]
        self.fk = []
        parent = root
        parentWorld = Gf.Matrix4d(1.0)
        stage.DefinePrim(root, "Scope")
        for n, world in zip(names, worlds):
            path = "%s/%s" % (parent, n)
            _Define(stage, path, "RigExecControl",
                    world * parentWorld.GetInverse())
            self.fk.append(path)
            parent, parentWorld = path, world
        self.joints = []
        parent = root
        parentWorld = Gf.Matrix4d(1.0)
        for n, world in zip(["shoulder", "elbow", "wrist"], worlds[1:]):
            path = "%s/%s" % (parent, n)
            _Define(stage, path, "RigExecJoint",
                    world * parentWorld.GetInverse())
            self.joints.append(path)
            parent, parentWorld = path, world
        chain = stage.DefinePrim(root + "/fk", "RigExecFkChain")
        chain.CreateRelationship("rigExec:controls").SetTargets(self.fk[1:])
        chain.CreateRelationship("rigExec:joints").SetTargets(self.joints)
        chain.CreateAttribute("rigExec:controlSpace",
                              Sdf.ValueTypeNames.Token, False,
                              Sdf.VariabilityUniform).Set("parentRelative")
        self.chain = root + "/fk"
        wristOrigin = worlds[3].ExtractTranslation()
        self.ik = root + "/Ik"
        _Define(stage, self.ik, "RigExecControl", _Translate(*wristOrigin))
        self.effector = self.ik + "/effector"
        _Define(stage, self.effector, "RigExecJoint",
                Gf.Matrix4d(1.0).SetRotate(worlds[3].ExtractRotationMatrix()))
        self.pole = root + "/Pole"
        elbowOrigin = worlds[2].ExtractTranslation()
        _Define(stage, self.pole, "RigExecControl",
                _Translate(elbowOrigin[0], elbowOrigin[1],
                           elbowOrigin[2] - 30.0))
        self.rests = {p: _RestWorld(stage, p) for p in self.Providers()}

    def Providers(self):
        return self.fk + self.joints + [self.ik, self.effector, self.pole]

    def Limb(self, orientation):
        return dict(fk_controls=self.fk, orientation=orientation,
                    ik_control=self.ik, ik_effector=self.effector,
                    pole_control=self.pole)


def _RestWorld(stage, path):
    m = Gf.Matrix4d(1.0)
    prim = stage.GetPrimAtPath(path)
    while prim and not prim.IsPseudoRoot():
        if prim.GetTypeName() in ("RigExecControl", "RigExecJoint"):
            m = m * prim.GetAttribute("rest:space").Get()
        prim = prim.GetParent()
    return m


def _FrameError(a, b):
    """Origin distance over its tolerance or axis distance over its own,
    whichever is worse: below 1 is a match."""
    origin = (a.ExtractTranslation() - b.ExtractTranslation()).GetLength()
    axes = 0.0
    for axis in (Gf.Vec3d(1, 0, 0), Gf.Vec3d(0, 1, 0), Gf.Vec3d(0, 0, 1)):
        axes = max(axes, (a.TransformDir(axis) -
                          b.TransformDir(axis)).GetLength())
    return max(origin / _LENGTH, axes / _AXES)


def _Matrix(rows):
    return Gf.Matrix4d(*[v for row in rows for v in row])


class _Rig(object):
    def __init__(self, stage):
        import _rigexec
        self.rig = _rigexec.Rig(stage, "/Rig")
        self.rig.compile()

    def Pose(self, overrides=None):
        self.rig.set_interactive_overrides(
            [(path, "avars:" + name, float(value))
             for (path, name), value in (overrides or {}).items()])
        return self.rig.evaluate(1.0)

    def Joint(self, pose, path):
        return Gf.Matrix4d(*pose.joint_frame(path, True).to_matrix4())

    def Control(self, pose, path):
        return Gf.Matrix4d(*pose.control_frame(path).to_matrix4())


def _NewStage():
    stage = Usd.Stage.CreateInMemory()
    stage.DefinePrim("/Rig", "RigExecRoot")
    return stage


def _Zeros(arm, controls=None):
    return {(c, ch): 0.0 for c in (controls or arm.fk + [arm.ik, arm.pole])
            for ch in CHANNELS}


def _BoneAngle(a, b, direction):
    bone = (b.ExtractTranslation() - a.ExtractTranslation()).GetNormalized()
    return math.degrees(math.atan2(Gf.Cross(bone, direction).GetLength(),
                                   bone * direction))


T_ARM = (-90.0, 0.0, 0.0)


def TestZeroAndDefaults():
    stage = _NewStage()
    a = _Arm(stage, "A", (18, 140, -3), (4, 12, -47), (25, 23), -6,
             (8, -10, 3))
    t = _Arm(stage, "T", (30, 150, 2), T_ARM, (31, 28), 0, (0, 0, 0))
    before = _Rig(stage)
    rest = before.Pose()
    for arm in (a, t):
        for j in arm.joints:
            _Check(_FrameError(before.Joint(rest, j), arm.rests[j]) < 1.0,
                   "%s starts at its rest" % j)
    authored = {arm: rigexec.set_limb_zero_pose(stage, **arm.Limb(T_ARM))
                for arm in (a, t)}
    again = rigexec.set_limb_zero_pose(stage, **a.Limb(T_ARM))
    _Check(all(abs(again["defaults"][k] - v) < _AUTHORED
               for k, v in authored[a]["defaults"].items()),
           "authoring twice authors the same defaults")
    _Check(all(abs(v) < _AUTHORED for v in authored[t]["defaults"].values()),
           "an arm built in the zero pose gets zero defaults: %r"
           % {k: v for k, v in authored[t]["defaults"].items() if v})
    _Check(any(abs(v) > 1.0 for v in authored[a]["defaults"].values()),
           "the A-pose arm's rest pose is its defaults")
    _Check(not authored[t]["ik_rest_reoriented"]
           and authored[a]["ik_rest_reoriented"],
           "only an IK control whose effector is off the zero orientation "
           "is turned")
    for arm in (a, t):
        for p in arm.Providers():
            if p == arm.ik:
                moved = (_RestWorld(stage, p).ExtractTranslation() -
                         arm.rests[p].ExtractTranslation()).GetLength() \
                    / _LENGTH
            else:
                moved = _FrameError(_RestWorld(stage, p), arm.rests[p])
            _Check(moved < 1e-6, "%s keeps its rest (%.3g)" % (p, moved))

    rig = _Rig(stage)
    pose = rig.Pose()
    for arm in (a, t):
        for j in arm.joints:
            error = _FrameError(rig.Joint(pose, j), arm.rests[j])
            _Check(error < 1.0,
                   "%s is at rest at the defaults (%.3g)" % (j, error))
        for c in arm.fk + [arm.pole]:
            error = _FrameError(rig.Control(pose, c), arm.rests[c])
            _Check(error < 1.0,
                   "%s is at rest at the defaults (%.3g)" % (c, error))
        error = _FrameError(rig.Control(pose, arm.ik),
                            _RestWorld(stage, arm.ik))
        _Check(error < 1.0,
               "%s is at rest at the defaults (%.3g)" % (arm.ik, error))

    zeros = dict(_Zeros(a))
    zeros.update(_Zeros(t))
    pose = rig.Pose(zeros)
    along = Gf.Vec3d(1, 0, 0)
    for arm in (a, t):
        frames = [rig.Joint(pose, j) for j in arm.joints]
        for n in (0, 1):
            angle = _BoneAngle(frames[n], frames[n + 1], along)
            _Check(angle < math.degrees(_AXES),
                   "%s bone %d lies along +X at zero (%.3g deg)"
                   % (arm.joints[0], n, angle))
        chain = _Euler(*T_ARM)
        for n, c in enumerate(arm.fk):
            shown = rig.Control(pose, c)
            _Check(_FrameError(shown, _Matrix(authored[arm]["zero_frames"][n]))
                   < 1.0, "%s is drawn on its zero frame" % c)
            turned = Gf.Matrix4d(1.0).SetRotate(
                shown.ExtractRotationMatrix())
            _Check(_FrameError(turned, chain) < 1.0,
                   "%s has the zero orientation" % c)
        ik = rig.Control(pose, arm.ik)
        end = rig.Control(pose, arm.fk[-1])
        _Check((ik.ExtractTranslation() -
                end.ExtractTranslation()).GetLength() < _LENGTH,
               "%s sits on the end control at zero" % arm.ik)
        _Check(_FrameError(Gf.Matrix4d(1.0).SetRotate(
            ik.ExtractRotationMatrix()), Gf.Matrix4d(1.0)) < 1.0,
            "%s has its parent's orientation at zero" % arm.ik)
        effector = (_RestWorld(stage, arm.effector) *
                    _RestWorld(stage, arm.ik).GetInverse() * ik)
        _Check(_FrameError(Gf.Matrix4d(1.0).SetRotate(
            effector.ExtractRotationMatrix()), chain) < 1.0,
            "%s has the limb's orientation at zero" % arm.effector)
        pole = rig.Control(pose, arm.pole)
        lower = rig.Control(pose, arm.fk[2])
        was = arm.rests[arm.pole] * arm.rests[arm.fk[2]].GetInverse()
        now = pole * lower.GetInverse()
        _Check((was.ExtractTranslation() -
                now.ExtractTranslation()).GetLength() < _LENGTH,
               "%s keeps its place beside the chain" % arm.pole)

    values = {"rx": 12.0, "ry": -31.0, "rz": 22.0}
    same = {}
    for arm in (a, t):
        for ch, v in values.items():
            same[(arm.fk[0], ch)] = v
            same[(arm.fk[1], ch)] = 0.0
            same[(arm.fk[2], ch)] = -40.0 if ch == "rz" else 0.0
            same[(arm.fk[3], ch)] = v * 0.5
    pose = rig.Pose(same)
    for ja, jt in zip(a.joints, t.joints):
        ma, mt = rig.Joint(pose, ja), rig.Joint(pose, jt)
        ma.SetTranslateOnly(Gf.Vec3d(0))
        mt.SetTranslateOnly(Gf.Vec3d(0))
        _Check(_FrameError(ma, mt) < 1.0,
               "equal values orient %s and %s alike (%.3g)"
               % (ja, jt, _FrameError(ma, mt)))


def TestMirror():
    stage = _NewStage()
    shape = dict(origin=(18, 140, -3), aim=(4, 12, -47), lengths=(25, 23),
                 bend=-6, wrist=(8, -10, 3))
    left = _Arm(stage, "L", **shape)
    right = _Arm(stage, "R", mirrored=True, **shape)
    mirrored = rigexec.mirror_control_frames(
        stage, list(zip(left.fk, right.fk)))
    _Check(mirrored["reoriented"] == right.fk,
           "every right FK control is turned: %r" % mirrored["reoriented"])
    _Check(mirrored["retargeted_chains"] == [right.chain],
           "the right chain reads the offset joints")
    targets = [str(t) for t in stage.GetPrimAtPath(right.chain)
               .GetRelationship("rigExec:controls").GetTargets()]
    _Check(targets == [c + "/" + c.rsplit("/", 1)[1] + "_offset"
                       for c in right.fk[1:]],
           "the chain's controls are the offset joints: %r" % targets)
    for c in right.fk:
        offset = c + "/" + c.rsplit("/", 1)[1] + "_offset"
        _Check(_FrameError(_RestWorld(stage, offset), right.rests[c]) < 1e-6,
               "%s holds the previous frame" % offset)
    again = rigexec.mirror_control_frames(stage, list(zip(left.fk, right.fk)))
    _Check(not again["reoriented"], "mirroring twice turns nothing more")

    reversed_stage = _NewStage()
    _Arm(reversed_stage, "L", **shape)
    _Arm(reversed_stage, "R", mirrored=True, **shape)
    leaf_first = rigexec.mirror_control_frames(
        reversed_stage, list(zip(left.fk, right.fk))[::-1])
    _Check(leaf_first["reoriented"] == right.fk,
           "a leaf-first list turns the controls ancestors first: %r"
           % leaf_first["reoriented"])
    for c in right.fk + [c + "/" + c.rsplit("/", 1)[1] + "_offset"
                         for c in right.fk]:
        _Check(_FrameError(_RestWorld(reversed_stage, c),
                           _RestWorld(stage, c)) < 1e-9,
               "%s rests where an ancestor-first list puts it" % c)

    left_zero = rigexec.set_limb_zero_pose(stage, **left.Limb(T_ARM))
    right_zero = rigexec.set_limb_zero_pose(
        stage, **right.Limb((90.0, 0.0, 0.0)))
    for (lk, lv), (rk, rv) in zip(sorted(left_zero["defaults"].items()),
                                  sorted(right_zero["defaults"].items())):
        if "/Ik." in lk or "/Pole." in lk:
            continue
        _Check(abs(lv - rv) < 1e-9, "%s and %s share a default (%g, %g)"
               % (lk, rk, lv, rv))

    rig = _Rig(stage)
    rest = rig.Pose()
    for j in right.joints + left.joints:
        rests = right.rests if j in right.rests else left.rests
        error = _FrameError(rig.Joint(rest, j), rests[j])
        _Check(error < 1.0, "%s is at rest at the defaults (%.3g)"
               % (j, error))
    reflect = Gf.Matrix4d(1.0).SetScale(Gf.Vec3d(-1, 1, 1))

    def responses(pose, base):
        out = []
        for jl, jr in zip(left.joints, right.joints):
            l0, r0 = rig.Joint(base, jl), rig.Joint(base, jr)
            out.append((l0.GetInverse() * rig.Joint(pose, jl),
                        r0.GetInverse() * rig.Joint(pose, jr)))
        return out

    defaults = {}
    for report in (left_zero, right_zero):
        for path, value in report["defaults"].items():
            prim, name = path.rsplit(".avars:", 1)
            defaults[(prim, name)] = value
    for cl, cr in zip(left.fk, right.fk):
        for ch in CHANNELS:
            step = 20.0 if ch[0] == "r" else 2.0
            pose = dict(defaults)
            pose[(cl, ch)] = defaults.get((cl, ch), 0.0) + step
            pose[(cr, ch)] = defaults.get((cr, ch), 0.0) + step
            worst = 0.0
            for dl, dr in responses(rig.Pose(pose), rest):
                worst = max(worst, _FrameError(reflect * dl * reflect, dr))
            _Check(worst < 1.0,
                   "%s %s mirrors on the right (%.3g)"
                   % (cl.rsplit("/", 1)[1], ch, worst))


def TestUnlistedBetween():
    """An unlisted control between two mirrored ones keeps its rest, and the
    lower one still lands on its mirror frame."""
    stage = _NewStage()
    reflect = Gf.Matrix4d(1.0).SetScale(Gf.Vec3d(-1, 1, 1))
    flip = Gf.Matrix4d(1.0).SetScale(Gf.Vec3d(1, 1, -1))
    worlds = [_Euler(10, 25, -40) * _Translate(18, 140, -3),
              _Euler(-15, 5, 30) * _Translate(30, 130, 2),
              _Euler(20, -35, 10) * _Translate(42, 118, 6)]
    paths = {}
    for side, mirrored in (("L", False), ("R", True)):
        stage.DefinePrim("/Rig/" + side, "Scope")
        parent, parentWorld = "/Rig/" + side, Gf.Matrix4d(1.0)
        for name, world in zip(("A", "X", "B"), worlds):
            if mirrored:
                world = flip * reflect * world * reflect
            path = "%s/%s" % (parent, name)
            _Define(stage, path, "RigExecControl",
                    world * parentWorld.GetInverse())
            paths[side + name] = path
            parent, parentWorld = path, world
    kept = _RestWorld(stage, paths["RX"])
    rigexec.mirror_control_frames(
        stage, [(paths["LA"], paths["RA"]), (paths["LB"], paths["RB"])])
    _Check(_FrameError(_RestWorld(stage, paths["RX"]), kept) < 1e-6,
           "the unlisted control keeps its rest")
    behaviour = Gf.Matrix4d(1.0).SetScale(Gf.Vec3d(1, -1, -1))
    for name in ("A", "B"):
        left = _RestWorld(stage, paths["L" + name])
        expected = Gf.Matrix4d(1.0).SetRotate(
            (left * behaviour).ExtractRotationMatrix())
        expected.SetTranslateOnly(
            (flip * reflect * worlds["AXB".index(name)] * reflect)
            .ExtractTranslation())
        error = _FrameError(_RestWorld(stage, paths["R" + name]), expected)
        _Check(error < 1e-6, "R/%s rests on its mirror frame (%.3g)"
               % (name, error))


def TestErrors():
    stage = _NewStage()
    arm = _Arm(stage, "A", (18, 140, -3), (4, 12, -47), (25, 23), -6,
               (8, -10, 3))
    before = stage.GetRootLayer().ExportToString()
    limb = arm.Limb(T_ARM)
    for label, change in (
            ("one FK control", dict(fk_controls=arm.fk[:1])),
            ("a control out of order", dict(fk_controls=arm.fk[::-1])),
            ("an effector without its control", dict(ik_control=None)),
            ("a missing pole", dict(pole_control="/Rig/A/Nothing")),
            ("an effector outside the IK control",
             dict(ik_effector=arm.pole))):
        bad = dict(limb)
        bad.update(change)
        try:
            rigexec.set_limb_zero_pose(stage, **bad)
            _Check(False, "%s raises ValueError" % label)
        except ValueError:
            pass
    try:
        rigexec.mirror_control_frames(stage, [(arm.fk[0], "/Rig/A/Nothing")])
        _Check(False, "a missing mirror control raises ValueError")
    except ValueError:
        pass
    try:
        rigexec.mirror_control_frames(
            stage, [(arm.fk[0], arm.fk[1]), (arm.fk[2], arm.fk[1])])
        _Check(False, "a control mirrored twice raises ValueError")
    except ValueError:
        pass
    _Check(stage.GetRootLayer().ExportToString() == before,
           "a refused call authors nothing")


def main():
    TestZeroAndDefaults()
    TestMirror()
    TestUnlistedBetween()
    TestErrors()
    if _failures:
        print("%d failure(s)" % len(_failures))
        return 1
    print("test_limb_zero_pose: all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
