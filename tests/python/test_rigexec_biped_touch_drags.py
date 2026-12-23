#!/usr/bin/env python
"""
Every pull on the biped's skin moves that skin the way it was pulled.

Biped_touch_drags.usda is a table of avars, axes and signs, and a wrong sign
in it is valid USD that makes an arm swing away from the hand holding it. So
each RigExecTouchDrag is pulled here on the real rig: a camera looks straight
at a face in the middle of the region, the drag is pulled by itself, the
values it gives are evaluated, and the face has to have moved along the
drag's own axis.

Both sides are pulled, since a mirrored control can have its own signs, and
the right has to drive the mirrored avars of the left.

Usage: test_rigexec_biped_touch_drags.py [schema resource dir]
"""
import os
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from test_rigexec_python import _setup_environment  # noqa: E402

_ROOT = pathlib.Path(__file__).resolve().parents[2]
_STACK = str(_ROOT / "examples" / "biped" / "Biped_stack.usda")
_RIG = "/Biped/Rig"
_SCOPE = _RIG + "/TouchPose"
_MESH = "/Biped/Geom/body_geo"

# How far the pointer goes, in the mesh's units.
_PULL = 1.0
# How much of that the skin has to follow. Weights blend at the edge of a
# joint, so this is a floor on the sign and the size, not the feel.
_FLOOR = 0.1
# Regions whose drags are for something beside them: the eyes are a mesh of
# their own that the lids follow, and the lower lid is painted under its edge.
_WATCH = {"M_LookRot_touch": ("L_UpLid3_touch", 0.01),
          "L_LoLid_touch": ("L_LoLid3_touch", _FLOOR),
          "R_LoLid_touch": ("R_LoLid3_touch", _FLOOR)}


def _Camera(point, normal):
    from pxr import Gf
    eye = point + normal * 40.0
    up = Gf.Vec3d(0, 1, 0)
    if abs(Gf.Dot(up, normal)) > 0.95:
        up = Gf.Vec3d(0, 0, 1)
    camera = Gf.Camera()
    camera.transform = Gf.Matrix4d(1).SetLookAt(eye, point, up).GetInverse()
    return camera.frustum


class _Skin(object):
    """The body's faces, at whatever pose the points are of."""

    def __init__(self, stage):
        from pxr import UsdGeom
        import numpy
        mesh = UsdGeom.Mesh(stage.GetPrimAtPath(_MESH))
        self.counts = numpy.array(mesh.GetFaceVertexCountsAttr().Get())
        self.indices = numpy.array(mesh.GetFaceVertexIndicesAttr().Get())
        self.starts = numpy.concatenate(([0], numpy.cumsum(self.counts)))
        self.points = None

    def Face(self, face):
        first = self.starts[face]
        return self.points[self.indices[first:first + self.counts[face]]]

    def Middle(self, faces):
        import numpy
        centers = numpy.array([self.Face(f).mean(0) for f in faces])
        return int(faces[int(numpy.argmin(
            ((centers - centers.mean(0)) ** 2).sum(1)))])


def _Mirrored(text):
    out = []
    for part in text.split("/"):
        if part.startswith("L_"):
            part = "R_" + part[2:]
        out.append(part.replace("_l_", "_r_"))
    return "/".join(out)


def main():
    _setup_environment()
    import numpy
    import rigexec
    from pxr import Gf, Sdf, Usd
    rigexec.load_schema_plugin(sys.argv[1] if len(sys.argv) > 1 else None)
    # After pxr: rigExecUsdview has a sitecustomize for usdview's own start.
    for name in ("rigExecUsdview", "touchPose"):
        sys.path.append(str(_ROOT / "plugin" / name))
    import gizmoFrames
    import touchDragModel as model

    stage = Usd.Stage.Open(_STACK)
    stage.SetEditTarget(Usd.EditTarget(stage.GetSessionLayer()))
    rig = rigexec.Rig(stage, _RIG)
    skin = _Skin(stage)
    matrix, scale = model.MeshFrame(stage, _MESH, Usd.TimeCode.Default())

    def _Evaluate():
        pose = rig.evaluate(0)
        assert pose.valid, [d for d in pose.diagnostics
                            if not d.startswith("warning:")]
        skin.points = numpy.array(pose.moved_property(_MESH + ".points"),
                                  dtype=float).reshape(-1, 3)

    def _At(face):
        return matrix.Transform(Gf.Vec3d(*[float(c) for c in
                                           skin.Face(face).mean(0)]))

    _Evaluate()
    rest = skin.points
    solver = gizmoFrames.SolverPosedCache().For(stage.GetPrimAtPath(_RIG))
    regions = [p for p in stage.GetPrimAtPath(_SCOPE).GetChildren()
               if p.GetTypeName() == "RigExecTouchRegion"]
    failures, count, frames = [], 0, {}
    # A name on the command line pulls only that region, and says how far
    # everything went.
    only = sys.argv[2:]
    for region in regions:
        name = region.GetName()
        faces = region.GetAttribute("rigExec:touch:faces").Get()
        if not faces or (only and name not in only and "all" not in only):
            continue
        drags = model.ReadDrags(region)
        if not drags:
            failures.append("%s has no drag" % name)
        for drag in drags:
            if drag.problem:
                failures.append("%s: %s" % (drag.path, drag.problem))
        if name.startswith("R_"):
            twin = stage.GetPrimAtPath("%s/L_%s" % (_SCOPE, name[2:]))
            if twin and ([[str(d.path) for d in drag.drives]
                          for drag in drags]
                         != [[_Mirrored(str(d.path)) for d in drag.drives]
                             for drag in model.ReadDrags(twin)]):
                failures.append("%s does not mirror its left side" % name)
        skin.points = rest
        watched, floor = _WATCH.get(name, (name, _FLOOR))
        face = skin.Middle(numpy.array(faces))
        seen = skin.Middle(numpy.array(stage.GetAttributeAtPath(
            "%s/%s.rigExec:touch:faces" % (_SCOPE, watched)).Get()))
        rested = _At(seen)
        point = _At(face)
        normal = model.FaceNormal(skin.Face(face), matrix)
        frustum = _Camera(point, normal)
        for drag in drags:
            if drag.problem or not drag.answers_drag:
                continue
            count += 1
            if drag.source not in frames:
                found = gizmoFrames.ComputeRigFrames(
                    stage, stage.GetPrimAtPath(drag.source),
                    Usd.TimeCode.Default(), solver)
                frames[drag.source] = found.posed * found.assetToWorld
            view = model.View(frustum, 1000, 1000)
            track = model.Track(drag, view, point, normal,
                                frames[drag.source], scale)
            start = {}
            for drive in drag.drives:
                value = stage.GetAttributeAtPath(drive.path).Get()
                start[drive.path] = float(value or 0.0)
            gesture = model.Gesture([track], start)
            size = Gf.Vec2d(*track.seen).GetLength()
            if size < 0.8 * view.Scale(point):
                # Seen at a slant a pull is eased. Look from the side.
                side = Gf.Cross(track.axis, Gf.Vec3d(0, 1, 0))
                if side.GetLength() < 0.2:
                    side = Gf.Cross(track.axis, Gf.Vec3d(1, 0, 0))
                view = model.View(_Camera(point, side.GetNormalized()),
                                  1000, 1000)
                track = model.Track(drag, view, point, normal,
                                    frames[drag.source], scale)
                gesture = model.Gesture([track], start)
            moves = []
            for way in (1.0, -1.0):
                pull = way * _PULL * scale
                values = gesture.Values(track.seen[0] * pull,
                                        track.seen[1] * pull)
                with Sdf.ChangeBlock():
                    for path, value in values.items():
                        stage.GetAttributeAtPath(path).Set(value)
                _Evaluate()
                moved = (_At(seen) - rested) * way
                moves.append(Gf.Dot(moved, track.axis) / scale)
                if only:
                    off = (moved - track.axis * Gf.Dot(moved, track.axis))
                    print("  %-28s %-8s %+d  along %+.2f  aside %.2f  %s"
                          % (name, drag.name, way, moves[-1],
                             off.GetLength() / scale,
                             ", ".join("%s %.2f" % (
                                 Sdf.Path(p).GetPrimPath().name + "."
                                 + Sdf.Path(p).name[6:], v)
                                       for p, v in values.items())))
            with Sdf.ChangeBlock():
                for path in values:
                    for spec in (stage.GetSessionLayer()
                                 .GetAttributeAtPath(path),):
                        if spec is not None:
                            spec.ClearDefaultValue()
            # One way may already be at the end of the avar's range.
            if max(moves) < floor * _PULL or min(moves) < -0.1 * floor:
                failures.append(
                    "%s: a pull of %.1f takes the skin %.3f one way and "
                    "%.3f the other" % (drag.path, _PULL, moves[0],
                                        moves[1]))
    assert not failures, "%d of %d drags:\n  %s" % (
        len(failures), count, "\n  ".join(failures))
    print("OK: %d drags of the biped take the skin with them" % count)


if __name__ == "__main__":
    main()
