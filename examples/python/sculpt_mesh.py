#!/usr/bin/env python3
"""Sculpt a mesh and paint its weights with rigexec.sculpt.

Takes a mesh, or makes a ball, and plays strokes on it as a pointer would
make them: a pull drawn out on both sides, a ridge, a smoothed patch, a
painted weight field, and a painted joint of a two-joint skin. The result is
a layer of plain points and primvars that opens in usdview:

  * points, moved by the strokes,
  * primvars:painted, the field, shown as displayColor,
  * primvars:skel:jointIndices and primvars:skel:jointWeights.

Usage:
    python sculpt_mesh.py [output.usda] [--mesh input.usd [/Prim/Path]]

The output defaults to <this directory>/out/sculpt_mesh.usda. With --mesh it
sublayers the input and holds only what changed. No environment setup is
required; the bootstrap below mirrors tests/python/test_rigexec_python.py.
"""

import argparse
import math
import os
import pathlib
import sys

# Keep os.add_dll_directory handles alive for the lifetime of the process:
# on Windows, CPython drops a DLL search directory when its handle is
# garbage-collected.
_DLL_DIR_HANDLES = []


def _bootstrap():
    """Make this script runnable with a bare python.exe (no env setup)."""
    here = pathlib.Path(__file__).resolve()
    repo_root = here.parents[2]            # .../usdRig/usdRig
    usd_install = pathlib.Path(
        os.environ.get("RIGEXEC_USD_INSTALL")
        or (repo_root.parent / "usd-install"))
    build_dir = pathlib.Path(
        os.environ.get("RIGEXEC_BUILD_DIR") or (repo_root / "build"))

    # pxr must resolve from the USD install, never a global copy. The layout
    # differs by platform: Windows installs to <usd>/Lib/site-packages, while
    # POSIX installs under <usd>/lib/python*/site-packages.
    site_candidates = [usd_install / "Lib" / "site-packages"]
    site_candidates.extend(sorted(usd_install.glob("lib/python*/site-packages")))

    # _rigexec plus the copied rigexec package live in <build>/python for
    # single-config generators and under a per-configuration subdirectory for
    # multi-config ones (Visual Studio).
    py_dir = build_dir / "python"
    python_candidates = []
    if py_dir.is_dir():
        python_candidates.append(py_dir)
        for sub in sorted(py_dir.iterdir()):
            if sub.is_dir() and any(sub.glob("_rigexec*")):
                python_candidates.append(sub)

    for d in tuple(python_candidates) + tuple(site_candidates):
        p = str(d)
        if d.is_dir() and p not in sys.path:
            sys.path.insert(0, p)

    pluginpath = usd_install / "lib" / "usd"
    if pluginpath.is_dir():
        os.environ["PXR_PLUGINPATH_NAME"] = str(pluginpath)

    # Python 3.8+ (Windows) does not search PATH for extension-module deps;
    # register the native directories explicitly and retain the handles.
    if hasattr(os, "add_dll_directory"):
        dll_dirs = [build_dir, usd_install / "bin", usd_install / "lib"]
        # Multi-config generators (Visual Studio) place the native libs in a
        # per-configuration subdirectory of the build root.
        if build_dir.is_dir():
            for sub in sorted(build_dir.iterdir()):
                if sub.is_dir() and (sub / "rigExec.dll").is_file():
                    dll_dirs.append(sub)
        for d in dll_dirs:
            try:
                if d.is_dir():
                    _DLL_DIR_HANDLES.append(os.add_dll_directory(str(d)))
            except OSError:
                pass


_bootstrap()

import numpy as np                              # noqa: E402
from pxr import Sdf, Usd, UsdGeom, Vt           # noqa: E402
from rigexec import sculpt                      # noqa: E402


def make_ball(stage, path, rows=60, columns=96):
    """A unit ball of quads, closed by a fan at each pole."""
    points = [(0, -1, 0)]
    for j in range(1, rows):
        up = math.pi * j / rows
        for i in range(columns):
            turn = 2 * math.pi * i / columns
            points.append((math.sin(up) * math.cos(turn), -math.cos(up),
                           math.sin(up) * math.sin(turn)))
    points.append((0, 1, 0))
    top = len(points) - 1
    counts, indices = [], []

    def at(j, i):
        return 1 + (j - 1) * columns + i % columns

    for i in range(columns):
        counts += [3, 3]
        indices += [0, at(1, i), at(1, i + 1)]
        indices += [top, at(rows - 1, i + 1), at(rows - 1, i)]
        for j in range(1, rows - 1):
            counts.append(4)
            indices += [at(j, i), at(j + 1, i), at(j + 1, i + 1), at(j, i + 1)]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    return mesh


def open_mesh(args):
    """The stage to write, and its mesh."""
    layer = Sdf.Layer.CreateNew(str(args.output))
    stage = Usd.Stage.Open(layer)
    if not args.mesh:
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
        UsdGeom.SetStageMetersPerUnit(stage, 1)
        stage.SetDefaultPrim(stage.DefinePrim("/Model", "SkelRoot"))
        mesh = make_ball(stage, "/Model/Ball")
        return stage, mesh
    source = pathlib.Path(args.mesh[0]).resolve()
    layer.subLayerPaths.append(source.as_posix())
    if len(args.mesh) > 1:
        return stage, UsdGeom.Mesh.Get(stage, args.mesh[1])
    found = [p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]
    if not found:
        raise SystemExit(f"{source} holds no mesh")
    return stage, UsdGeom.Mesh(found[0])


def path_over(surface, eye, targets, count=24):
    """Samples where rays from the eye through the targets meet the mesh, as
    a host makes them from pointer events."""
    samples = []
    for step in range(count):
        t = step / (count - 1) * (len(targets) - 1)
        k = min(int(t), len(targets) - 2)
        aim = targets[k] + (targets[k + 1] - targets[k]) * (t - k)
        hit = surface.raycast(eye, aim - eye)
        if hit:
            samples.append(sculpt.Sample(
                hit["position"], normal=hit["normal"], view=aim - eye,
                pressure=math.sin(math.pi * (step + 1) / (count + 1)),
                time=step / 60))
    return samples


def tell(name, report):
    print(f"{name}: {report['dabs']} dabs, {report['changed']} points "
          f"changed, {report['seconds'] * 1e3:.1f} ms")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument(
        "output", nargs="?", type=pathlib.Path,
        default=pathlib.Path(__file__).resolve().parent / "out"
        / "sculpt_mesh.usda")
    parser.add_argument("--mesh", nargs="+", metavar=("FILE", "PRIM"))
    args = parser.parse_args()
    args.output = args.output.resolve()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.unlink(missing_ok=True)

    stage, mesh = open_mesh(args)
    if not mesh:
        raise SystemExit("there is no such mesh")
    rest = np.array(mesh.GetPointsAttr().Get(), np.float32)
    topology = sculpt.Topology(
        len(rest), mesh.GetFaceVertexCountsAttr().Get(),
        mesh.GetFaceVertexIndicesAttr().Get(),
        left_handed=mesh.GetOrientationAttr().Get() == "leftHanded")
    surface = sculpt.Surface(topology, rest, threads=4)
    mirror = sculpt.MirrorMap(rest)

    # Everything is placed by the mesh's own size, seen from its +z side.
    low, high = rest.min(axis=0), rest.max(axis=0)
    middle, size = (low + high) / 2, float(np.linalg.norm(high - low)) / 2
    eye = middle + np.array([0, 0, 4 * size])

    def place(x, y):
        return middle + np.array([x, y, 0]) * (high - low) / 2

    # Points: later samples of a brush that drags carry the pointer itself.
    stroke = sculpt.PointStroke()
    grip = path_over(surface, eye, [place(0.45, 0.4)] * 2, count=2)
    if grip:
        start = np.array(grip[0].position)
        stroke.begin(surface, sculpt.PointBrush("snakeHook", 0.3 * size),
                     mirror=mirror)
        stroke.dab(grip[0])
        for step in range(1, 13):
            pulled = start + np.array([0.02, 0.05, 0.01]) * size * step
            stroke.dab(sculpt.Sample(pulled, time=step / 60))
        stroke.end()
        tell("snake hook, both sides", stroke.report)
    for name, brush, line in (
            ("crease ridge",
             sculpt.PointBrush("crease", 0.2 * size, invert=True,
                               pressure_to_strength=1.0),
             [place(-0.5, -0.2), place(0, -0.4), place(0.5, -0.2)]),
            ("smooth", sculpt.PointBrush("smooth", 0.3 * size),
             [place(0, -0.5), place(0, -0.3)])):
        stroke.begin(surface, brush)
        stroke.dab(path_over(surface, eye, line))
        stroke.end()
        tell(name, stroke.report)
    mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(surface.points))
    mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(
        mesh.GetPointsAttr().Get()))

    # A weight field, painted in place.
    field = np.zeros(len(rest), np.float32)
    paint = sculpt.WeightStroke()
    across = path_over(surface, eye, [place(-0.6, 0.1), place(0.6, 0.1)])
    paint.begin(surface, field,
                sculpt.WeightBrush("add", 0.35 * size, strength=1.0))
    paint.dab(across)
    paint.end()
    tell("weight field", paint.report)

    # A skin of two joints, the second painted over the first.
    skin = sculpt.SkinTable(np.zeros((len(rest), 2), np.int32),
                            np.tile([1.0, 0.0], (len(rest), 1)), 2, 2)
    paint.begin(surface, skin,
                sculpt.WeightBrush("replace", 0.5 * size, value=0.8),
                influence=1, mirror=mirror)
    paint.dab(across)
    paint.end()
    tell("skin", paint.report)

    primvars = UsdGeom.PrimvarsAPI(mesh)
    vertex, kinds = UsdGeom.Tokens.vertex, Sdf.ValueTypeNames
    primvars.CreatePrimvar("painted", kinds.FloatArray, vertex).Set(
        Vt.FloatArray.FromNumpy(field))
    cold, hot = np.array([0.15, 0.25, 0.6]), np.array([0.95, 0.4, 0.1])
    colors = (cold + (hot - cold) * field[:, None]).astype(np.float32)
    primvars.CreatePrimvar("displayColor", kinds.Color3fArray, vertex).Set(
        Vt.Vec3fArray.FromNumpy(colors))
    mesh.GetPrim().AddAppliedSchema("SkelBindingAPI")
    primvars.CreatePrimvar("skel:jointIndices", kinds.IntArray, vertex, 2).Set(
        Vt.IntArray.FromNumpy(skin.indices.ravel()))
    primvars.CreatePrimvar("skel:jointWeights", kinds.FloatArray, vertex,
                           2).Set(Vt.FloatArray.FromNumpy(skin.weights.ravel()))
    stage.Save()

    # What was written is what was sculpted.
    saved = Usd.Stage.Open(str(args.output))
    again = UsdGeom.Mesh.Get(saved, mesh.GetPath())
    assert np.array_equal(np.array(again.GetPointsAttr().Get()),
                          surface.points)
    assert np.allclose(skin.weights.sum(axis=1), 1, atol=1e-5)
    assert field.max() > 0.5
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
