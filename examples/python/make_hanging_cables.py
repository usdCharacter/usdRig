#!/usr/bin/env python3
"""Build hanging_cables.usda: cables on a small crane.

A post stands still, a boom turns and lifts on it, and a stick swings at the
boom's end. Three cables hang between them. The cables are thin strips that a
cloth mover simulates; round tubes, which render, follow the strips by a wrap.

docs/guide/hanging-cables.md goes through ``rig_cables`` step by step. It is
the part to copy; the rest of this file only makes a model to rig.

Usage:
    python make_hanging_cables.py [output.usda]

The output defaults to hanging_cables.usda in the current directory, with a
picture of it beside it. Needs the rigexec package, OpenUSD and numpy.
"""

import math
import pathlib
import sys

import numpy as np
import rigexec
from pxr import Gf, Usd, UsdGeom, Vt

ROOT = "/Crane"
RIG = ROOT + "/Rig"
FIRST, LAST = 1, 120
RADIUS = 0.02          # of the thickest cable, metres
# name, start part, start point, end part, end point, length, radius
CABLES = [
    ("Power", "Post", (0.14, 0.0, 0.5), "Boom", (0.6, 0.0, 1.28), 1.3, 0.020),
    ("Signal", "Post", (0.14, 0.07, 0.7), "Stick", (1.1, 0.04, 0.9), 1.9, 0.012),
    ("Hose", "Boom", (0.4, -0.06, 1.28), "Stick", (1.1, -0.04, 1.0), 1.2, 0.016),
]


# --- the model -------------------------------------------------------------

def mesh(stage, path, points, counts, indices, color, purpose=None):
    out = UsdGeom.Mesh.Define(stage, path)
    out.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.array(points, np.float32)))
    out.CreateFaceVertexCountsAttr([int(c) for c in counts])
    out.CreateFaceVertexIndicesAttr([int(i) for i in indices])
    out.CreateSubdivisionSchemeAttr("none")
    out.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if purpose:
        out.CreatePurposeAttr(purpose)
    return out


def box(stage, path, lo, hi, color):
    corners = [[(lo, hi)[(k >> a) & 1][a] for a in range(3)] for k in range(8)]
    faces = [0, 2, 3, 1, 4, 5, 7, 6, 0, 1, 5, 4, 2, 6, 7, 3, 0, 4, 6, 2, 1, 3, 7, 5]
    mesh(stage, path, corners, [4] * 6, faces, color)


def hang(a, b, length, count=400):
    """Points of a sagging curve from a to b with about this length."""
    a, b = np.array(a, float), np.array(b, float)
    t = np.linspace(0, 1, count)[:, None]
    lo, hi = 0.0, 4 * length
    for _ in range(50):
        sag = 0.5 * (lo + hi)
        curve = a + (b - a) * t
        curve[:, 2] -= (sag * 4 * t * (1 - t))[:, 0]
        if np.linalg.norm(np.diff(curve, axis=0), axis=1).sum() < length:
            lo = sag
        else:
            hi = sag
    return curve


def model(stage):
    """The crane, the strips and the tubes. Returns [(name, part at the start,
    part at the end, number of the first strip point, rows)]."""
    grey, yellow = (0.35, 0.36, 0.4), (0.85, 0.6, 0.12)
    box(stage, ROOT + "/Post/Shape", (-0.12, -0.12, 0), (0.12, 0.12, 1.3), grey)
    box(stage, ROOT + "/Boom/Shape", (-0.1, -0.1, 1.3), (1.2, 0.1, 1.5), yellow)
    box(stage, ROOT + "/Boom/Stick/Shape", (1.12, -0.07, 0.8),
        (1.28, 0.07, 1.4), grey)
    for path in ("/Post", "/Boom", "/Boom/Stick"):
        UsdGeom.Xform.Define(stage, ROOT + path)
    drawn, flat, counts, indices, tubes, rings, cables = [], [], [], [], [], [], []
    for number, (name, one, a, two, b, length, radius) in enumerate(CABLES):
        curve = hang(a, b, length)
        along = np.r_[0, np.cumsum(np.linalg.norm(np.diff(curve, axis=0), axis=1))]
        rows = int(round(along[-1] / 0.04)) + 1
        at = np.linspace(0, along[-1], rows)
        middle = np.stack([np.interp(at, along, curve[:, k]) for k in range(3)], 1)
        side = np.cross(np.array(b) - a, (0, 0, 1))
        side /= np.linalg.norm(side)
        first = len(drawn) * 3
        for row in range(rows):
            # Three points across the cable: a strip, so that it can twist.
            for across in (-1, 0, 1):
                flat.append((at[row], number * 0.2 + across * radius, 0))
            drawn.append([middle[row] + side * radius * k for k in (-1, 0, 1)])
        for row in range(rows - 1):
            for k in range(2):
                p = first + 3 * row + k
                counts.append(4)
                indices += [p, p + 1, p + 4, p + 3]
        cables.append((name, one, two, first, rows))
        tangent = np.gradient(middle, axis=0)
        tangent /= np.linalg.norm(tangent, axis=1)[:, None]
        up = np.cross(tangent, side)
        turn = np.arange(8) * math.pi / 4
        base = len(tubes)
        for row in range(rows):
            tubes += list(middle[row] + radius * (
                np.cos(turn)[:, None] * side + np.sin(turn)[:, None] * up[row]))
        for row in range(rows - 1):
            for k in range(8):
                p, q = base + 8 * row + k, base + 8 * row + (k + 1) % 8
                rings += [p, q, q + 8, p + 8]
    strips = mesh(stage, ROOT + "/CableStrips", np.concatenate(drawn), counts,
                  indices, (0.2, 0.2, 0.2), purpose="guide")
    UsdGeom.PrimvarsAPI(strips).CreatePrimvar(
        "rest", strips.GetPointsAttr().GetTypeName(), "vertex").Set(
        Vt.Vec3fArray.FromNumpy(np.array(flat, np.float32)))
    mesh(stage, ROOT + "/CableTubes", tubes, [4] * (len(rings) // 4), rings,
         (0.12, 0.12, 0.14))
    return cables


# --- the rig ---------------------------------------------------------------

def translate(x, y, z):
    return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1]


def rig_parts(stage):
    """Two controls that carry the boom and the stick. Returns the builder,
    the mover chain and {part: control}."""
    rig = rigexec.Builder.create(stage, RIG, "Crane")
    boom = rig.add_control("Boom", translate(0, 0, 1.4))
    stick = rig.add_control("Stick", translate(1.2, 0, 0), parent=boom.path)
    chain = rig.new_mover_chain("Movers")
    return rig, chain, {"Boom": boom.path, "Stick": stick.path}


def carry_parts(chain, controls):
    for part, path in (("Boom", "/Boom"), ("Stick", "/Boom/Stick")):
        chain.add_matrix_mover(part + "Carry", controls[part], None,
                               ROOT + path, read_phase="final")


def rig_cables(stage, chain, cables, controls):
    """Everything the cables need, in the order docs/guide/hanging-cables.md
    explains it."""
    strips = ROOT + "/CableStrips"
    rigexec.name_pieces(stage, strips, [name for name, *_ in cables])

    # 1. Simulate the strips. Lengths are in stage units: metres here.
    cloth = chain.add_cloth_mover("Cables", 1.0, strips + ".points")
    cloth.set_rest_shape(strips + ".primvars:rest")
    cloth.set_gravity(0, 0, -9.81)
    cloth.set_thickness(RADIUS)
    cloth.set_collision_depth(2.5 * RADIUS)
    cloth.set_friction(0.1)
    cloth.set_bend_compliance(0.001)
    cloth.set_substeps(20)
    cloth.set_tethers(False)  # they would tie a cable to its neighbour's end

    # 2. Pin three rows at each end to the part they are plugged into.
    ends = {}
    for _, one, two, first, rows in cables:
        ends.setdefault(one, []).extend(range(first, first + 9))
        ends.setdefault(two, []).extend(
            range(first + 3 * rows - 9, first + 3 * rows))
    for part, points in ends.items():
        rigexec.pin_to_part(stage, cloth.path, points, controls.get(part))

    # 3. Simulate every frame from two seconds before the first.
    rigexec.start_cloth(stage, cloth.path, FIRST - 48)

    # 4. Let the parts push the cables.
    for part, path in (("Post", "/Post"), ("Boom", "/Boom"),
                       ("Stick", "/Boom/Stick")):
        rigexec.add_part_collider(stage, cloth.path, ROOT + path,
                                  controls.get(part))
    rigexec.add_floor_collider(stage, cloth.path)

    # 5. The round tubes follow the strips.
    rigexec.add_wrap(stage, RIG + "/Movers/TubeWrap", ROOT + "/CableTubes",
                     strips)

    # 6. Settle at the drawn length.
    rigexec.fit_rest(stage, cloth.path)
    return cloth


def animate(stage, controls):
    def key(path, avar, values):
        attr = stage.GetAttributeAtPath("%s.avars:%s" % (path, avar))
        for frame in range(FIRST, LAST + 1):
            times = [k for k, _ in values]
            spot = min(max(frame, times[0]), times[-1])
            for (t0, v0), (t1, v1) in zip(values, values[1:]):
                if t0 <= spot <= t1:
                    u = (spot - t0) / float(t1 - t0)
                    attr.Set(v0 + (v1 - v0) * u * u * (3 - 2 * u), frame)
                    break

    key(controls["Boom"], "rz", [(1, 0), (32, 40), (68, -30), (90, 0), (120, 0)])
    key(controls["Boom"], "ry", [(1, 0), (40, -20), (74, 5), (90, 0), (120, 0)])
    key(controls["Stick"], "ry", [(1, 0), (34, -35), (70, 25), (90, 0), (120, 0)])


def build(path):
    rigexec.load_schema_plugin()
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(24)
    stage.SetFramesPerSecond(24)
    stage.SetStartTimeCode(FIRST)
    stage.SetEndTimeCode(LAST)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, ROOT).GetPrim())
    cables = model(stage)
    _, chain, controls = rig_parts(stage)
    carry_parts(chain, controls)
    rig_cables(stage, chain, cables, controls)
    animate(stage, controls)
    stage.GetRootLayer().Save()
    return stage


def main():
    out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else
                       "hanging_cables.usda")
    if out.exists():
        out.unlink()
    stage = build(out)
    print(rigexec.explain(stage, RIG))
    print()
    solid = [ROOT + "/Post", ROOT + "/Boom"]
    print(rigexec.check(stage, RIG, solid=solid,
                        picture=out.with_suffix(".png")))
    print()
    # 7. Try a few things. Nothing changes in the rig until tries.keep().
    print(rigexec.try_settings(stage, RIG, {
        "compliance": [0.0005, 0.003], "bendCompliance": [0.001, 0.01]},
        solid=solid))


if __name__ == "__main__":
    main()
