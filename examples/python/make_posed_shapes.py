#!/usr/bin/env python3
"""Build examples/posed_shapes/PosedShapes.usda: an arm to sculpt on.

A tube of 33 x 16 points, skinned to an Upper and a Fore joint that a
Shoulder and an Elbow control turn. A blend-shape mover runs before the
skinning. Two pose interpolators, one on each joint, drive its two shapes:
ElbowBend at 90 degrees of elbow and ShoulderRaise at 60 of shoulder. The
shapes are empty; sculpt_posed_shapes.py fills them.

Usage:
    python make_posed_shapes.py [output.usda]

The output defaults to examples/posed_shapes/PosedShapes.usda. Needs pxr,
numpy and rigexec.
"""

import math
import pathlib
import sys

from pxr import Gf, Usd, UsdGeom
import rigexec

COLUMNS = 33         # points along the arm
SIDES = 16           # points around it
LENGTH = 6.0
ELBOW = 3.0
RADIUS = 0.6

ROOT = "/ArmAsset"
RIG = ROOT + "/Rig"
MESH = ROOT + "/Geom/Arm"
SHOULDER = RIG + "/Controls/Shoulder.avars:rz"
ELBOW_BEND = RIG + "/Controls/Elbow.avars:rz"


def translate(x):
    return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, 0, 0, 1]


def tube(stage):
    points, counts, corners, weights = [], [], [], []
    for column in range(COLUMNS):
        x = LENGTH * column / (COLUMNS - 1)
        fore = min(1.0, max(0.0, (x - ELBOW + 0.75) / 1.5))
        for side in range(SIDES):
            angle = 2 * math.pi * side / SIDES
            points.append(Gf.Vec3f(x, RADIUS * math.cos(angle),
                                   RADIUS * math.sin(angle)))
            weights += [1.0 - fore, fore]
    for column in range(COLUMNS - 1):
        for side in range(SIDES):
            a = column * SIDES + side
            b = column * SIDES + (side + 1) % SIDES
            counts.append(4)
            corners += [a, a + SIDES, b + SIDES, b]
    mesh = UsdGeom.Mesh.Define(stage, MESH)
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(corners)
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDisplayColorAttr([Gf.Vec3f(0.75, 0.5, 0.4)])
    return weights


def make(path):
    rigexec.load_schema_plugin()
    stage = Usd.Stage.CreateNew(str(path))
    stage.SetMetadata("upAxis", "Y")
    stage.SetMetadata("metersPerUnit", 0.01)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, ROOT).GetPrim())
    stage.GetRootLayer().documentation = (
        "An arm to sculpt corrective shapes on: two pose interpolators drive "
        "two empty shapes that run before the skinning. Made by "
        "python/make_posed_shapes.py; python/sculpt_posed_shapes.py sculpts "
        "it.")
    weights = tube(stage)

    builder = rigexec.Builder.create(stage, RIG)
    shoulder = builder.add_control("Shoulder", translate(0))
    # Side by side: the chain carries each from the one before it.
    elbow = builder.add_control("Elbow", translate(ELBOW))
    upper = builder.add_joint("Upper", translate(0))
    fore = builder.add_joint("Fore", translate(ELBOW), upper)
    builder.add_fk_chain("Chain", [shoulder, elbow], [upper, fore])
    chain = builder.new_mover_chain("Arm", MESH + ".points")
    skin = chain.add_skin_mover("Skin", [upper, fore], read_phase="final")
    skin.set_joint_influences([0, 1] * (len(weights) // 2), weights, 2)

    # The rig stays at rest: the poses are measured with overrides.
    mover = rigexec.shapes.ensure_mover(stage, RIG, MESH)
    for name, control, angle in (("ElbowBend", ELBOW_BEND, 90),
                                 ("ShoulderRaise", SHOULDER, 60)):
        watcher = rigexec.shapes.RigWatcher(stage, RIG)
        watcher.add_pose_here([control], mover, name=name,
                              overrides={control: angle})
    stage.GetRootLayer().Save()


def main():
    default = (pathlib.Path(__file__).resolve().parents[1] / "posed_shapes" /
               "PosedShapes.usda")
    out = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else default
    make(out)
    print("wrote", out)


if __name__ == "__main__":
    main()
