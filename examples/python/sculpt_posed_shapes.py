#!/usr/bin/env python3
"""Sculpt corrective shapes on examples/posed_shapes/PosedShapes.usda.

Goes to each pose, moves points of the deformed arm, and lets rigexec.shapes
find the offsets the shape needs before the skinning to put them there. Then
adds an in-between at half the elbow's bend, and a combination that fires
only when elbow and shoulder are both at their poses, sculpts all three shapes
with one stroke there, and prints how far the deformed points are from where
they were put.

Usage:
    python sculpt_posed_shapes.py [output.usda]

The output, PosedShapes_sculpted.usda in the working directory by default, is
a layer over the example; open it in usdview. Needs pxr, numpy and rigexec.
"""

import os
import pathlib
import sys

import numpy as np
from pxr import Usd
import rigexec
from rigexec import shapes

CHARACTER = (pathlib.Path(__file__).resolve().parents[1] / "posed_shapes" /
             "PosedShapes.usda")
RIG = "/ArmAsset/Rig"
MESH = "/ArmAsset/Geom/Arm"


def push(points, center, radius, amount):
    """(indices, moves) of a soft push away from the arm's middle."""
    away = points - center
    distance = np.linalg.norm(away, axis=1)
    indices = np.nonzero(distance < radius)[0]
    falloff = (1 - (distance[indices] / radius) ** 2) ** 2
    direction = away[indices] / np.maximum(distance[indices], 1e-6)[:, None]
    return indices, direction * (falloff * amount)[:, None]


def sculpt(stage, samples, amount):
    """One stroke on the posed arm, around its elbow, that gives every one of
    the samples the same offsets. Returns the largest error."""
    posed = shapes.PosedShape(stage, RIG, samples)
    measured = posed.measure()
    if not measured["ok"]:
        raise RuntimeError(measured["reason"])
    points = posed.points
    center = points[16 * 16:17 * 16].mean(axis=0)
    indices, moves = push(points, center, 1.2, amount)
    result = posed.refine(indices, moves)
    if not result["ok"]:
        raise RuntimeError(result["reason"])
    for edit in shapes.add_deltas(stage, posed.samples, result["indices"],
                                  result["offsets"]):
        if not edit["done"]:
            raise RuntimeError(edit["reason"])
    posed.update()
    left = posed.points[indices] - (points[indices] + moves)
    error = float(np.linalg.norm(left, axis=1).max())
    print("%-52s effect %.3f  points %3d  largest error %.1e"
          % (samples[0] if len(samples) == 1 else
             "%d samples" % len(samples), measured["effect"], len(indices),
             error))
    return error


def run(out):
    rigexec.load_schema_plugin()
    stage = Usd.Stage.CreateNew(str(out))
    try:
        character = os.path.relpath(CHARACTER, pathlib.Path(out).parent)
    except ValueError:  # another drive
        character = str(CHARACTER)
    stage.GetRootLayer().subLayerPaths.append(character.replace("\\", "/"))
    stage.SetDefaultPrim(stage.GetPrimAtPath("/ArmAsset"))
    mover = shapes.find_mover(stage, RIG, MESH)
    elbow, shoulder = shapes.list_shapes(stage, mover)
    elbow_pose = elbow["weight_source"].partition(".")[0]
    shoulder_pose = shoulder["weight_source"].partition(".")[0]
    errors = []

    shapes.go_to_pose(stage, elbow_pose)
    errors.append(sculpt(stage, [elbow["samples"][-1]["path"]], 0.25))

    # At half the bend the shape already moves the points half way; the
    # in-between starts there and is corrected on its own. The shape's weight
    # there is the pose's, not the bend's.
    shapes.go_to_pose(stage, elbow_pose, 0.5)
    watcher = shapes.RigWatcher(stage, RIG)
    weight = watcher.firing(MESH)[0]["weight"]
    between = shapes.add_in_between(stage, elbow["path"], weight)
    errors.append(sculpt(stage, [between], 0.1))
    shapes.go_to_pose(stage, elbow_pose, 0)

    shapes.go_to_pose(stage, shoulder_pose)
    errors.append(sculpt(stage, [shoulder["samples"][-1]["path"]], 0.1))

    # A product of the two poses, of two different interpolators.
    both = shapes.create_shape(stage, mover, "ElbowBendShoulderRaise")
    shapes.combine_shapes(stage, both, [elbow["path"], shoulder["path"]])
    shapes.go_to_pose(stage, elbow_pose)
    sample = shapes.list_shapes(stage, mover)[-1]["samples"][-1]["path"]
    errors.append(sculpt(stage, [sample], 0.15))
    errors.append(sculpt(stage, [shape["samples"][-1]["path"] for shape in
                                 shapes.list_shapes(stage, mover)], 0.05))

    print("at both poses:")
    for shape in shapes.RigWatcher(stage, RIG).firing(MESH):
        print("  %.3f  %s" % (shape["weight"], shape["shape"]))
    stage.GetRootLayer().Save()
    return errors


def main():
    out = pathlib.Path(sys.argv[1] if len(sys.argv) > 1
                       else "PosedShapes_sculpted.usda").resolve()
    run(out)
    print("wrote", out)


if __name__ == "__main__":
    main()
