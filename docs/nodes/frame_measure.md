# ![Frame Measure](../../icons/frame_measure.png) Frame Measure

*One number read out of an evaluated frame: distance, translation, scale, angle, twist, Euler or an element.*

| | |
|---|---|
| **Node type** | `RigExecFrameMeasure` |
| **Example** | [frame_measure.usda](../examples/frame_measure.usda) |

On this page:

- [Overview](#overview)
- [How it works](#how-it-works)
- [Wiring](#wiring)
- [Parameters](#parameters)
- [Example](#example)
- [Tips](#tips)
- [See also](#see-also)

## Overview

A frame measure is a reading, not a mover: it takes one
`RigExecJoint` or `RigExecControl` frame — and optionally a second one — and
publishes a single `double` on `outputs:value`. The operation picks the
number. `distance` is the gap between the two frames' measure points;
`translateX`, `translateY` and `translateZ` report how far the source sits
along one axis of the relative frame; `scale` is the length of a rotation
row; `angle` the size of the rotation; `twist` its signed component about
one axis; `euler` one component of its Euler angles; and `element` one
entry of the matrix. It writes no transform and no points and carries no
`rigExec:moves`, so a consumer connects *into* it — a blend input's
`inputs:weight`, a math mover's property — while an authored connection on
`outputs:value` itself is a compile error: the measure is that output's
only writer.

Reads one number from an evaluated provider frame: distance,
translateX, translateY, translateZ, scale, angle, twist, euler or
element of the relative frame R = source * reference.GetInverse() (the
source alone when rigExec:reference is unauthored), all in double.

This is not a mover: it publishes outputs:value and nothing may author
connections on it.

## How it works

One ordinary op node in the shared compiled graph, so
native, frozen and `.rigexec` playback reach the same arithmetic: the kernel
is USD-free (`libs/rigExecMath/frameMeasureKernel.h`) and every evaluator
instantiates it, in double, with the operation order and every intermediate
fixed there. Compile reads the two frame relationships and the settings and
requires every target to resolve to a provider slot; the frames then arrive
as matrix lookups on that slot, at the phase the relationship declares —
`base`, the default, or `final`. A checkpoint or `preceding` phase on a
frame rel is a compile error, because a matrix lookup expresses those two
and no other. Evaluation forms `R = source * reference.GetInverse()` in the
row-vector convention — the source alone when `rigExec:reference` is
unauthored, which reads as identity — refuses a singular reference before
inverting it, and publishes the operation's number. The compiled edges place
every reader of the value after the measure that computes it.

## Wiring

| Relationship | Points to | Required |
|---|---|---|
| `rigExec:source` | Exactly one `RigExecJoint` or `RigExecControl` whose evaluated frame is measured. The rel's `rigExecReadPhase` chooses `base` or `final`; anything else is a compile error. | yes |
| `rigExec:reference` | At most one provider slot the source is measured against. Unauthored, the measure reads against identity. | no |
| `outputs:value` | The measured number, published each evaluation and read by a consumer — a blend input's `inputs:weight`, a math mover's property, say. Nothing may author a connection onto it. | - |

## Parameters

### Node parameters

#### `outputs:value`

*Type:* `double`.

The measured number, published each evaluation.

#### `rigExec:elementColumn`

*Type:* `uniform uint`. *Default:* `0`.

The element operation's column, 0..3.

#### `rigExec:elementRow`

*Type:* `uniform uint`. *Default:* `0`.

The element operation's row, 0..3.

#### `rigExec:measureAxis`

*Type:* `uniform token`. *Default:* `"x"`.

Valid values: `x`, `y`, `z`.

The x, y or z axis scale measures a row of, twist turns about, and
euler reads the component of.

#### `rigExec:operation`

*Type:* `uniform token`. *Default:* `"distance"`.

Valid values: `distance`, `translateX`, `translateY`, `translateZ`, `scale`, `angle`, `twist`, `euler`, `element`.

#### `rigExec:reference`

*Relationship.*

The frame measured against, at most one target resolving
to a provider slot. Unauthored, the measure reads against identity.

#### `rigExec:referencePoint`

*Type:* `uniform double3`. *Default:* `(0, 0, 0)`.

The reference frame's measure point, in the reference
frame's space, for distance. The origin by default.

#### `rigExec:rotateOrder`

*Type:* `uniform token`. *Default:* `"XYZ"`.

Valid values: `XYZ`, `XZY`, `YXZ`, `YZX`, `ZXY`, `ZYX`.

The Euler order euler reads the rotation in, XYZ through ZYX.

#### `rigExec:source`

*Relationship.*

The frame measured: exactly one target resolving to a
provider slot, read at the phase its rel declares.

#### `rigExec:sourcePoint`

*Type:* `uniform double3`. *Default:* `(0, 0, 0)`.

The source frame's measure point, in the source frame's
space, for distance. The origin by default.

## Example

A leg bends: the Knee control turns an FK chain's knee
joint, and `KneeTurn` measures that joint's frame against the hip's, taking
the size of the turn in degrees. The thigh's corrective blend input connects
its `inputs:weight` to that output with `rigExecReadPhase = "final"`, so it
reads the number the measure computed in the same evaluation rather than the
value authored on the output, and the blend sample's `rigExec:activation` is
the 80 degrees of a full close — the weight at which the shape is complete.
The swell ramps up as the knee turns and fades as it opens; the measure
never touches the geometry.

Open it live with:

```bat
bin\launch_usdview.bat docs\examples\frame_measure.usda
```

## Tips

- A singular reference, or a non-finite input, fails the evaluation naming the operation rather than publishing a zero or a NaN. A provider slot is affine, so the gate is on the upper 3x3 determinant of the reference frame.
- The two frame rels read `base` or `final` and nothing else: `base` is the frame before the constraints and solvers on it, `final` after them. Declare `final` on the source to measure the frame the rest of the rig left, which is usually what a corrective wants.
- A consumer's read of `outputs:value` follows the pose weight's rule: undeclared, it reads the value authored on the output; at `final`, the value computed in the same evaluation, and the reader runs after the measure. A measure whose output feeds a channel driving the frame it measures is a cycle, set aside in every evaluator.
- Leave `rigExec:reference` unauthored to measure a frame in its own space: the relative matrix is then the source itself, so `translateX/Y/Z` report its own translation row and `element` its own entries.
- `rigExec:sourcePoint` and `rigExec:referencePoint` are in their own frame's space and default to the origin, so `distance` measures the frames' origins unless a pivot is authored. Points transform as points, not as directions.
- `twist` is the signed swing-twist component about `rigExec:measureAxis`, in degrees from -180 to 180, and `euler` reads one component of `rigExec:rotateOrder`'s decomposition; `angle` is the whole rotation's magnitude, 0 to 180 degrees. See [algorithm references](../references.md).

## See also

- [Float Math Mover](float_math_mover.md)
- [Pose Interpolator](pose_interpolator.md)
- [Joint](joint.md)

---

[UsdRig](../index.md)
