# ![Frame Measure](../../icons/concept.png) Frame Measure

*Reads one number from evaluated frames: a distance, or a translation component in another frame.*

| | |
|---|---|
| **Node type** | `RigExecFrameMeasure` |

On this page:

- [Overview](#overview)
- [How it works](#how-it-works)
- [Wiring](#wiring)
- [Parameters](#parameters)
- [Example](#example)
- [Tips](#tips)
- [See also](#see-also)

## Overview

A frame measure turns where things are into a number the rest of the rig
can use: how far a hand is from a shoulder, how far a control has slid along
its parent's X. Stretch factors, soft limits and distance-driven correctives
start from such a number, and [Float Math Movers](float_math_mover.md) shape it
from there.

Reads one number from evaluated frames: the distance between
two frames, or one translation component of a frame measured in another.

inputs:source and inputs:reference are frame matrices in the rig's
space. Connect each to a transform provider's posed:space, or to another
matrix4d property, or author it. A connection to posed:space reads the
provider's frame after its solvers, or after its constraints when the
input declares rigExecReadPhase = "final". An unconnected
inputs:reference is the identity, which is the rig's own frame.

The measure writes outputs:value, a property result like the one a
float math mover writes: a float or double input connected to it reads
the number of the same evaluation with rigExecReadPhase = "final", and
the authored value otherwise. An authored rigExec:moves names another
double property to write instead. Math movers targeting the same
property revise the number in stack order. A measure whose result
moves the frames it reads is a cycle and is set aside.

The frames must be finite, and a translation needs a reference with an
inverse; otherwise the evaluation fails with a diagnostic.

## How it works

Both inputs are matrices in the rig's space, in the row-vector convention.
`distance` carries `rigExec:sourcePoint` through the source frame and
`rigExec:referencePoint` through the reference frame and returns the length
between them. `translateX`, `translateY` and `translateZ` express the carried
source point in the reference frame's axes, about its origin, and return one
coordinate less the same coordinate of the reference point. The axes are used
as they are: a scaled reference measures in its own units, and a sheared one in
its own skewed axes. With no reference the measure is taken in the rig's frame.

The measure is a property result. It runs once the frames it reads are
evaluated, and whatever reads `outputs:value` with
`rigExecReadPhase = "final"` runs after it; an input that declares no phase
reads the authored value (see
[Connected inputs](../concepts/how-operators-fire.md#connected-inputs)). The
same ordering refuses a loop: a measure whose result moves a frame it reads is
set aside with a cycle diagnostic, in the evaluator, the frame cache and a
`.rigexec` file alike.

The arithmetic is in double precision over the engine's single-precision
frames.

## Wiring

| Relationship | Points to | Required |
|---|---|---|
| `inputs:source.connect` | The measured frame: a control's or joint's `posed:space`, or another matrix4d property. | yes |
| `inputs:reference.connect` | The frame to measure against. Unconnected, the rig's own frame. | no |
| `rigExec:moves` | Optional: another double property to write instead of the node's own `outputs:value`. | no |

## Parameters

### Node parameters

#### `inputs:reference`

*Type:* `matrix4d`. *Default:* `( (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1) )`.

The frame the source is measured against, in the rig's
space. The identity, the rig's own frame, unless connected or
authored.

#### `inputs:source`

*Type:* `matrix4d`. *Default:* `( (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1) )`.

The measured frame, in the rig's space.

#### `rigExec:operation`

*Type:* `uniform token`. *Default:* `"distance"`.

Valid values: `distance`, `translateX`, `translateY`, `translateZ`.

What the measure returns. distance is the length between
the source point and the reference point, both carried into the
rig's space. translateX, translateY and translateZ are one component
of the source point carried into the reference frame, less the
reference point.

#### `rigExec:referencePoint`

*Type:* `uniform double3`. *Default:* `(0, 0, 0)`.

A point in the reference frame's own coordinates that the
source is measured from. The origin measures from the frame's
position.

#### `rigExec:sourcePoint`

*Type:* `uniform double3`. *Default:* `(0, 0, 0)`.

A point in the source frame's own coordinates that is
measured. The origin measures the frame's position.

#### `outputs:value`

*Type:* `double`. *Default:* `0`.

The measured number for the current pose.

## Example

The distance from a shoulder to a hand control, after every constraint,
scaled into a stretch factor by a float math mover:

```usda
def RigExecFrameMeasure "ArmLength"
{
    matrix4d inputs:source (rigExecReadPhase = "final")
    matrix4d inputs:source.connect = </Asset/Rig/Controls/Hand.posed:space>
    matrix4d inputs:reference (rigExecReadPhase = "final")
    matrix4d inputs:reference.connect = </Asset/Rig/Joints/Shoulder.posed:space>
    double outputs:value = 0
}

def RigExecFloatMathMover "Stretch" (prepend apiSchemas = ["RigExecMoverAPI"])
{
    rel rigExec:moves = </Asset/Rig/Channels.stretch>
    uniform token rigExec:operation = "multiply"
    float inputs:value (rigExecReadPhase = "final")
    float inputs:value.connect = </Asset/Rig/ArmLength.outputs:value>
}
```

`Channels.stretch` holds the reciprocal of the rest length, so the chain's
result is the current length over the rest length.

## Tips

- Declare `rigExecReadPhase = "final"` on an input connected to a `posed:space` that constraints revise; undeclared, it reads the frame after the solvers and before the constraints.
- A reader of `outputs:value` needs `rigExecReadPhase = "final"` too. Without it the reader sees the authored value, which is usually 0.
- A translation against a reference whose axes span no volume, such as a frame scaled to zero on one axis, fails the evaluation. A provider frame that is itself degenerate is reported as unavailable and read as the identity.
- To measure from a point other than a frame's origin, such as a joint's tip, set `rigExec:sourcePoint` or `rigExec:referencePoint` in that frame's own coordinates.

## See also

- [Float Math Mover](float_math_mover.md)
- [Matrix Math Mover](matrix_math_mover.md)
- [Control](control.md)

---

[UsdRig](../index.md)
