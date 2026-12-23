---
title: Control normalization
summary: Give a control its own units, so the same number means the same thing on every character, without changing what the rig reads.
order: 42
---

A normalized control has two sets of units. An animator authors its
translation and rotation avars in *control units*; the rig reads them in
*rig units*. Normalizing a control chooses the conversion, so that ten units
close an eyelid whatever the size of the head and a lip tweaker travels with
the lip instead of out-running it, while every mover, solver and constraint
downstream keeps the units it was built in.

## The offset

The conversion is an offset: a scale on each axis, then a rotation by half
turns about the axes.

| Part | Meaning |
|---|---|
| `scale` | rig units per control unit on X, Y and Z; one number or three |
| `rotate` | XYZ degrees, each a multiple of 180 |

A half turn about one axis mirrors the other two, so the offset converts each
avar on its own:

- a translation avar is multiplied by its axis's scale, negated where the
  axis is mirrored;
- a rotation avar is negated where its axis is mirrored;
- scale avars, `avars:rspin`, the rotation order and avars outside the
  nine transform channels are not converted; spin keeps the sign
  `avars:rotationSign` gives it.

`rigexec.offset_factors(scale, rotate)` returns those factors. With a scale
of `(0.3, 0.3, 2.0)` and a half turn about Y, `avars:tx` is multiplied by
-0.3, `avars:ty` by 0.3 and `avars:tz` by -2.0, and `avars:rx` and `avars:rz`
change sign. A rotation that is not a multiple of 180 degrees would mix the
axes and is refused.

## How it is authored

The conversion is ordinary rig data. Each converted avar gets one
[FloatMath mover](../nodes/float_math_mover.md) that multiplies it by its
factor, and the control names the prim holding them:

```usda
def RigExecRoot "Rig"
{
    def RigExecControl "L_Lid"
    {
        double avars:ty = 10
        rel rigExec:normalization = </Rig/Normalization/L_Lid>
    }

    # ... the rest of the rig ...

    def Scope "Normalization"
    {
        def Scope "L_Lid"
        {
            def RigExecFloatMathMover "ty" (
                prepend apiSchemas = ["RigExecMoverAPI"]
            )
            {
                rel rigExec:moves = </Rig/L_Lid.avars:ty>
                uniform token rigExec:operation = "multiply"
                float inputs:value = 0.2
            }
        }
    }
}
```

Because the movers revise the control's own avars, the control's frame, its
children, every constraint and solver that follows it, and all three
evaluators see rig units with no rule of their own. The scope is the last
child of the rig root, which makes its movers run before the rig's own: a
rig mover that also writes the avar adds to the converted value, in rig
units. [Animation layers](../tools/anim-layers.md) hold control units,
so their scope follows it and they run first: each call moves the scope
ahead of any root child that holds a layer. A layer added later to a scope
that sits before it runs after the conversion until the next call moves
the scope again.

`rigExec:normalization` changes nothing in evaluation. It lets a host find
the factors: the viewport gizmo composes the control's frame with them and
divides a drag by them, the avar editor labels the channel with its factor
and keeps it editable, and IK/FK and space matching write their results in
control units.

### Readers of the avar

A connection to an avar reads its authored value unless it declares a
[read phase](how-operators-fire.md#read-phases-which-version-a-mover-sees).
To read rig units, a connection to a converted avar declares the
normalization prim as its phase:

```usda
float inputs:value (
    rigExecReadPhase = "/Rig/Normalization/L_Lid"
)
float inputs:value.connect = </Rig/L_Lid.avars:ty>
```

It then reads the avar as the conversion left it, before any later rig
mover. A connection declared `final` reads the converted value with every
later revision. A [proxy avar](proxy-avars.md) is the exception: it shows
the animator's number and stays undeclared, so the proxy's own control
reads control units: where the factor is not 1 it moves by the animator's
number while its source moves by the converted one. `proxies` in the
returned edit lists them.

### `avars:unitScaleFactor`

`avars:unitScaleFactor` is a narrower control: one factor for the three
translation avars, applied when the frame is composed. A connection to the
avar does not see it. It multiplies with a normalization and suits a
control nothing reads by value.

## Applying an offset

```python
import rigexec

edit = rigexec.set_control_normalization(
    stage.GetPrimAtPath("/Rig/L_Lid"), scale=0.2, rotate=(180, 0, 0))
```

`set_control_normalization` authors the movers and the relationship, and by
default keeps the rig's results where they were:

- the control's stored translation and rotation values are re-expressed in
  the new control units: defaults, time samples, spline knots with their
  tangents and extrapolation, and `limits` custom data. A factor of 0.2 turns
  a limit of 2 into 10; a mirrored axis swaps and negates the ends;
- every connection to a converted avar that declares no read phase is given
  the normalization prim as its phase.

Pass `preserve=False` to leave the stored values alone, so the control's
effect scales instead: that is re-targeting. Calling it again replaces the
offset, re-expressing from the previous one as it was requested; the same
offset again changes nothing.

The call authors beyond the control's own prim. At the edit target it
writes the holder scope and its movers, the default `Normalization` scope
and the rig root's child order when that scope has to move, the control's
`rigExec:normalization`, and `rigExecReadPhase` on each reader it declares,
wherever on the stage that reader is. With `preserve`, it rewrites the
converted avars' values and limits in every layer `layers` names. It records
nothing for undo and is not one change block, since it reads what it
authors: a host that offers undo snapshots those layers before calling it.

The returned `NormalizationEdit` lists what the caller still owns:

| Field | Contents |
|---|---|
| `value_scale` | per avar, the number its stored values were multiplied by; apply it to values kept outside the stage, such as saved poses |
| `rescaled`, `untouched` | specs re-expressed, and opinions in layers that were not edited |
| `declared`, `phased` | connections given the phase, and ones that had declared their own |
| `proxies` | avars of other controls that show a converted avar |
| `writers`, `writers_before` | the rig's other movers revising a converted avar, and those running before the conversion |
| `layers`, `layers_after` | animation layer movers on a converted avar, and those running after the conversion |

Only the edit target layer is re-expressed unless `layers` names more; an
animation layer that holds keys for the control needs naming, or its own
call. A mover in `writers_before` has its result converted along with the
animator's value; move the normalization scope after it in the rig root, or
pass `parent`, if that is not wanted. A layer mover in `layers_after` is
read as rig units; reorder the rig root so the layers' scope follows the
normalization. A connection in `phased` that reads
`final` already reads rig units. `users=rigexec.avar_users(stage)` shares
one scan of the stage across many controls.

## Calibrating

`calibrate_control` finds a channel's factor from a measurement:

```python
rig = rigexec.Rig(stage, "/Rig")
rig.compile()

def lid_gap(pose):
    upper = pose.joint_frame("/Rig/L_LidUpper", True).origin
    lower = pose.joint_frame("/Rig/L_LidLower", True).origin
    return upper[1] - lower[1]

found = rigexec.calibrate_control(
    rig, lid, "ty", units=10.0, target=-gap_at_rest, measure=lid_gap)
rigexec.set_control_normalization(lid, scale=(1.0, found.factor, 1.0))
```

It evaluates the rig with the channel at zero and at trial values, through
interactive overrides, until `units` would change the measurement by
`target`; a response that is not linear is refined. The measurement can
follow the control's frame or anything a connection to the avar drives.
`found.factor` is the channel's rig units per control unit, negative when
the channel has to be mirrored. Calibration authors nothing.

## The biped's face

The biped example normalizes its face controls this way.
`examples/biped/build_face_normalization.py` applies a table of offsets,
measures the eyelids so that ten units turn a lid forty degrees, and writes
the whole conversion as one layer over the rig, `Biped_face_normalization.usda`.
The limits of the converted avars are re-expressed in that layer, over the
rig layers' own, so muting it gives the rig back in rig units. The factors
are listed in the biped's
[README](../../examples/biped/README.md).

## Limits

- An offset rotation other than half turns about the axes is refused.
- Normalized values pass through single-precision property math, as every
  FloatMath revision does.
- Scale avars and custom avars are not converted.
- A proxy of a converted avar is posed in control units, apart from its
  source.
