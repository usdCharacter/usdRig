---
title: A shared zero pose for limb controls
summary: Zero on every arm and leg control is the same pose on every character; the pose a character was built in becomes the controls' default values.
order: 39
---

A character's limbs are built in whatever pose its model was sculpted in: an
A pose, a T pose, something between. Controls whose zero is that pose give
every character different values for the same pose. The limb zero pose moves
the zero of the arm and leg controls to a pose given by orientation alone, so
a zero on every limb control is the same pose on every character, and a set
of values poses any character's limb the same way. The character still opens
in the pose it was built in: that pose becomes the controls' default values,
and the skin does not change.

This is authoring. `rigexec.set_limb_zero_pose` and
`rigexec.mirror_control_frames` (C++: `RigExecSetLimbZeroPose` and
`RigExecMirrorControlFrames` in
[limbZeroPose.h](../../libs/rigExecAuthoring/limbZeroPose.h)) write to the
stage's edit target and never evaluate the rig. Evaluation needs nothing new:
the result is ordinary [control](../nodes/control.md) attributes, read the
same way by native, frozen and `.rigexec` evaluation.

## What a limb is

```python
import rigexec

rigexec.set_limb_zero_pose(
    stage,
    fk_controls=[swing, upper, lower, end],   # root first
    orientation=(-90.0, 0.0, 0.0),            # Euler XYZ degrees, rest space
    ik_control=ik, ik_effector=effector,      # optional, together
    pole_control=pole)                        # optional
```

`fk_controls` is the FK chain, root first: the chain's root control, one
control per bone, and the end control, each under the one before.
`orientation` is the frame every FK control takes at zero, in the space the
rig's rests compose in. Choose it per chain. The shipped biped uses:

| Limb | Orientation (left, right) | The bone at zero |
| --- | --- | --- |
| Arm | `(-90, 0, 0)`, `(90, 0, 0)` | local +X along +X on the left, -X on the right |
| Leg | `(90, 0, -90)`, `(-90, 0, 90)` | local +X straight down -Y, the knee bending forward |

The right side's values are the left's with the sign turned because its
controls are the left's behaviour mirrors; see below.

## What is authored

| Control | Zero frame | Authored as | Default avars |
| --- | --- | --- | --- |
| FK root | the orientation, at its rest origin | `avars:defaultSpace` | `avars:rx/ry/rz` |
| Later FK controls | the parent's zero frame, at its rest offset | `default:rx/ry/rz` | `avars:rx/ry/rz` |
| IK control | its parent's rest orientation, at the end FK control's zero position | `avars:defaultSpace` | `avars:tx/ty/tz`, `avars:rx/ry/rz` |
| Pole control | its rest orientation, at its rest position carried to the zero pose by the control before the end | `avars:defaultSpace` | `avars:tx/ty/tz` |

- No FK control's `rest:space` changes. The skin, the solvers and
  everything else that reads rests is untouched, and the default avars put
  every control back on its rest frame: the rest pose is the default.
- The root's zero is a matrix so its public `default:space` stays its rest
  frame. An auto clavicle reads that frame as the arm's rest direction, and
  a space switch pairs it with a source's.
- The later controls' zero is `default:rx/ry/rz`, which leaves
  `default:tx/ty/tz` free for a rig that drives them, such as a limb
  stretch.
- All the rest pose's shoulder or hip rotation lands on the root control,
  so the control under it is zero at rest.
- At zero the effector under the IK control has the limb's orientation.
  When the effector's rest offset from the control is anything else, the IK
  control's rest frame is turned about its own origin until it is; the
  providers under it keep their rest placement and its guide keeps its
  shape.
- A limb already built in the zero pose gets zero defaults, and authoring
  twice authors the same values.

The call returns the authored defaults and each control's zero frame. A rig
that writes the root control's translation avars (a breathing slide, say)
reads them in the zero frame afterwards; re-express such a writer with
`zero_frames[0]`.

## Mirrored controls

```python
rigexec.mirror_control_frames(stage, [(left, right), ...])
```

makes each second control the behaviour mirror of the first: equal values on
the two give mirror-image motion across the rest space's YZ plane, on every
rotate and translate channel. It does this with the frame, not a sign per
channel: the second control's rest axes become the first's, reflected and
negated, so `avars:rotationSign` is `(1, 1, 1)`; only translation needs
`avars:unitScaleFactor` negative, because a rotation cannot reflect.

A turned control keeps its guide's shape and the rest placement of the
providers under it. An FK chain takes a joint's orientation from its control,
so each turned control gets a `<name>_offset` `RigExecJoint` holding its
previous frame, and every `RigExecFkChain` that named the control names that
joint instead. The rest pose does not move. Values the rig itself writes into
a turned control's default or avar translation are re-expressed with the
returned `previous_to_new` rotations.

Mirror the FK controls before setting the limb's zero pose, then give the
mirrored side the mirrored orientation. IK and pole controls are not
mirrored: they work in the rig's space, and equal values move both sides the
same way there.

## Things to know

- Old animation keeps its values and plays offset by the difference between
  the two zeros; mirrored controls also play their translations reversed.
- With an auto clavicle the shoulder follows the arm, in FK and in IK. The
  FK zero is the exact zero pose with it; the IK control's zero position is
  computed from rests, so an IK arm at zero is the zero pose only with the
  auto clavicle off.
- A two-bone IK with soft stretch does not reach a fully extended target
  exactly, so an IK limb at zero is a hair short of straight with it on.

## The biped

[Biped_limb_zero.usda](../../examples/biped/Biped_limb_zero.usda) is this
authoring applied to the shipped character's arms and legs, as the strongest
layer of `Biped_stack.usda`; the flat `Biped.usda` carries the same opinions.
The right FK limb controls, shoulder and hip are the left's behaviour
mirrors. `testLimbZeroPose` covers the authoring on two differently built
arms, and `testBipedLimbZero` the shipped character.
