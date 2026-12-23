# Viewport widgets

A rig can bring its own viewport handles: rings on the joints, a curve through
a tail, a slider pinned to a corner. `RigExecWidget` prims describe each handle
as scene data on the stage, so a character's handles version, layer and ship
with its rig.

**Status.** This repository has the schema, an example and a test of the
example. usdview does not draw or drag a `RigExecWidget`. ovRig is the first host
(usdCharacter/ovRig_tool#6). usdview does run the same drives, ranges and
callbacks for [touch drags](touch-drags.md), where the handle is the skin.

## The composed stage is the contract

A host reads widgets from the composed stage and nowhere else. It does not ask
which layer or arc brought a prim, so these all give the same widget:

- a payload or a reference on a control
- a prim authored in place
- a flattened copy of the stage

What is not composed is not there. A prim behind an unloaded payload is not on
the composed stage, and unloading a payload also unloads the control that
carries it. If that control poses a joint, the rig is missing a control and does
not compile. This is intended, so a host that wants its widgets out of sight
hides them.

A `.rigexec` file is not stage data. It is a baked variation of the rig, and a
host does not look for widgets in it.

## How a host reads one

Everything is stated on a prim. Nothing is inferred from a prim's name or
position, except the owner.

| Question | Where the answer is |
| --- | --- |
| Is this a widget? | The prim's type is `RigExecWidget`, or a control has `RigExecWidgetAPI` applied |
| What to draw | `rigExec:widget:kind` and the `guide:` attributes |
| What it moves with | `rel guide:source`, the evaluated frames of those joints or controls |
| What it drives | `rel rigExec:widget:drives`, avars in order |
| What a drag does | `rel rigExec:widget:callbacks`, to a `RigExecWidgetCallback` and its `rigExec:callback:ops` |
| How far each avar goes | `rigExec:widget:driveRanges`, or the avar's own `limits` customData |
| The widget's own value and where it rests | `rigExec:widget:range` and `rigExec:widget:default` |
| What a pick selects | The owner, the nearest `RigExecControl` above the widget |

A drag edits avars and nothing else. Joints already listen to those avars
through connections, so the widget never names the joint it bends:

```
drag Ring2 -> callback Bend -> Tail.avars:curl2 -> joint Tail2 -> guide:source moves Ring2
```

## The widget's own value

A slider that turns three joints is one control, so it has one value. The rigger
says three things about it:

| Attribute | Says | Unauthored |
| --- | --- | --- |
| `rigExec:widget:range` | The value at each end of the widget's travel, usually `(0, 1)` or `(-1, 1)` | `(0, 1)` |
| `rigExec:widget:default` | The value it rests at | Where the avars' own defaults put it, or the widest drive's if they differ |
| `rigExec:widget:driveRanges` | Where each avar is at the two ends, a `(low, high)` for each drive | Each avar's `limits` |

```
uniform double2 rigExec:widget:range = (-1, 1)
uniform double rigExec:widget:default = 0
uniform double2[] rigExec:widget:driveRanges = [(-25, 25), (-50, 50), (-75, 75)]
```

At 0.5 this slider has its three avars at 12.5, 25 and 37.5. A range may run
backwards, `(60, -20)`, for an avar that falls as the widget rises.

**The value is never stored.** The avars are the only state, so a host works the
value out from where they are in their ranges. Keying one avar in a graph editor
moves the widget too. If the avars disagree the host shows the value that fits
them best (least squares, each avar weighted by how much of a change it gets),
and a drag moves them all from where they are and keeps their differences.

`falloff` and `ramp` still weight a change along the list. With `clamp`, a drive
that takes part of a change stops when the widget reaches its end, short of its
own. A range for each drive says the same thing outright, so prefer it on a
slider or a dial.

### What a handle holds

| Kind | Handles | Each holds |
| --- | --- | --- |
| `guide` | The wire | Every drive |
| `dial` | The knob | Every drive |
| `slider` | The track | Every drive |
| `faders` | One track per drive | Its own drive |
| `curve` | One knot per `guide:source` | The drive in the same place |

A dial is drawn by what its drag reads. With `angleDelta` its arc is as wide as
its widest drive's range in degrees, so its knob turns with the joint that turns
most. With `slideDelta` it is a knob: three quarters of a turn, clockwise, from
one end of its range to the other, for avars that are not angles.

### When handles overlap

The widget comes first. Using a widget selects its control, which puts the host's
own manipulator over some widgets, and a knob or a track under a manipulator
handle still takes the drag. A thin wire under one gives way, because the
manipulator would otherwise be hard to reach.

## Splitting a widget across files

This is about authoring, not about reading. A payload or reference can only
target prims inside its own root. USD drops a target that points outside it and
reports a composition error. Joints are normally outside, so a widget kept in
its own file is authored in two places that compose into one prim:

| In the widget's file | In the rig's USD layer |
| --- | --- |
| The widgets, their kind and `guide:` shape | `guide:source`, as an `over` on each widget |
| `rigExec:widget:drives`, as avars on the file's root prim, with their ranges | The avars themselves, with their `limits` |
| `rigExec:widget:callbacks` and the callback prims | The joints' connections to those avars |

USD remaps the file's root to whichever control brings it in, so
`</TailRings.avars:curl1>` becomes `</BallTail/Rig/Ball/Tail.avars:curl1>`. The
same file works on any control that has avars with those names. A widget authored
straight on the rig needs no split.

`docs/examples/viewport_widgets.usda` is a ball with a three-joint tail:

- `viewport_widgets/tail_rings.usda` has one ring per joint. The rings share
  one callback.
- `viewport_widgets/tail_curve.usda` has a curve with a knot per joint. Dragging
  a knot bends its neighbors too.
- `viewport_widgets/tail_curl.usda` has a slider for the whole tail, with a range
  for each joint.
- `viewport_widgets/ball_cage.usda` has no widget. It applies
  `RigExecWidgetAPI` to the control itself, so the control's own guide shape
  gets a drag.

## Callbacks

A callback is a list of registered op names and their settings. It is never a
script, so opening a rig runs nobody's code. The first op turns the gesture into
one value per driven avar. Each later op maps those values to new ones.

| Op | Does | Settings |
| --- | --- | --- |
| `grabPoint` | Solves for the values that keep the grabbed point under the pointer | |
| `angleDelta` | The angle the drag sweeps, in degrees. With `driveRanges` the widest drive takes all of it and the rest take their share | |
| `slideDelta` | The way along the handle's track, over each drive's range | |
| `falloff` | Spreads the handle's change to other drives: `exp(-(d / width)^2)` of it, `d` places away | `inputs:falloff:width`, 1 |
| `ramp` | Weights each change by place: `(i / n)^power` for the `i`th of `n` | `inputs:ramp:power`, 1 |
| `snap` | Rounds each value | `inputs:snap:step`, 1 |
| `clamp` | Holds the widget to its own range, and each value to its `driveRanges` entry and its avar's `limits`, soft range first | |
| `reset` | Puts each avar where `rigExec:widget:default` puts it, else at the avar's own default | |

A host that does not know an op reports it and leaves the widget undraggable,
because running the rest of the list would give a wrong value.

## Effect on evaluation

None. The evaluator reads no widget property.
`tests/python/test_rigexec_viewport_widgets.py` checks that the example gives
the same joint, control and geometry frames with its widgets and without them,
and that payloads, references and a flattened copy give the same widgets.

## Not decided

- Whether widgets may drive avars on a rig other than their own.
- How an op registers itself, and whether from C++, Python or both.
- Whether a host may add widgets of its own to a rig that has none.
- Whether a widget's value can be snapped or typed in, as well as its avars'.
