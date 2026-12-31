---
title: Sculpting shapes on the posed character
summary: Shapes are stored before the skinning and sculpted after it; rigexec.shapes measures how each point answers an offset at a pose and finds the offsets that put it where it was dragged.
order: 40
---

A corrective shape runs before the skinning: a
[blend shape mover](../nodes/blendshape_mover.md) adds its offsets to the
points at rest, and the joints then carry them. A sculptor looks at the
result, bent. `rigexec.shapes` (C++: the headers named below) takes strokes on
the posed mesh and authors the offsets at rest that make them.

[make_posed_shapes.py](../../examples/python/make_posed_shapes.py) builds an
arm to try it on and
[sculpt_posed_shapes.py](../../examples/python/sculpt_posed_shapes.py)
sculpts it; the snippets here are cut from the second.

## A stroke

```python
from rigexec import shapes

shapes.go_to_pose(stage, pose)
posed = shapes.PosedShape(stage, rig, sample)
posed.measure()                          # the start of a stroke
offsets = posed.solve(indices, moves)    # each dab: a preview
result = posed.refine(indices, moves)    # the end of it
shapes.add_deltas(stage, sample, result["indices"], result["offsets"])
posed.update()
```

`measure` evaluates the rig with the sample moved a little along each axis
and keeps, for each point, the 3 x 3 matrix that carries an offset to the
posed mesh. Whatever stands between the shape and the final mesh is in it:
skinning of either kind, the shape's weight, a mask, a surface frame.
`solve` multiplies by the inverse, with no evaluation. `refine` authors
nothing either: it holds the offsets as a preview, evaluates, and corrects
what is left, which is where a mover that mixes neighbouring points, such as
a [delta mush](../nodes/delta_mush_mover.md), needs it. It reports the largest
and the root mean square error, and how far points outside the stroke moved.

Measuring refuses a pose where the shape is off or nearly so: no offset could
answer there. A point whose matrix is close to singular, such as one skinned
flat or masked, is listed in `singular` and left alone. One that hardly
answers in some direction is listed in `limited`: its offset is held back
there, since following the stroke would take one many times its size.
`refine` names the edited points that stayed short in `unreached`.

Opening compiles the rig, seconds on a large one. To sculpt more than one
sample, open the rig once and the samples on it:

```python
session = shapes.SculptSession(stage, rig)   # slow: warm it ahead of time
posed = session.open(sample)                 # and any other sample, at once
```

The session shares the stage's layers, so edits reach it by themselves, and it
follows layer mutes and load rules. New values, painted arrays among them, are
taken as they are. An edit that adds, removes or renames a shape or an
in-between compiles the rig again at the next use, or in `prepare`. A session
takes as much memory as another evaluator of the rig. It may be opened and
prepared on another thread, as long as nothing edits the stage or its layers
until that call returns; reading and evaluating the stage meanwhile is fine.

Destroying a session takes long on a large rig, and nothing may edit the stage
or its layers meanwhile. An application that holds a lock for that calls
`RigExecSculptSession::ReleaseStage` under it and destroys the session and its
shapes later, without the lock and on any thread.

A measurement holds until something other than the sample's own offsets
changes how the points answer. `update` then returns false and `refine`
refuses: measure again.

## Several shapes at once

A pose often has several shapes on. `open` takes a list of samples, the lead
first, and measures them together, in as many evaluations as one:

```python
posed = session.open([elbow, shoulder, both])
print(posed.measure()["shares"], posed.refused)
result = posed.refine(indices, moves)
edits = shapes.add_deltas(stage, posed.samples, result["indices"],
                          result["offsets"])
```

`refine` finds one offset, and every sample gets it. The offset is the one for
which all of them together put the mesh where it was drawn, so with weights of
1 and 0.5 each gets two thirds of what one shape at full weight would need. A
sample whose shape is off gets it too and shows it in its own pose. `shares` is
how much of each sample's offsets its shape adds now; the pose is refused when
all of them add nearly nothing. `refused` names the samples that could not take
part and why: no sample, one that is named twice, or one of another mesh. Two
samples that share one `UsdSkelBlendShape` are measured as such, and
it is edited once.

`scaled_points(factor)` is the mesh with the offsets of all of them multiplied,
to preview a scale without authoring it.

A brush that works on offsets instead of on the picture (`eraseDelta`,
`smoothDelta`, `amplifyDelta`) has something else to do to each shape. Give
`rigexec.sculpt.PointStroke.begin` the offsets each sample holds as `own`, one
array a sample, with `scaled_points(0)` as `base`; after `end`, `own_deltas(k)`
is the change of the `k` th, for `add_each`.

These edit many in one change of the stage, and return a dict for each, in
order, with `done` and the `reason` when it was not. The others are still
edited:

| Call | What it does to each |
| --- | --- |
| `add_deltas`, `erase_deltas`, `scale_deltas`, `prune_deltas` with a list of samples | The same edit. A scale of 0 clears them |
| `add_each`, `replace_each` | Its own offsets |
| `mirror_each(stage, [(sample, to), ...], ...)` | Mirrors it, into `to` when that is not `None`. All are read before any is written, so two sides can be swapped |
| `remove_shapes` | Removes a shape or an in-between, in the order that works: a combination goes before the shapes it reads |
| `duplicate_shapes(stage, [(shape, name), ...])` | Copies it; `made` is the copy |
| `set_shapes_on(stage, paths, on)` | Turns it off, or on again where it was. It keeps its offsets and what drives it, and `list_shapes` lists it last with `on` false |

Turning shapes on or off, like adding and removing them, compiles the rig
again. The edits of offsets do not.

## Poses

| Call | Use |
| --- | --- |
| `go_to_pose(stage, pose, amount)` | Authors the values of `rigExec:poseControls` that reach a [pose](../nodes/pose_interpolator.md), or part of the way there. Refuses, with the reason, a pose with no values and a control that is animated, connected or missing. `read_pose_goal` returns the values and the reasons and authors nothing. |
| `RigWatcher.go_to_pose(pose)` | The same, evaluated: returns the weight the pose reaches and, where the recorded values fall short of 1, turns the controls that the pose names until it reads 1. When it finds no such values it sets the recorded ones. Of values that reach as much it takes the ones that turn least from neutral, and it writes a turn recorded the long way around, such as (180, 60, 180), as the same turn the short way, (0, 120, 0), so that going there does not spin the limb; an avar that something besides its own control reads keeps its number. `reach_pose` authors nothing. The search evaluates only what the pose's weight and its driver depend on, so it takes milliseconds; to spare a press even that, call `reach_pose` when the pose is offered and set its values when it is chosen. |
| `RigWatcher.add_pose_here(controls, mover)` | Adds a pose where the controls have put the rig, to the interpolator of the joint they turn, and a shape it drives. Its width stays within half the distance to the nearest pose, and `largest_change` says how much another pose's weight changes. A pose within a degree of another is refused. `propose=True` says what it would add. |
| `RigWatcher.firing(mesh, points)` | The shapes that are on at a pose, heaviest first, with the pose and the samples behind each. |
| `RigWatcher.weight_along_pose(pose)` | The pose's weight from the rest to the pose. |

The values are the pose's own record, which evaluation never reads, so
nothing keeps them right when the controls change under it: on the shipped
biped several shoulder poses stay well short of 1. `RigWatcher.go_to_pose`
corrects most of them and reports the weight of the rest.

Part of the way to a pose is measured from the controls' schema defaults,
which need not be how the rig stands: the biped's are its T pose. Pass
`rest={control: value}` to start from its own.

## Muting

`mute_shapes` returns overrides that hold shapes at 0, to look at the
character without them; nothing is authored. Do not disable the shape's
`RigExecPose` for this: an interpolator shares its weights between the poses
that are left, so the other shapes would change too. A combination that reads
a muted shape is muted with it.

## Turning shapes off at once

`set_shapes_on` takes a shape out of the mover, so the rig compiles again.
`RigWatcher.preview_off` (`RigExecPreviewShapesOff`) returns overrides that
show the result before that: they hold the shapes at 0 like `mute_shapes`, and
hold what a combination reads of them at the weight it had, since a
combination goes on reading a shape that is off. Set them and draw, then make
the edit where it does not block the drawing. Drop them before the rig
evaluates the edit: a program without the shape refuses an override on it.
They are for one pose; ask again at another. Turning a shape on has no
preview: the program does not have it.

## Combinations

`combine_shapes` drives a shape by the product, or the smallest, of the
weights of other shapes, through `RigExecFloatMathMover`s on its
`inputs:weight`. The movers read the weights with
`rigExecReadPhase = "final"`: without it they read the authored value, 0, and
the combination never fires. The shapes may be driven by different
interpolators.

## One change at a time

Each call that edits shapes, poses or weights reaches the stage's listeners as
one change, however many prims it makes, so a viewport compiles the rig once.
`one_edit(stage, edit)` does the same for several: it calls `edit` with a
private stage and makes what was written there one change, or none when `edit`
raises.

```python
def both(stage):
    shape = shapes.create_shape(stage, mover, "Both")
    shapes.combine_shapes(stage, shape, [elbow, shoulder])
shapes.one_edit(stage, both)
```

An edit target inside a reference or payload is written directly, one change
for each prim and value.

Such an operation works on a private stage of its own, and opening that is much
of what it takes. An application that edits keeps one from each operation to
the next with `RigExecKeptEdit`, made with its stage and dropped before it.

A shape made, copied, removed, turned on or off, or given an in-between, and
the undo and redo of each, joins the compiled program in place: the next
evaluation takes tens of milliseconds on a character whose compile takes
seconds. This holds for a mesh of more than about two thousand points whose
mover keeps at least one shape. A shape driven by a pose may be copied, removed
or turned on and off this way; an edit that reaches beyond the mover's shapes,
their poses and their combinations compiles the rig.

Making a pose, with or without the shape it drives, changing one, turning it off
or removing it joins the program too, when the evaluator was told to keep room:
`RigExecRigEvaluator::SetEditRoom(true)`. A sculpt session always does. There is
room for sixteen more poses in each interpolator and for eight more
interpolators; the edit that finds none left compiles, and has it all again.
Interpolators driven by values rather than a joint or control, those a RigLogic
solve feeds from several, and any whose attributes are connected or animated
compile as before.

A combination joins the program in place too, when it is made, given other
shapes, cleared, removed, turned off or on, undone or redone, in an evaluator
that keeps room for edits (`RigExecRigEvaluator::SetEditRoom`). The room is a
fixed number of spare chains of two to ten float math movers, each taken by a
chain of just its size: twelve products of two shapes, six of three, four of
four and two of five, or minimums of as many movers as shapes. A compile
makes the room anew. A combination that reads another, or a shape a pose
drives, is bound to what makes that weight, and a combination that reads a
changed one is bound again with it. The rig is compiled instead when the room
is used up, when a mover of the chain has more authored than `combine_shapes`
writes, and when anything but another combination is connected to a weight
the edit changes.
`RigExecRigEvaluator::GetSpliceRefusal` says why the last edit was compiled.
To check that the program is the one a compile would make, set
`RIGEXEC_VERIFY_COMPILE_SPLICE=1`: after every such edit the rig is compiled as
well, and a difference in the program or the pose is fatal.

The room can be made anew before it is used up, without anyone waiting for the
compile. `RigExecRoomRefill` (`rigExec/api/roomRefill.h`) compiles the rig on a
worker while the hand is still and has the evaluator go on with that program:
call `Begin` and `Take` while nothing is edited, `Cancel` at a press, and `Stop`
before anything writes to the stage or its layers. `Stop` returns as soon as the
worker reads the stage no more. It does not wait for the worker to clear away
what it was making.

In C++ a session need not compile a rig that an evaluator already holds
compiled. `RigExecRigCopier` (`rigExec/api/rigCopy.h`) copies the program on the
evaluator's thread, a few milliseconds at a time, and
`RigExecSculptSession::Open` takes the copy in place of the compile. The
evaluator needs edit room and nothing held on it. A copy is refused once the
stage was edited: copy again. The copier itself waits until the rig rests and
gives up after a few tries, until `Reset`. A session that is stopped while it opens
(`rigExec/api/stageReading.h`) lets go of the stages first and destroys what it
had made on another thread.

A compile reads again only the prims the change reached, and
keeps the provider program unless one of the prims it was built from gained,
lost or rewired something. The rest of the program is built anew. To check that
what was kept equals what would have been made, set
`RIGEXEC_VERIFY_COMPILE_REUSE=1`: every compile then makes both, warns where
they differ and uses the new one.

## In usdview

**RigExec > Animation Editors > Shape Editor**, tab **Shapes**, does the above
by hand, to try a rig or look into a problem without another application:

```bat
bin\launch_usdview.bat examples\posed_shapes\PosedShapes.usda
```

It works on the selected mesh, or on the first one that has shapes, and lists
the shapes with the weight each has now, heaviest first. Everything goes to
usdview's edit target, the session layer unless you change it, as one step of
the undo that Ctrl+Z walks in the viewport. What the engine refuses, it
refuses in its own words at the bottom of the panel.

| Button | What it does |
| --- | --- |
| Go to pose | Turns the controls until the picked shape's pose fires |
| New shape here | Adds a pose where the controls selected in usdview have put the rig, and a shape it drives |
| In-between | Adds one to the picked shape at the weight it has now |
| Combine | Adds a shape that fires when every picked one does |
| Mirror | Reflects the picked sample across the axis beside it: one half onto the other, both swapped, or into the shape named for the other side |
| Clear | Empties the offsets of every picked sample |
| Paint | Gives the left mouse button in the viewport to the brush |

The brush sculpts the picked sample (the last one of a picked shape) on the
posed mesh, or paints the weights of one joint, drawn as dots from blue to
red. With several picked it sculpts all of them, as
[above](#several-shapes-at-once), and names the ones it left out. Alt keeps the camera, Ctrl inverts the brush and Esc drops the stroke;
one stroke is one undo step. A press beside the mesh goes to usdview.

The panel's evaluators are its own and compile the rig when the tab is first
shown and again after an edit that adds or removes something: a few seconds
on a character the size of the biped.

### A stroke as a file

**Save stroke** writes the last stroke as JSON: the brush and every pointer
sample, the mesh, the sample or joint, and the controls that were away from
their defaults. **Replay** makes it again, and says whether the mesh stood
where the stroke began and whether the brush did the same, to the bit. The
same without a window, on any stage that has the mesh, after loading
`bin/_env.sh` or `bin\_env.bat`:

```sh
python plugin/shapeEditor/shapeSculptModel.py stage.usda stroke.json out.usda
```

It prints the brush's report, exits with 1 when the result is another one than
was recorded, and writes what was authored to `out.usda` when that is given.
The `stroke` field of the file is the text `benchSculptBrushes` and
`rigexec.sculpt` replay. The mesh itself is not in the file.

`bin/test/run_testusdview_shapes.bat` (or `.sh`) checks the tab in a real
usdview, with mouse events in the viewport.

## Values and structure

An edit of a shape's `offsets` and `pointIndices`, of a
[static weight](../nodes/static_weight.md)'s values, or of a
[skin mover](../nodes/skin_mover.md)'s indices, weights and element size is
taken by a compiled rig as a value: nothing is compiled again, whether or not
the number of points or slots changed. Arrays that have to agree, such as
`rigExec:jointIndices` and `rigExec:jointWeights`, must change in one
`SdfChangeBlock`; the functions here do that. Adding a shape, a sample or a
pose changes the rig and compiles it.

## In C++

| Header | Holds |
| --- | --- |
| [shapeAuthoring.h](../../libs/rigExecAuthoring/shapeAuthoring.h) | Shapes, samples, offsets and combinations |
| [poseAuthoring.h](../../libs/rigExecAuthoring/poseAuthoring.h) | Going to poses and adding them |
| [weightAuthoring.h](../../libs/rigExecAuthoring/weightAuthoring.h) | Weight objects and skin weights |
| [posedShape.h](../../libs/rigExec/api/posedShape.h) | Measure, solve and refine |
| [poseQuery.h](../../libs/rigExec/api/poseQuery.h) | What fires, muting, weights along a pose |
| [poseDriver.h](../../libs/rigExecScene/poseDriver.h) | Where a joint stands from its rest |

The first three only write USD. The others evaluate the character, on their
own evaluator or the caller's, and author nothing.
