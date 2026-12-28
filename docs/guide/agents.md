---
title: Rig with an agent
---

# Rig with an agent

One page for a program, or a person, writing a rig in Python. It covers what
most rigs need; the [node pages](../index.md) have every parameter.
[Hanging cables](hanging-cables.md) is the recipe for cables, straps and hoses.

## Quick start without building OpenUSD

Download a `usdRig-headless-*` archive from
[GitHub Releases](https://github.com/usdCharacter/usdRig/releases) (latest
stable or the rolling `nightly` prerelease from `main`), extract it, and run
the bundled `usdRig` launcher directly — no OpenUSD, Python, Qt, or GPU setup
is needed:

```sh
./usdRig --usdRig-check
./usdRig explain rig.usda
./usdRig check rig.usda --solid /Robot/Arm --picture sheet.png
./usdRig --usdRig-python my_rig_builder.py
./usdRig --usdRig-tool rigExecBake rig.usda -o rig.rigexec
```

## The model in five lines

- A rig is a `RigExecRoot` prim. Everything under it is data on the stage.
- **Controls** hold the animated values (**avars**: `avars:tx ty tz rx ry rz
  sx sy sz`), rotations in degrees about the control's own axes.
- **Movers** change things: a mesh's `points`, or the frame of an `Xform`.
- Several movers on one target run in a chain, **bottom sibling first**: the
  one you add last runs first.
- Another mover's or control's result is read at a **phase**. Use `"final"`
  for "after everything has moved it"; the default, `"base"`, is before.

## A rig

```python
import rigexec
from pxr import Usd, UsdGeom

rigexec.load_schema_plugin()   # a release bundle has done this already
stage = Usd.Stage.CreateNew("rig.usda")
stage.GetRootLayer().subLayerPaths.append("model.usda")

rig = rigexec.Builder.create(stage, "/Robot/Rig", "Robot")

# Matrices are 16 numbers, row by row, translation last (USD's order).
# A control's rest is relative to its parent control.
arm = rig.add_control("Arm", [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,1.4,1])
hand = rig.add_control("Hand", [1,0,0,0, 0,1,0,0, 0,0,1,0, 0.8,0,0,1],
                       parent=arm.path)

chain = rig.new_mover_chain("Movers")
# Rigid parts: move the part's Xform with its control. Name each part, also
# the ones nested under another: each goes where its own control puts it.
chain.add_matrix_mover("ArmCarry", arm.path, None, "/Robot/Arm",
                       read_phase="final")
chain.add_matrix_mover("HandCarry", hand.path, None, "/Robot/Arm/Hand",
                       read_phase="final")

stage.GetAttributeAtPath(arm.path + ".avars:ry").Set(30.0, 24)
stage.GetRootLayer().Save()
```

To take a control's rest from the model, use
`UsdGeom.XformCache().GetLocalToWorldTransform(prim)`, multiplied by the
parent's inverse for a child control, and flatten it row by row.

## One call for each of these

| Job | Call |
|---|---|
| Weight a mesh to joints from its shape | `rigexec.generate_skin_weights(...)` |
| Make a detailed mesh follow a simple one, such as tubes following strips | `rigexec.add_wrap(stage, path, target, driver)` |
| Fix some cloth points to a control, or to a part that stays still | `rigexec.pin_to_part(stage, cloth, points, control)` |
| Make a moving part something cloth collides with | `rigexec.add_part_collider(stage, cloth, part, control)` |
| Put a floor under cloth | `rigexec.add_floor_collider(stage, cloth, height)` |
| Give every frame's simulation the same start | `rigexec.start_cloth(stage, cloth, frame)` |
| Make cables settle at the length they are drawn at | `rigexec.fit_rest(stage, cloth)` |
| Name the cables, for every report and picture | `rigexec.name_pieces(stage, mesh, names)` |
| Play several settings and compare them | `rigexec.try_settings(stage, rig, {...})` |
| See the rig without a viewer | `rigexec.picture(stage, rig, "sheet.png")` |
| Read a mesh's world-space points at a pose | `rigexec.posed_points(stage, pose, mesh)` |

`help(rigexec.add_wrap)` and the others say what each argument does. They need
numpy.

## Look before you change

```python
rig = rigexec.Rig(stage, "/Robot/Rig")
rig.compile()                  # raises on a misspelled property
pose = rig.evaluate(24.0)
print(rigexec.explain(stage, "/Robot/Rig"))
print(rigexec.check(stage, "/Robot/Rig", solid=["/Robot/Arm"]))
```

or `python -m rigexec explain rig.usda` and `python -m rigexec check rig.usda
--solid /Robot/Arm`.

- **`explain`** takes about a second. It lists what is animated, every mover in
  the order it runs, what it reads and moves, the settings in effect, and the
  problems: operations that were set aside and do not run, misspelled names,
  settings that lead to known trouble. Run it first when something looks wrong.
- **`check`** plays the rig and prints a line for every separate piece of the
  cloth: how far its first frame is from the drawn shape, its length, its worst
  shake and at which frame, where it passes through the `solid` meshes. Its
  "Look at" list names the usual fix. `picture="sheet.png"` draws frames from
  the same play, with red marks where cloth passes through something.
- **`picture`** draws any frames, from `view="front"`, `"back"`, `"top"` or any
  angle. `look_at="/Robot/Arm/Hand"`, or a cable's name, follows it close up.
  It needs no GPU or window.

## Try several things, then choose

A cloth with a fixed start plays in seconds: about ten for 150 frames of 2,000
points on two cores, measuring included. So do not reason out the one right
value. Try three or four, look, and try again around the best:

```python
tries = rigexec.try_settings(
    stage, "/Robot/Rig",
    {"compliance": [0.001, 0.003], "collisionDepth": [0.04, 0.06]},
    solid=["/Robot/Arm"], picture="tries.png")
print(tries)                   # a table, best first
print(tries.find(2).report)    # one try, cable by cable
tries.keep(2)                  # or keep() for the best; then save the layer
```

or `python -m rigexec try rig.usda --set compliance=0.001,0.003
--solid /Robot/Arm --picture tries.png --keep best`.

- A dict gives every combination. A list gives just the tries in it:
  `[{"damping": 4}, {"damping": 4, "substeps": 20}]`.
- One of them may be a function that changes the stage it is given, or that
  builds and returns another. So write the rig as `build(...)` with arguments
  for what you are unsure of, and compare whole builds:
  `[("five rows", lambda stage: build(rows=5)), ("fine shells", finer)]`.
- Each try has its own scratch layer. A bad one leaves nothing in the rig, and
  one that fails is a line in the table.
- The rig as it is is always number 0. If nothing beats it, change something
  else: a different setting, or how the rig is built.
- Read the columns, not only the order. Fixing one thing often costs another:
  softer contact shakes less and sinks in further.
- Settings that belong together go in one try. More substeps or a softer cable
  settle at another length, so that try is a function that sets it and then
  calls `fit_rest`.
- A setting that changes nothing says so.
- Change a rough rig early. Get the whole rig playing with first guesses, look
  at a picture, and let the tries show what matters before refining any part.
  Two or three rounds of four to six tries usually settle it. Stop when a round
  no longer moves the columns.
- Rank anything else, with or without cloth, by passing
  `score=function(stage, report)`, lower being better.

A rig is done when `explain` finds no problems, `check` has nothing under "Look
at" that a round of tries improves, and a picture looks right. Measuring those
again by hand finds nothing new.

## Mistakes that cost the most time

- **A mover seems to do nothing.** `explain` says if it was set aside, and why.
  `evaluate` does not fail for it.
- **A part follows the wrong pose, or lags.** Its mover reads its control at
  `"base"`. Use `read_phase="final"`.
- **Cloth ignores a collider.** The collider hangs under a transform the rig
  moves. Use `add_part_collider`.
- **Two movers seem to run in the wrong order.** Add the one that should run
  first last, or see the order in `explain`.
- **Everything is a hundred times too strong or weak.** Cloth's gravity,
  thickness and collision depth default to centimetres. Set all three for a
  model in metres.
