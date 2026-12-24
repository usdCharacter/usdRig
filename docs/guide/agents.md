---
title: Rig with an agent
---

# Rig with an agent

One page for a program, or a person, writing a rig in Python. It covers what
most rigs need; the [node pages](../index.md) have every parameter.
[Hanging cables](hanging-cables.md) is the recipe for cables, straps and hoses.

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
- **`check`** plays sampled frames and measures pins that drift, pieces that
  stretch or shake, cloth inside colliders or passing through meshes, and how
  much a wrapped mesh deforms. Its "Look at" list names the usual fix. Give it
  `samples=4` while you are still changing things.

A rig is done when `explain` finds no problems, `check` has nothing under "Look
at", and one rendered pose looks right. Measuring those again by hand finds
nothing new.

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
