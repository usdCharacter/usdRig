---
title: Hanging cables
---

# Hanging cables

Cables, hoses and straps on a machine that moves: plugged in at both ends,
hanging and swinging between, sliding over the parts, not stretching.
[`examples/python/make_hanging_cables.py`](../../examples/python/make_hanging_cables.py)
builds the crane this page describes, and `rig_cables` in it is this recipe.

The cables are simulated as thin **strips**, three points wide, in one mesh.
The round **tubes** that render follow the strips by a wrap. One cloth mover
does all the cables; separate pieces of its mesh do not affect each other.

First carry the machine's parts with their controls, as in
[Rig with an agent](agents.md#a-rig). Then:

## 1. Simulate the strips

```python
cloth = chain.add_cloth_mover("Cables", 1.0, strips + ".points")
cloth.set_rest_shape(strips + ".primvars:rest")
cloth.set_gravity(0, 0, -9.81)       # stage units and up axis
cloth.set_thickness(0.02)            # the thickest cable's radius
cloth.set_collision_depth(0.05)      # 2 to 3 times the thickness
cloth.set_friction(0.1)
cloth.set_bend_compliance(0.001)
cloth.set_substeps(20)              # 10 is enough for short cables
cloth.set_tethers(False)
```

- **Rest shape**: the same strips laid out straight and flat at their real
  length, as a `point3f[]` primvar in the same point order. Without it, the
  drawn loop is what the cable tries to bend back to.
- **Rest length**: a hanging cable settles a few percent longer than its rest.
  Step 6 corrects it.
- **Names**: `rigexec.name_pieces(stage, strips, ["Power", "Signal", "Hose"])`
  puts the cables' names into every report.
- **Tethers off**: a tether ties each point to the nearest pinned point in the
  rest shape, even one on another cable.
- **No attract, default damping**: see the table below.

## 2. Pin both ends

```python
rigexec.pin_to_part(stage, cloth.path, boom_points, boom.path)
rigexec.pin_to_part(stage, cloth.path, stick_points, stick.path)
rigexec.pin_to_part(stage, cloth.path, post_points)      # stays still
```

Pin the last three rows at each end, nine points: one row is a hinge, and the
cable leaves its plug at any angle. Collect all of a part's points, from every
cable, in one call. Which part an end belongs to is the part its plug sits on,
not the nearest pivot.

## 3. Start every frame at one frame

```python
rigexec.start_cloth(stage, cloth.path, first_frame - 48)
```

A cloth mover simulates a window of earlier frames again for each frame it
shows. When the window moves along with the frame, neighbouring frames start
from different places, and a cable that touches something settles differently in
each: it shakes. This starts them all at one frame. Two seconds of lead let the
cables settle from their drawn shape before the first frame shown.

## 4. Let the parts push the cables

```python
rigexec.add_part_collider(stage, cloth.path, "/Crane/Boom", boom.path)
rigexec.add_part_collider(stage, cloth.path, "/Crane/Boom/Stick", stick.path)
rigexec.add_part_collider(stage, cloth.path, "/Crane/Post")     # stays still
rigexec.add_floor_collider(stage, cloth.path)
```

Each call makes a light closed shell round one part that moves with it. Pass
the plugs and sockets the cables sit in as `exclude=[...]`: a shell round a
plug pushes at the cable coming out of it. Make shells for the parts the cables
can reach; fingers and small details cost time and gain nothing.

The first call also gives the cloth soft contact. With the mover's own hard
contact, a point that slips inside a part is put back in one step and keeps
that push as speed, so a cable pressed between two parts shakes.

## 5. Wrap the tubes

```python
rigexec.add_wrap(stage, "/Crane/Rig/Movers/TubeWrap", tubes, strips)
```

Each tube is matched to the strip it runs along, so close cables do not grab
each other's tubes.

## 6. Settle at the drawn length

```python
rigexec.fit_rest(stage, cloth.path)
```

Plays the first frame a few times and scales each cable's rest shape until it
settles at the length it is drawn at, to about 0.1%. Call it last, and again
after changing gravity, substeps or a compliance.

## 7. Check it, then try things

```python
print(rigexec.check(stage, "/Crane/Rig", solid=["/Crane/Boom"],
                    picture="crane.png"))
print(rigexec.try_settings(
    stage, "/Crane/Rig",
    {"compliance": [0.0005, 0.001, 0.003], "collisionDepth": [0.05, 0.08]},
    solid=["/Crane/Boom"], picture="tries.png"))
```

A good result for cables: pins stray by 0, length within a few percent of the
drawn length, worst shake below half an edge, nothing new passing through.
Whatever is left, look it up below and
[try a few values](agents.md#try-several-things-then-choose) for it, together
with one that pulls the other way.

## When it looks wrong

| You see | Usual cause | Change |
|---|---|---|
| Cables stand out in hoops instead of hanging | `inputs:attract` above 0 pulls them toward the shape entering the cloth, which has the ends moved and the middle left behind | `set_attract(0)` |
| Cables hang beside where they are drawn, at the right length | They leave the plug at another angle than drawn | Pin one or two more rows at each end. On a robot arm five rows instead of three took the first frame from 16 mm off to 3 mm. It costs the cable freedom near the plug, so compare the shake and length too |
| Cables shake, most where they touch something | Each frame simulates from its own start | `start_cloth` |
| Still shakes where a cable is pressed between parts | Contact is too stiff | Contact `compliance` 0.002 to 0.003. At 0.01 cables sink into the parts they touch |
| A swing never settles, or stops dead | `inputs:damping` | 2 is a cable in air; above 5 is syrup |
| Cable grows longer when the machine moves fast | Too few solver steps, or it is too short for the pose | Double the substeps, which doubles the time |
| Cable passes through a part | It crossed the collision depth between two steps, or the shell is coarse there | Depth 3 to 4 times the thickness, or more `rings` and `sides` for that part |
| Cable floats off a part | The shell is wider than the part there | More `rings` and `sides`, or split the part |
| Cable jumps at the first frame | It starts inside a shell or has far to fall | Longer lead in `start_cloth`; `exclude` the plug |
| One end lets go or is dragged to another cable | A tether to another cable's pin, or an end that is not pinned | `set_tethers(False)`; `explain` counts the pinned ends |
| Tubes shear or pinch | The strip under them does | Fix the strip first; the wrap only follows |

## What it costs

With the fixed start of step 3, a new frame solves one frame of simulation, and
scrubbing back to a frame already played solves none. The first frame you ask
for solves everything before it, so ask for frames in order. The cost follows
points times substeps, plus the shell faces near the cables. Soft contact uses
the CPU solver. On a two-core machine the crane's 330 points take 4 ms a frame
with 20 substeps, and a robot arm's 1,900 points with four shells 12 ms with 10.
