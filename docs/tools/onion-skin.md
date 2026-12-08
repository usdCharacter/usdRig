---
title: Onion skin
---

# Onion skin

Onion skinning draws the rig's geometry at the frames around the current
one as tinted, see-through ghosts, so you can judge spacing and arcs without
scrubbing. It is off until you turn it on.

The onion skin button at the end of the viewport toolbar, or
**RigExec ▸ Viewport ▸ Onion Skin**, switches the ghosts on and off.
Right-click the button, or choose **RigExec ▸ Viewport ▸ Onion Skin
Settings...**, for the options:

| Option | What it does |
|---|---|
| **Show ghosts** | The same switch as the menu item. |
| **Frames before** | How many ghosts to draw behind the current frame, 0 to 10. Press in the field and drag left or right to change it, as in the node graph (Shift x10, Ctrl x0.1, Escape puts it back). |
| **Frames after** | How many ghosts to draw ahead of it, 0 to 10. Drags like **Frames before**. |
| **Frame step** | The spacing between ghosts in frames, 1 to 10. A step of 2 with 3 frames before draws frames -2, -4 and -6. Drags like **Frames before**. |
| **Opacity** | How solid the nearest ghost is. Ghosts farther from the current frame fade toward clear. |
| **Before color**, **After color** | The tint of past and future ghosts. |
| **Hide during playback** | Drops the ghosts while usdview plays and brings them back when it stops. Off by default, so ghosts play along. |

The settings last for the session and write nothing to the stage.

## What gets a ghost

Every mesh a rig moves: one whose points the rig deforms, and one that rides
a transform the rig drives. Geometry the rig does not touch gets none. A
ghost keeps its mesh's visibility and purpose, so hiding a mesh or turning
off its purpose hides its ghosts. Clicking a ghost selects its mesh.

A ghost appears once its frame is in the frame cache. After a scrub the
ghosts of frames not cached yet are hidden for a moment while the
background workers evaluate them, then drawn. After an edit each ghost keeps
showing its old pose until its new one is ready.

Ghosts follow a drag while it is in flight:

- a gizmo drag, keyed the way the release will key it: a new or updated key
  on the current frame of a curve, a new sample on a sampled channel, or one
  value everywhere on an unanimated one;
- a key or tangent drag in the graph editor, from the curve being shaped.

An avar keyed through [animation layers](anim-layers.md) is predicted the
way the release keys it: the key lands on the layer the release picks, and
the ghosts show the layers blended with it.

Each update evaluates the ghost frames on the UI thread. They follow every
mouse move while that takes under 8 ms, and at most every 50 ms after that,
so many ghosts on a heavy rig update less often during a drag.

## Limits

- Meshes deformed on the GPU (`RIGEXEC_GPU_DEFORM=shader`) have no ghosts.
- A rig that cannot warm in the background fills its ghosts one frame per
  idle tick. See [frames on demand](../specs/frames-on-demand.md#limits).

## Checking it

`bin/test/run_testusdview_onion_skin.sh` (or `.bat`) opens
`examples/ArmShotAnim.usda`, turns the ghosts on and compares viewport
pictures. Set `RIGEXEC_ONION_SKIN_KEEP` to a directory to keep them.

## For hosts

Ghosts are Hydra mesh prims named `rigOnionSkin_b<N>` and
`rigOnionSkin_a<N>` under their mesh, added by a scene index after the
results scene index. They read the rig's outputs at a frame offset through
[frames on demand](../specs/frames-on-demand.md), so they never evaluate on a
render thread. A host sets the options with
`RigExecImaging_SetOnionSkinForStage` and keeps servicing frame demand.
