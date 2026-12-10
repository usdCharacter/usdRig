---
title: Onion skin
---

# Onion skin

Onion skinning draws animated geometry at the frames around the current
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
| **Show motion trails** | Draws the path of each selected control over the same frames. See [Motion trails](#motion-trails). Works with the ghosts on or off. |
| **Trails span the whole timeline** | Draws the trails from the first frame of the playback range to the last instead of over the ghost frames. |

The settings last for the session and write nothing to the stage.

## What gets a ghost

Every mesh a rig moves: one whose points the rig deforms, and one that rides
a transform the rig drives. Geometry outside a rig gets ghosts too when it
is animated in USD: a mesh, curve, points or implicit shape (cube, sphere and
the like) whose points or transform, or an ancestor's transform, has time
samples or a spline. The stage needs no rig for these. Geometry nothing
animates gets none. A ghost keeps its prim's visibility and purpose, so
hiding a prim or turning off its purpose hides its ghosts. Clicking a ghost
selects its prim.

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

## Motion trails

With **Show motion trails** on, each selected control (up to 16) draws the
path its pivot takes from the first ghost frame to the last. The line has a
dot on every frame and a larger dot on every key. Past frames use the before
color and future frames the after color, and both fade with distance the way
the ghosts do: the nearest ghost frame has the ghosts' opacity, and the
current frame, drawn white, is solid. A wide range is drawn at whole steps
of the frame step, at most 96 points per trail.

With **Trails span the whole timeline** on, each trail runs over the whole
playback range. The fade then stretches to the ends of the range: the
nearest step still has the ghosts' opacity and the ends are the faintest.
A trail still keeps a dot on every key inside the range.

A control's trail reads the evaluated control frames, so a control a solver
or constraint moves shows where the rig puts it. Frames not cached yet are
filled in by the background workers, as the ghosts are.

You can edit other frames from the trail without moving the time:

- **Click a dot** to move the gizmo to that frame. A gizmo drag then keys
  that frame, and the viewport shows the current frame as the new key will
  leave it. A yellow ring marks that frame on the trail. Click the white dot,
  change the time or change the selection to bring the gizmo back to the
  current frame.
- **Drag a dot** to move the control at that frame in the camera plane. A
  dot without a key gets one when you release. The ghosts and the trail
  follow the drag, and the edit is one undo step.

During a drag a trail is evaluated at up to 24 frames and drawn through
them. The rest fill in after the release.

### Tangents

The selected key (the clicked dot, or the current frame when it is a key)
shows tangent handles: a square on each side, at a third of the way to the
neighbouring key along the path's direction there. Solid squares mean the
two tangents move together; hollow squares mean they are broken.

- **Drag a handle** to change the key's tangents in the camera plane. The
  drag edits the control's `avars:tx`, `avars:ty` and `avars:tz`
  curves through how the rig maps them to world space. A unified key turns
  both sides; a broken key turns only the side you drag. The ghosts and
  the trail follow the drag, and the release is one undo step.
- With the cursor over the viewport, these keys act on every keyed curve
  of the selected controls at the selected key:

| Key | Tangent |
|---|---|
| **1** | Auto |
| **2** | Spline |
| **3** | Linear |
| **4** | Flat |
| **5** | Step |
| **T** | Break the tangents, or unify them when they are broken |

The keys do nothing unless **Show motion trails** is on and a selected
control has a key at that frame. A handle on a nearly flat tangent is drawn
at a short fixed length so it can still be grabbed. On a control with
[animation layers](anim-layers.md), a handle edits the active layer's curve
and shows the blended path's slope, so the handle stays on the path the
layers produce. A channel animated by time samples has no handle.

## Limits

- Meshes deformed on the GPU (`RIGEXEC_GPU_DEFORM=shader`) have no ghosts.
- An implicit shape's ghosts keep its current size: only its transform is
  read at the ghost's frame.
- A rig that cannot warm in the background fills its ghosts one frame per
  idle tick. See [frames on demand](../specs/frames-on-demand.md#limits).

## Checking it

`bin/test/run_testusdview_onion_skin.sh` (or `.bat`) opens
`examples/ArmShotAnim.usda`, turns the ghosts on and compares viewport
pictures. Set `RIGEXEC_ONION_SKIN_KEEP` to a directory to keep them.

## For hosts

Ghosts are Hydra prims of their source's type named `rigOnionSkin_b<N>` and
`rigOnionSkin_a<N>` under their source prim, added by
`RigExecOnionSkinSceneIndex` (`libs/rigExecImaging/onionSkinSceneIndex.h`)
after the results scene index. A rig's ghosts read its outputs at a frame offset
through [frames on demand](../specs/frames-on-demand.md), so they never
evaluate on a render thread. Other ghosts read the upstream scene index's
values at the offset, with the transform composed from the prim's ancestors. A host sets the options with
`RigExecImaging_SetOnionSkinForStage` and keeps servicing frame demand.
Trails read control frames at other times with
`RigExecImaging_GetControlFramesForStage`, which marks each answer fresh,
superseded or missing and asks for the missing frames.
