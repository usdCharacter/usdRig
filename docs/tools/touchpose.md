---
title: TouchPose
---

# TouchPose

Touch the character to pose it. Hover the skin and the painted region under the
cursor lights up; pull, and the character follows. Click without pulling, and that
region's control becomes the selection.

Open **RigExec ▸ Animation Editors ▸ TouchPose** and tick *Touch the
character to pose it* (or press ++t++ in the panel).

<figure markdown>
![The biped with a TouchPose region lit on its skin](../images/site/touchpose.png)
<figcaption>Regions light up on the deforming skin itself; nothing is added to
the stage.</figcaption>
</figure>

## Selecting

The rules are the Control Picker's, to the letter.

| Gesture | Does |
|---|---|
| Click a region | Select its control, replacing the selection. |
| ++shift++ + click | Add or remove. |
| ++ctrl++ + click | Remove. |
| ++shift++ + drag | Box-select: add or remove every region the box touches, plus any control it covers. |
| ++ctrl++ + drag | Box-select, and remove. |
| Drag from skin that describes no drag | Box-select, replacing the selection. |
| Click the skin off every region | Clear the selection (with no modifier). |
| Click away from the character | Left to usdview: the camera, the gizmo and normal picking still work. |
| Right-click a region | The [marking menu](marking-menu.md), for that region's control. |
{ .rx-keys }

While TouchPose is on, the character's mesh is not selectable: a click on the
skin belongs to TouchPose. Skin behind another mesh (a prop, hair, a hand held up
to the face) is hidden: it does not light, paint or box-select, and a click
there selects nothing rather than the mesh in front. Turn TouchPose off to
select that mesh. TouchPose stands down while a gizmo drag or a scrub
is in progress, and comes back when it ends.

## Dragging the skin

Press a region and pull, and the character follows: no control is selected and
no gizmo is needed. What a pull does is described on the region itself, by
[touch drag](../specs/touch-drags.md) prims. A character whose regions describe
none is selected by a drag as well as a click.

The region under the pointer lights up, and stays lit while you hold it. Nothing
else is drawn over the view.

| Gesture | Does |
|---|---|
| Drag a region | Move the avars it describes, from any camera. |
| ++shift++ while dragging | Slow down, from there on. |
| ++esc++ while dragging | Put the pose back. |
| Drag a gizmo handle drawn over the skin | The gizmo, as always. |
| ++alt++ + drag | The camera, as always. |
{ .rx-keys }

The region you pressed keeps the drag until you let go. Letting go writes one
edit, a key or a default as the [gizmo's toolbar](../specs/viewport-gizmos.md) is set, and one undo
step takes it back. The selection stays as it was.

A pen drags like a mouse, and so does one finger on a touchscreen, with a little
more travel before a press becomes a drag.

## Painting regions

Regions are authored by painting. With **Paint** on (++p++ in the panel), a
drag gives the faces under the brush to the region selected in the panel's
list, and ++shift++ + drag takes them away. Painting edits the regions in
memory; **Save regions** (++ctrl+s++) writes the touch layer beside the rig,
never the rig itself.

| Key (in the panel) | Does |
|---|---|
| ++t++ | Turn TouchPose on or off |
| ++p++ | Turn painting on or off |
| ++ctrl+a++ | Select every region's control |
| ++ctrl+shift+a++ | Clear the selection |
| ++ctrl+i++ | Invert the selection |
| ++ctrl+s++ | Save the regions |
{ .rx-keys }

The panel also sets the highlight's **opacity** and the colours of the
**lead** (last selected) and **selected** regions.

## How it stays fast

The pick is a bounding-volume tree over the *posed* triangles, refit in
parallel when the rig publishes a new pose, so a ray costs microseconds. The
highlight is a shader on the skin's own material, fed a per-face region id and
a small colour table: hovering uploads one value, and nothing is authored on
the stage.

## Authoring regions as data

Regions are [`RigExecTouchRegions`](../nodes/touch_regions.md) and
[`RigExecTouchRegion`](../nodes/touch_region.md) prims, composed into the
stage beside the rig the way a picker is. The [drags](../specs/touch-drags.md)
are children of the regions.
