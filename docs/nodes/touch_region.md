# ![Touch Region](../../icons/touch_region.png) Touch Region

*A named set of mesh faces that selects the control posing them.*

| | |
|---|---|
| **Node type** | `RigExecTouchRegion` |
| **Example** | [touch_region.usda](../examples/touch_region.usda) |

On this page:

- [Overview](#overview)
- [How it works](#how-it-works)
- [Wiring](#wiring)
- [Parameters](#parameters)
- [Example](#example)
- [Tips](#tips)
- [See also](#see-also)

## Overview

A touch region is the annotation that makes a character
clickable: a named set of face indices on one mesh, plus the control a click
inside that set should select. Touch a shoulder in the viewport and the
shoulder's control is selected, with no picker window and no knowledge of where
the rig parked its controls. Regions are *not* `GeomSubset`s — hdSt collects
every face subset under a mesh whatever its `familyName`, so touch sets living
there would collide with the material-bind sets sharing the same faces
(schema.usda:4503-4507); they sit in their own `RigExecTouchRegions` scope
instead, found by type rather than by position.

One named touch set: the faces it owns, the control a click
inside it selects, and what a drag on it does.

A RigExecTouchDrag child gives the region a drag of its own: press the
skin and pull, and the avars it names move, with no control selected and
no gizmo. A region may have several, one for each way it can be pulled,
and one with drags needs no control.

## How it works

Nothing about a touch region runs in an evaluation
phase — the rig evaluator never reads a `rigExec:touch:*` token at all (no
match for `rigExec:touch` anywhere under `libs/rigExec/`), so a region adds no
compile record, no step and no cost to a pose. It is read once at *attach* time
by the TouchPose viewport tool, which finds every `RigExecTouchRegions` scope by
type, filters them by the mesh they name, opens one of them as the live
layer, and reads each typed `RigExecTouchRegion` child in namespace order
(touchPoseModel.py:74-130, 321-358). From those it builds a flat
face → region-index array — `-1` for unpainted skin — and hands it to the
native mesh once (touchPoseModel.py:254-278); a pick is then a BVH ray cast to a
face plus one array index, and the first target of `rigExec:touch:control`
becomes the prim the selection is replaced with (touchPoseModel.py:343-344,
touchPoseUI.py:1543-1610). The
region writes nothing to the stage: the highlight is a Storm shader tint fed by
two synthetic primvars, `rigExecTouchRegion` (face → slot) and
`rigExecTouchTable` (slot → colour), added by a scene-index filter
(touchPoseHighlight.h:3-25).

## Wiring

| Relationship | Points to | Required |
|---|---|---|
| `rigExec:touch:faces` | Face indices on the mesh named by the parent scope's `rigExec:touch:mesh`. Indices outside the mesh's face range are dropped silently. | no |
| `rigExec:touch:control` | The prim a click inside this region selects. Only the first target is used; unauthored means the region is skipped by the default reader. | no |
| (parent scope) | A `RigExecTouchRegions` prim, which names the mesh and holds the shared palette. Regions are only found as its children. | yes |
| (children) | `RigExecTouchDrag` prims, one for each way the skin can be pulled, naming the avars the pull moves. See [Touch drags](../specs/touch-drags.md). | no |

## Parameters

### Touch drag (per child prim)

#### `rigExec:touch:space`

*Type:* `uniform token`. *Default:* `"surface"`.

Valid values: `surface`, `frame`, `screen`.

What rigExec:touch:direction is measured in.

surface: the skin at the pressed point. Y runs up the skin, along the
guide:source axis named by rigExec:touch:up, and X runs to the right
of someone facing the skin. The same pull does the same thing from
any camera, in front of the character or behind it.

frame: the guide:source frame's own axes. Only the part of the axis
seen by the camera counts, so pulling along an axis that points at
the camera does nothing. Several frame drags on one region share a
pull, so that together they keep the skin under the pointer.

screen: the viewport, X right and Y up, wherever the camera is.

#### `rigExec:touch:direction`

*Type:* `uniform double3`. *Default:* `(1, 0, 0)`.

Which way the pointer moves to raise the drag's value, in
rigExec:touch:space. Its length is ignored. Z is read only in frame
space. The opposite way lowers the value.

#### `rigExec:touch:travel`

*Type:* `uniform double`. *Default:* `0`.

How far the pointer moves along the skin to take the value
across the whole of rigExec:widget:range, in the units of the mesh
named by the region's scope. slideDelta reads it, so a drag that uses
slideDelta needs one above zero.

angleDelta does not read it. It turns the avar by the angle the same
pull would turn the pressed point about guide:source, so the skin
keeps up with the pointer. Skin right at the joint turns it no faster
than skin about a third of the way out.

#### `guide:source`

*Relationship.*

The control or joint whose evaluated frame the drag is
measured in: its axes give frame space and the up of surface space,
and its origin is the pivot angleDelta turns about. With no target the
world's axes are used, and angleDelta has no pivot and cannot run.

#### `rigExec:touch:up`

*Type:* `uniform token`. *Default:* `"Y"`.

Valid values: `X`, `Y`, `Z`, `-X`, `-Y`, `-Z`.

The axis of the guide:source frame that runs up the skin in
surface space. With no guide:source it is an axis of the world.
Where the skin faces along that axis, as on the top of a head, up is
the viewport's.

### Region scope

#### `rigExec:touch:mesh`

*Relationship.*

The UsdGeomMesh whose faces these regions index.

#### `rigExec:touch:palette`

*Type:* `uniform color3f[]`. *Default:* `[]`.

One ramp shared by every region, indexed by each
region's rigExec:touch:hilight. On the scope rather than per
region: the overlay needs the whole ramp in a single read.

#### `rigExec:touch:alpha`

*Type:* `uniform float`. *Default:* `1`.

Opacity the overlay draws the regions at.

#### `rigExec:touch:leadColor`

*Type:* `uniform color3f`. *Default:* `(0.054, 0.42, 0.187)`.

Colour of the lead selected region, the one whose
control was picked last.

#### `rigExec:touch:selectedColor`

*Type:* `uniform color3f`. *Default:* `(0.277, 0.277, 0.277)`.

Colour of the other selected regions.

#### `rigExec:touch:layerName`

*Type:* `uniform token`. *Default:* `""`.

This scope's name as a LAYER, for the editor's switch.
Empty falls back to the prim's own name.

One scope is one layer: a mesh may carry several, each with its
own regions, its own palette and its own paint, and exactly one
of them is live at a time. That is what lets a body set and a
face set annotate the same mesh without fighting over faces --
the face -> region table is one to one WITHIN a layer, and
carries no obligation across them.

Note what this is NOT: it is not a USD layer. A touch layer is a
prim, composed like any other, and a stage's sublayers can each
contribute one.

#### `rigExec:touch:layerOrder`

*Type:* `uniform int`. *Default:* `0`.

Where this layer sits in the editor's list, and which
one opens live: the lowest order wins. Ties break on the layer
name, so the order is total and an unordered file still opens
the same way twice.

### Node parameters

#### `rigExec:touch:faces`

*Type:* `uniform int[]`. *Default:* `[]`.

Face indices on the mesh named by the parent's
rigExec:touch:mesh. Face indices, not vertex indices: a pick
resolves to a face and this is the set it is looked up in.

#### `rigExec:touch:elementType`

*Type:* `uniform token`. *Default:* `"face"`.

Valid values: `face`.

What rigExec:touch:faces indexes. Only `face` today;
the token is here so a point or edge set does not need a second
attribute when one is wanted.

#### `rigExec:touch:color`

*Type:* `uniform color3f`. *Default:* `(1, 0.6, 0)`.

The region's own colour, which edit mode draws every
region in at once.

#### `rigExec:touch:hilight`

*Type:* `uniform int`. *Default:* `0`.

Index into the parent's rigExec:touch:palette: the
colour this region is drawn in while hovered.

#### `rigExec:touch:control`

*Relationship.*

The control a click in this region selects. Unauthored,
TouchPose skips the region when it selects: its faces read as
unpainted skin, where a plain click clears the selection. Dragging
does not read it.

## Example

A two-segment limb, twelve quads of skin, painted into two
regions: `Upper` owns the six faces over the first bone and selects the Upper
control, `Fore` owns the six over the second and selects the Fore control. The
FK chain folds the limb and unfolds it over frames 1001-1016, and the regions
follow the deformation for free because they index faces, not points.

Open it live with:

```bat
bin\launch_usdview.bat docs\examples\touch_region.usda
```

## Tips

- Regions must not overlap: the face → region table is built by assignment, so a face claimed twice ends up owned by whichever region comes LAST in namespace order (touchPoseModel.py:261).
- `rigExec:touch:elementType` only allows `face` today, and nothing reads it yet — the exporter writes it and the reader ignores it. It is there so a point or edge set does not need a second attribute later.
- A region binds by path, not by type: the picker just resolves the target and selects it, so an unfinished paint can point at a joint, a solver, anything — but a region with no target is dropped, not drawn inert, unless the host asks for `require_control=False`.

## See also

- [Touch Regions](touch_regions.md)
- [Control](control.md)
- [Matrix Mover](matrix_mover.md)

---

[UsdRig](../index.md)
