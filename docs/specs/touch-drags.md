# Touch drags

Press on the character and pull, and it moves. A `RigExecTouchDrag` prim under a
[touch region](../nodes/touch_region.md) says what pulling that patch of skin
does: which way it can be pulled, and which avars the pull moves. No control is
selected and no gizmo is drawn.

It is a [viewport widget](viewport-widgets.md) whose handle is the skin itself.
The same `RigExecWidgetAPI` says what it drives and how far, with the same
names, meanings and callback ops, so there is one way to describe a drag in a
rig.

**Status.** usdview's TouchPose has it, in its *No manip* mode, which is the one
it comes on in. See [Dragging the skin](../tools/touchpose.md#dragging-the-skin).

## A region that turns the jaw

```
def RigExecTouchRegion "M_Jaw_touch"
{
    uniform int[] rigExec:touch:faces = [...]

    def RigExecTouchDrag "Open"
    {
        uniform double3 rigExec:touch:direction = (0, -1, 0)
        rel guide:source = </Biped/Rig/.../M_Jaw>
        rel rigExec:widget:drives = </Biped/Rig/.../M_Jaw.avars:rx>
        uniform double2[] rigExec:widget:driveRanges = [(-5, 30)]
        rel rigExec:widget:callbacks = </Biped/Rig/TouchPose/DragCallbacks/Bend>
    }
}
```

Pull the chin down and `rx` rises, up to 30 degrees, with the skin under the
pointer.

The region is the handle. Each `RigExecTouchDrag` under it is one way to pull
it. The biped's jaw has a second, across, for sliding it sideways. Two together
read both parts of a diagonal pull at once. Where two drags of a region move the
same avar, their changes add.

| Question | Where the answer is |
| --- | --- |
| Which skin takes hold | The region's `rigExec:touch:faces` |
| Which way raises the value | `rigExec:touch:direction`, measured in `rigExec:touch:space` |
| Which way is up on the skin | `rigExec:touch:up`, an axis of the `guide:source` frame |
| How far a full pull is | `rigExec:touch:travel`, in the mesh's units, for `slideDelta` |
| What turns | `guide:source`, whose origin is the pivot for `angleDelta` |
| What moves | `rigExec:widget:drives`, avars in order |
| How far each avar goes | `rigExec:widget:driveRanges`, or the avar's own `limits` |
| The drag's own value and where it rests | `rigExec:widget:range` and `rigExec:widget:default` |
| How the pull becomes values | `rigExec:widget:callbacks` |

As with any widget, the composed stage is the whole contract. A host does not
ask which layer or arc brought a drag.

## Where x and y point

`rigExec:touch:space` says what the direction is measured in.

**`surface`**, the default, is the skin under the pointer. Y runs up the skin
along the source's `up` axis, and X runs to the right of whoever is facing that
skin. The pointer's motion is taken back through the camera onto the skin, so a
pull that follows the skin for one unit counts as one unit from any camera. On
the character's back, right is still the viewer's right.

**`frame`** is the axes of the `guide:source`. Use it for a limb, where pulling
the front or the back of the arm the same way should do the same thing. Several
frame drags on one region share the pull so that the skin stays under the
pointer. A drag along each of X, Y and Z moves a hand in the plane of the screen
from any camera.

**`screen`** is the viewport. The same motion does the same thing whatever is
under the pointer, and changes meaning as the camera orbits.

Skin seen nearly edge on would need an endless pull or give an endless one. Below
about a third of its face-on size the gain is eased off, so a drag there is slow
to respond and never leaps. Where the skin faces along `up`, as on the crown of
the head, up is the viewport's.

The frames are taken at the press and kept until the release. A pull goes the
same way however far the skin has moved under the pointer.

## What the pull does

The ops are the [widgets' own](viewport-widgets.md#callbacks).

| Reading | For | The avar gets |
| --- | --- | --- |
| `angleDelta` | A joint that turns under the skin | The angle the pull would turn the pressed point about `guide:source`. The skin keeps up with the pointer. Right at the joint, within about a third of the region's reach, it turns no faster than it does there |
| `slideDelta` | A translation, a blend shape, a twist | The share of `travel` that was pulled, over the avar's range |
| `reset` | A click, or a drag that puts things back | Its resting value |

`ramp`, `snap` and `clamp` follow a reading as they do on a widget. `grabPoint`
solves for a drawn handle and `falloff` spreads from one, and a touch drag has
none, so neither can run here. An op that a host does not know makes the
callback dead, never half of one.

A translation avar whose `travel` equals the width of its range moves the control
as far as the pointer went.

### Opposite avars on one drag

Blend shapes usually come in pairs that each run from 0 to 1. Give the drag a
range through zero and each avar a range that runs past its own limit:

```
def RigExecTouchDrag "Up"
{
    uniform double3 rigExec:touch:direction = (0, 1, 0)
    uniform double rigExec:touch:travel = 4
    rel rigExec:widget:drives = [<Face.avars:smile>, <Face.avars:frown>]
    uniform double2 rigExec:widget:range = (-1, 1)
    uniform double rigExec:widget:default = 0
    uniform double2[] rigExec:widget:driveRanges = [(-1, 1), (1, -1)]
}
```

Pulling up raises `smile` and pulling down raises `frown`. An avar resting on its
limit waits there while the other moves, so a pull down from a smile takes the
smile away first and then starts the frown. This needs `clamp`.

## One gesture

- **The pressed region keeps the drag** until the release, whatever the pointer
  passes over.
- **The avars are worked out from the press**, never from the last sample. Pull
  out and back and the pose is where it was.
- **Nothing is written while the button is down.** The pose is previewed the way
  the gizmo previews, over the authored value. The release writes one edit: a
  key or a default, whichever the gizmo toolbar is set to, and one undo step.
- ++shift++ slows what follows to a fifth. ++esc++ drops the drag.
- **A pull never touches the selection.** Only a press that goes nowhere can: it
  is a click, and does what a click on that region did before it had any drags. In
  TouchPose that selects the region's control. A region with a `click` callback
  runs that instead.

A drag is dead, and says why, when it drives nothing, when a target is missing or
is not an avar of a control or joint on the same rig, when a mover writes the
avar, or when its callbacks cannot run.

## What a host shows

Hovering skin that can be pulled lights its region, and the region stays lit
while it is held. That is all a host shows: no arrows, names, values or handles
over the view. The character moving is the feedback.

### No manip, and Manip

A host that also has gizmos offers both ways to pose, and starts in the first:

| | No manip, the default | Manip |
| --- | --- | --- |
| Pull a region | Poses it | Draws a selection box |
| Click a region | Selects its control, with no gizmo | Selects its control, with its gizmo |

**The gizmo stays away only where the skin takes its place.** That is a selection
made on the character, every control of which has a region that can be pulled. A
control chosen in a picker or an outliner was asked for by itself, and has its
gizmo in either mode.

**A region with no drag that can run** has only its control, so in No manip it
behaves as it does in Manip. A rig can describe drags for some of its regions and
not others.

**Changing the mode keeps the selection.** Going to Manip puts the gizmo on it.
Coming back takes it off again, unless the selection holds a control that no skin
can pull. The choice belongs in the host's own controls and not over the view. A
pull still held when the mode changes is dropped.

What is drawn over the skin comes first. A press on a gizmo handle or a picker
belongs to it, or a selected control's handles could not be used over the body.

## Authoring

Keep a character's drags in a layer of their own, as `over`s on its regions. The
biped does this in `examples/biped/Biped_touch_drags.usda`. Repainting the
regions then never touches the drags. Saving regions from the TouchPose panel
also keeps any drags authored in the same file.

A region with a drag needs no `rigExec:touch:control`. Without one it is
draggable and a click on it does nothing, and in Manip it is not there at all.
With both, a pull poses and a click selects.

RigExec evaluates none of this. The engine sees avars change and nothing else.
