# Rigging with the menu: a first walk-through

This takes a rigger who has never opened ovRig from a file on disk to a
saved change in a rig. Everything is done with the marking menu, the list
under it, the panels it opens and gestures in the viewport. The keyboard is
used only to type: a folder's address, a name, a value.

Each step says where to press and what you should see. The same steps, in
the same order, are played into the real window by
`ovrig/checks/rigging_tutorial.script`, so when a step here stops being
true that check fails.

It takes about half an hour. Section 15, live sessions, is optional and
needs a service.

## 1. Before you start

Make a scratch folder outside the repository and copy five files into it,
side by side:

```
docs/examples/skin_mover.usda
examples/11_VolumeWeights.usda
examples/04_BlendShapeFace.usda
examples/ArmShotAnim.usda
examples/ArmRig.usda
```

You will edit the copies. The biped (`examples/biped/Biped_stack.usda`) is
opened where it is and only looked at.

Start ovRig from the repository root on the small shot it ships with (the
architecture document's Building section has the build):

```
ovrig --layer examples/simple_rig_anim.usd --size 1600x900
```

The gestures, whatever is in your hand:

| To | Mouse | Pen | Finger |
| --- | --- | --- | --- |
| Tap, drag | left button | tip | one finger |
| Open the marking menu | right button | barrel button | hold still for half a second |
| Orbit, pan, zoom | Alt and a drag | drag from the **O**, **P** or **D** puck, bottom right | two fingers, or the pucks |
| Undo, redo | the **Undo** and **Redo** pucks | the pucks | the pucks, or a two-finger and a three-finger tap |

The marking menu is a wheel. Press, slide onto a wedge and let go to choose
it in one stroke, or let go where you pressed and the wheel stays open
(pinned) for taps. A wedge with more behind it opens a second wheel; its
centre goes back. A tap off the wheel closes it.

## 2. The rigging workspace

ovRig opens in Animate, whose menu has posing and keying tools, and File to
save the animation.

1. Open the menu on the empty background, left of the character.
2. Tap **Workspace**, then **Rig: Rig**.

The controls' wires stay, and a tap on one still selects its control; any
other press lands on a mesh. Open the menu on the background again: it is
titled **Scene** and has five wedges, Inspect, Gizmo, File, Playback and
Workspace.

## 3. Open a file

1. Menu on the background, **File**, **Open…**.

   The file browser covers the viewport and starts in the folder of the
   stage that is open: `examples`. Folders have a folder mark and USD files
   a dot; anything else is listed dim and does nothing. **Up** goes to the
   parent, **Places** lists the drives, a drag or the wheel scrolls.

2. Tap `biped`, then `Biped_stack.usda`.

The window stops for about six seconds while the renderer is built for the
new stage (three to four seconds for the small files later on). Nothing is
drawn and nothing answers during that time. Then the biped stands in the
viewport and a note at the top says `Opened Biped_stack.usda`.

The address line at the top of the browser takes a typed or pasted address
too: a path and, in a build with `OVRIG_WITH_OVSTORAGE`, an `https://` URL
or a Hugging Face address (a page pasted from the site, or
`hf://datasets/<namespace>/<name>/...`). A stage from a URL is read-only:
to keep a change, use Save as, which writes a copy on disk.

## 4. Look around a finished rig

### The menu is about what you press on

Open the menu on the biped's chest.

![The menu on the body: the wheel and the operator list](images/rigging-tutorial/mesh-menu.png)

* The title over the wheel is the mesh: `body_geo`. The mesh is selected.
* The wheel has eight wedges: **Add operator**, **Shapes**, **Inspect**,
  **Deformers**, **Gizmo**, **File**, **Playback**, **Workspace**.
* Under the wheel is a list. Its first row is **Subsets**, with how many the
  mesh has (5). Under the heading *Operators on body_geo* are the 73
  operators that move this mesh's points, in the order they run. Ten rows
  show at a time; drag the list, or turn the wheel over it, for the rest.

Off a mesh the menu is the scene's, and it leaves the selection alone. On a
mesh it selects that mesh. Remember this when a panel follows the selection.
One case is kept: if an operator of that mesh is selected already, it
stays selected and the title names both, `StripDqSkin on StripDq` for
instance, so you can open the menu for another tool without losing the
operator you were working on.

### The operator list

1. Tap the row `body_geo_skin`. The operator is selected and the row opens:
   a **Weights** row appears under it, indented. Those indented rows are the
   tools that operator's type has. Tap the row again to shut it.
2. Tap the dot at the left of `body_geo_shapes`. The dot goes dark, the
   operator is off and the body changes shape slightly. Tap it again to turn
   it back on.

   A dot is a switch for looking, not an edit: it is held in the session,
   no file becomes unsaved and it is not an undo step. An orange mark after
   a name in the Deformers panel says the session holds a switch for it.

### A blend shape's poses

1. Tap the row `body_geo_shapes`. It opens to **Edit shapes**, **Firing
   poses** and **Weights**.
2. Tap **Edit shapes**. The menu closes, and the list at the top right now
   holds only the pose interpolators that drive this operator's shapes, each
   with its poses and their weight right now. A green chip beside **Firing**
   names the operator; tapping the chip goes back to every interpolator.
3. Menu on the chest again, **Firing poses**. The list keeps only the poses
   that carry weight at this frame.
4. Menu on the chest, **Shapes**, **Hide shape editor** puts the list away.
   It stays away on the next stage too, until you show it again.

### What runs, and in what order

1. Menu on the chest, **Inspect**, **Exec stack**, **Show exec stack**.

   A list at the bottom right gives every compiled entry of the rig by slot:
   its type, its name and what it writes. A tap on a row selects that prim.

2. The same three taps, now ending in **Hide exec stack**, put it away.

Inspect also holds the Profiler, which measures how long each entry takes.

### The Deformers panel

While a mesh or one of its operators is selected, the panel at the top left
lists the mesh's deformers with the same dots as the menu's list, and **All
on**, **All off**, **Invert** and **Reset** along its bottom. A tap on a
row, off its dot, solos that deformer. Menu, **Deformers**, **Hide panel**
puts the panel away and **Show panel** brings it back; the same wheel has
the panel's buttons.

## 5. Your first rig, and the undo pucks

1. Menu on the background, **File**, **Open…**. The browser is in
   `examples/biped` now.
2. Tap the address line, type or paste your scratch folder's address and
   press Enter. (By taps instead: **Places**, the drive, then each folder
   down.) The five copies are listed.
3. Tap `skin_mover.usda`.

Two flat ribbons appear, one in front of the other. The note at the top
says `Opened skin_mover.usda. 9 asset paths did not resolve`: the copies
point at icon pictures beside the originals. It does no harm.

Open the menu on the front ribbon. It is titled `StripDq`, there is no
Shapes wedge (this stage has no pose interpolators), and the list has one
operator: `StripDqSkin`, a Skin.

### Add an operator

1. Tap **Add operator**. The wheel offers four families, **Bind**,
   **Relax**, **Shape** and **Simulate**, and **Open graph**.

   ![Add operator: the families](images/rigging-tutorial/add-operator.png)

2. Tap **Relax**, then **Smooth**.

The ribbon collapses to a sliver: a Smooth at its default strength pulls a
flat strip in on itself. The Deformers panel now lists `StripDq_smooth`
under the skin, and the **Edits** badge at the top right gains an
`unsaved` line naming the file.

That is not what we want, so take it back: tap the **Undo** puck at the
bottom right. The ribbon is whole again. **Redo** beside it brings the
Smooth back; tap **Undo** once more to leave it off. A puck is faint when
it has nothing to do.

**Open graph**, on the same wheel, swaps the viewport for the node graph of
this mesh's operators (the Rig: Graph workspace). Menu, **Workspace**,
**Rig: Rig** comes back.

## 6. Paint joint weights

A weight shows when the rig is bent. Tap the timeline at the bottom on
frame **1007**: both ribbons curl upward.

1. Menu on the front ribbon, tap `StripDqSkin`, then **Weights**.

   The Weights panel opens and the ribbon is coloured. The panel picks
   the side of the view the ribbon is not on, here the right. You can
   still drag it by its title; once you have, it stays where you put it.

   For a skin the panel lists **Envelope** and the skin's three influences,
   **Root**, **Mid** and **Tip**, under the line *Joint weights: 3
   influences, 2 a point*.

2. Tap **Mid**. The colours now show how much of Mid each point holds, red
   for all and blue for none, and more of the panel appears: **Paint** and
   **Select**, the brush's four modes (**Add**, **Sub**, **Replace**,
   **Smooth**), **Radius** and **Strength**, and the toggle **Keep each
   point's weights summing to 1**.
3. Drag to the right across the **Radius** number to widen the brush. Over
   the ribbon a ring on the surface shows its reach: the brush falls off
   along the surface, not through space.
4. Paint a stroke along the ribbon from the bend toward the tip.

   ![A stroke of Mid on the bent ribbon](images/rigging-tutorial/joint-weights.png)

   The colours change under the stroke as it goes. When you lift, the
   points move: the edit lands once, as one undo step, when the stroke
   ends. On these ribbons that is instant. On the biped's skin (26,276
   points, 137 influences) a stroke takes about two and a half seconds to
   land, during which the window keeps drawing and your next input waits;
   undoing it stops the window for about two seconds.

5. Tap **Undo**: colours and points go back. Tap **Redo**.

**Keep each point's weights summing to 1** is on: adding to Mid takes from
the point's other influences. Tap it to turn it off, and again to turn it
on. A point has two slots here; painting an influence a point has no slot
for adds a slot to every point, in the same undo step, and the panel's last
line says so.

## 7. Select points and nudge them

1. Tap **Select**. The brush row becomes **New**, **Add**, **Remove**,
   **Through** and **Clear**, with a **Falloff** row under it.
2. Tap a point on the ribbon near the bend. A small ring marks it and the
   panel counts `1 point`.
3. Tap **Add**, then drag across more of the ribbon: the points the brush
   passes over join. (**Remove** takes points out; **New** starts again.
   With a keyboard, Shift adds and Ctrl removes without changing the mode.
   **Through** also takes points on the far side of the mesh.)
4. Tap **Surface** on the Falloff row and drag **Reach** to the right.
   Points near the selection now follow it, less the further they are
   along the surface. **Volume** measures straight through space instead.
5. Drag left or right on the strip that reads **Nudge: drag here**. Mid's
   weight goes up or down on the selected points and their neighbours,
   previewed as you drag and landed as one undo step when you let go. With
   a mouse a drag of the middle button anywhere in the viewport is the
   same nudge, and Shift makes it fine.
6. Tap **Lasso**, then **New**. Start a drag in the empty space beside the
   ribbon and draw round one end of it: a line follows the pen, and when
   you lift, the points inside it are the selection. You can start
   anywhere in the view that is not a panel, over a control or a gizmo
   too. Only points you can see are taken unless **Through** is on.
   Escape while drawing drops that outline. Lasso stays on until you tap
   it again; a tap on a point still takes that point.
7. Tap **Grow**: the points one edge further out join. **Shrink** takes
   that ring off again.
8. Tap **Mirror**. The selection moves to the other end of the ribbon:
   the same points across the middle of the mesh. **+ Mirror** keeps both
   ends. **X**, **Y** and **Z** choose the axis, in the mesh's own space;
   on a character that is modelled facing down Z, X is left and right. If
   some points have no twin the panel says how many.
9. Tap **Lasso** to turn it off. **Clear** drops the selection, **Paint**
   goes back to the brush, and the **x** at the panel's top right closes
   it. The colours leave the mesh.

Mirror moves the selection, not the weights: to copy weights from one side
to the other is not something the panel does yet.

## 8. Subsets

Subsets are tagged where the ribbon lies flat: menu on the background,
**Playback**, **First frame**.

1. Menu on the front ribbon, **Subsets** (the first row of the list; it
   reads `none`). The Subsets panel opens clear of the ribbon, as the
   Weights panel did.
2. Tap **+ Faces**, type `cap` and press Enter. The subset is made, and it
   is the active one.
3. Tap a face, then drag across several: they fill with the subset's
   colour. Tap **Remove** and tap one of them to take it out; tap **Add**.

   ![Faces tagged into the subset cap](images/rigging-tutorial/subsets.png)

4. Tap **+ Edges**, type `seam`, Enter, and tap two edges.
5. Tap **+ Points**, type `pins`, Enter, widen **Radius** with a drag and
   tap a point.
6. **Lasso**, **Grow**, **Shrink**, **Mirror** and **+ Mirror** work here
   as they do in the Weights panel, on the active subset. With `pins`
   active, tap **Lasso** and draw round one end of the ribbon: the points
   inside are tagged. A face or an edge is taken when any part of it is
   inside the outline. **Remove** makes the outline
   untag. With **Lasso** off, a drag that begins beside the mesh draws a
   box that tags the same way. Tap **+ Mirror** to tag the other end as well, then **Lasso**
   again to turn it off.
7. The eye at the left of a row hides that subset's colour on the mesh and
   shows it again. While the panel is open the mesh is under a flat copy,
   grey where no subset is: **Texture** takes the copy off and draws the
   subsets over the mesh as it is rendered, and **Wire** outlines every
   face. **Frame**, or F, brings the camera in on the active subset.
   Tapping a face, an edge or a point twice takes the loop through it.
   **Invert** swaps what the active subset holds for what it does not,
   dragging a row onto another row of the same kind and family pours the
   first subset into the second, and tapping a row twice renames it.
8. Tap the row `cap`, tap **Family**, type `sides`, Enter. The row of types
   appears; tap **Partition**. The panel says what is wrong with that:
   `12 faces are in no subset of sides`, since a partition has to cover the
   mesh. Tap **Undo** to make it unrestricted again.
9. Close the panel with its **x**.

Each of these is one undo step. **Rename** and **Delete** work on the
active row.

## 9. Edit as text

The elbow's control swings 30 degrees at frame 1006. Make that 60, in the
file's own text. Tap frame **1007** on the timeline first, to watch.

1. Menu on the background, **File**, **Edit as text**. The left half of the
   window becomes an editor on the layer edits go to.
2. Tap **Find**, type `1006: 30`, tap **Next**. The match is selected, on
   the Elbow's `avars:rz.spline`. Tap **Find** again to put the find bar
   away; the match stays selected.
3. Type `1006: 60` over it. The text is yours until you apply it: the
   stage has not changed.
4. Tap **Apply**. The line under the buttons says `Applied: 1 spec
   changed` and the ribbons bend further.

   ![The applied text and the ribbon it bent](images/rigging-tutorial/edit-as-text.png)

5. **Undo** takes the apply back as one step, in the stage and in the
   text. **Redo** brings it back.
6. Now break it. Tap the end of a line, type `oops = 3`, tap **Apply**.
   Nothing on the stage changes; the line is marked and the editor names
   where the text stopped making sense. **Revert** puts the stage's text
   back.
7. **Close**.

The editor's **Save** applies and saves in one tap. **Live** applies on
its own after a pause in the typing. The name at the top left picks
another of the stage's layers.

## 10. Save, and Save as

Menu on the background, **File**. With unsaved edits the Save wedge names
what it will write: `Save skin_mover.usda`. Save writes every layer file
that has unsaved edits; it asks first when a file changed on disk since it
was opened.

Keep the original this time:

1. Tap **Save as…**. The browser opens in the stage's folder with the
   file's name in the name line at the bottom.
2. Tap the name line, type `skin_mover_v2` and press Enter. No extension
   is needed.

The note says `Saved as skin_mover_v2.usda`, the Edits badge names the new
file and has no `unsaved` line. The stage you are working on is now the
new file; `skin_mover.usda` is as it was.

## 11. Weights from volumes

1. **File**, **Open…**, `11_VolumeWeights.usda`. The browser starts in
   your scratch folder.
2. Menu on the strip, tap `MidMatrix`, then **Weights**.

This mover's weight is built from parts, and the panel lists them as a
tree: **MidCombined**, a *Combine: multiply*, with **MidBall** (a Sphere)
and **MidPlane** (a Plane) under it. The strip is tinted with the result.

1. **Heat**, **Bands** and **Tint** change how the field is drawn: a colour
   ramp, steps of a tenth, or the mesh's own colour darkened where the
   weight is low. **All** shows the result and **Layer** the selected part
   alone.
2. Tap **MidBall**. The sphere is drawn in the viewport with a move gizmo
   at its centre, and the panel shows its numbers: **Full within**, **Off
   beyond**, **Strength**, **Invert**.

   ![The sphere's falloff and its gizmo](images/rigging-tutorial/volume-weights.png)

3. Drag left across **Off beyond**: the sphere shrinks and the colours
   follow.
4. Drag the gizmo's green arrow upward: the field moves with the sphere.
   **Undo** puts it back.
5. Tap **MidCombined**. A row of combine modes appears; tap **Max** and
   watch the field change, then **Undo**.
6. Tap **MidBall**, then **Group**: the sphere is wrapped in a combine of
   its own, `MidMatrix_combine`. Tap that new row, then **Ungroup**, and it
   is as before. (Ungroup works on a combine; on anything else it says
   so.)
7. Tap **+ Painted**. A painted layer joins the tree, selected, with the
   brush armed. Tap **Layer** to see it alone (all red: a new layer is 1
   everywhere), tap **Sub**, widen **Radius**, and paint down the strip.
   Tap **All** for the result with the layer in it.
8. Close the panel, then **File**, **Save** (the wedge reads `Save
   11_VolumeWeights.usda`). The note says `Saved 1 layer`.

**+ Sphere** and **+ Plane** add volumes the same way; **Remove** takes
the selected part out.

## 12. When there is nothing to show

Open `04_BlendShapeFace.usda`, open the menu on the card, tap `FaceShapes`
and then **Edit shapes**. This blend shape is driven straight from
controls, with no pose interpolators, so there is nothing to list, and a
note says so: `No pose drives FaceShapes: this stage has no pose
interpolators to list`. A tap that cannot do anything tells you why; it
does not fail silently.

## 13. Whose opinion wins

Open `ArmShotAnim.usda`. This stage is a shot: its own layer references
the rig file `ArmRig.usda` beside it.

1. Menu on the arm. The last operator in the list, `VolumeCorrect`, has a
   dark dot: the rig file ships it off. Tap the dot to turn it on, then tap
   the row to select the operator.
2. On the same wheel, **File**, **Opinions**. A panel at the right lists
   what the selected prim is made of, each row with the value that wins and
   how many opinions there are.
3. Tap `inputs:enabled`. It opens into its opinions, strongest first:

   ![The opinions on inputs:enabled](images/rigging-tutorial/opinions.png)

   * **session**: `true`, *Wins*. That is the dot you tapped.
   * **ArmRig.usda**: `false`, with the arc that brings it in and why it
     loses: *A reference is weaker than local (session)*.
   * **fallback**: the schema's value, *An authored value is stronger*.

4. Tap the **ArmRig.usda** opinion. Two buttons appear under it. Tap
   **Show in text**: the editor opens on `ArmRig.usda` with the caret on
   `bool inputs:enabled = 0`. **Close** it. **Edit here** and the **x** in
   front of the opinion are dimmed for it, and a tap on either says why.

To author an opinion of your own and clear it again, go to the workspace
built for that:

5. Open the menu **on the background** (on the arm it would select the
   arm), **Workspace**, **Rig: Prim and Layer**. The outliner at the right
   is open at `VolumeCorrect` with its properties; the Opinions panel is
   beside it.
6. In the outliner, drag to the right across the `0.25` of
   `inputs:defaultWeight`. The number scrubs up; let go around `0.45`.
7. In the Opinions panel tap `inputs:defaultWeight`. There are three
   opinions now: **ArmShotAnim.usda** (yours, it wins), **ArmRig.usda**
   and the fallback.
8. Tap your opinion. **Edit here** is dimmed, and a tap on it says `Edits
   already go to ArmShotAnim.usda`: it is for sending edits to another
   layer of the stage's own stack, a sublayer for instance. Tap the **x**
   in front of your opinion: it is removed from its layer, as one undo
   step, and the rig file's `0.25` shows through. Tap **Undo** to have it
   back.
9. Menu on the background at the left, **Workspace**, **Rig: Rig**, and
   close the Opinions panel with its **x**.

## 14. Check what you saved

1. **File**, **Open…**, `skin_mover_v2.usda`. The shot has an unsaved edit,
   so the browser asks: **Save**, **Discard** or **Cancel**. Tap
   **Discard**; the shot's file stays as it was.
2. Menu on the front ribbon: the Subsets row reads `3`. Open it and `cap`,
   `seam` and `pins` are there with what you tagged.
3. Tap frame **1007**: the ribbons bend the further 60 degrees.
4. Menu on the ribbon, `StripDqSkin`, **Weights**, **Mid**: the colours are
   the ones you painted and nudged.

That is a rig change, made by hand, saved and read back.

## 15. Work with someone else: live sessions (optional)

A live session lets several people edit the same stage at once. It needs a
build with `OVRIG_WITH_OVLIVE`, a Live Edit service to talk to, and a stage
saved to a file every participant opens by the same address.

1. **File**, **Live session**. Type the service's `host:port`, and its
   access token if it asks for one, and tap **Connect**. The panel lists
   the sessions of this stage.
2. To start one, type a name in **New session's name** and tap **Create**.
   Creating does not put you in it: it appears in the list, and you tap
   **Join** on its row. Anyone else who opened the same address sees it
   there and joins the same way.
3. Joined, the Edits badge reads `live` and the session's name, and the
   panel lists who is here. Your edits now go to the session, not to your
   files. The others see them within a second or two, and you see theirs.
   **File > Save** has nothing to save.
4. **Leave** takes the session's edits off your stage and leaves your files
   exactly as they were. The undo history is dropped at both ends of a
   session.

What travels: values, keys and whole animation curves, animation layers,
weights, subsets, added operators, and the text editor's applies. An
animation curve travels whole, so when two people key the same curve at
once the later write wins; undoing a key puts back the curve as it was
before your key.

Curves need the ovlive build that carries them
(`ovlive-0.2.0-usd26.08-splines`; the architecture document's Live sessions
section has the details), on every participant's machine. ovRig checks
when it connects. With a stock ovlive the panel says `Keys are refused:
this ovlive cannot carry curves`, everything else still travels, and a
key you try to set is refused with a note and changes nothing. One edit
is refused with any ovlive: a payload with a layer offset.

## Where the tools are

| I want to | Press on | Then |
| --- | --- | --- |
| Change workspace | anywhere | Workspace |
| Open, save, edit text, see opinions, go live | anywhere | File |
| See a mesh's operators | the mesh | the list under the wheel |
| Turn an operator off | the mesh | its dot in the list |
| Add an operator | the mesh | Add operator, a family, the operator |
| Paint or edit weights | the mesh | the operator's row, Weights |
| Tag faces, edges or points | the mesh | Subsets |
| See what drives a blend shape | the mesh | the operator's row, Edit shapes |
| See the order the rig runs in | anywhere | Inspect, Exec stack |
| Change frame | the timeline | or Playback, First frame / Last frame |
| Undo, redo | the pucks, bottom right | |
| Move the camera | the O, P and D pucks | or two fingers, or Alt and a drag |
