# Checks

Scripts that drive the real window on real rigs and check what happened.
Each is played with `--script` (see `crates/ovrig-app/src/script.rs` for the
commands), which feeds input through the app's own entry points and never
moves the system pointer or types on the system keyboard, so a check can run
on a desktop someone is using. A check that does not hold prints
`ovrig: FAILED:` and the run exits with an error.

Every script also fails when a pointer move or a frame writes to the USD
stage: a drag previews through overrides and authors once, when it ends, on
a thread of its own. A step waits while that thread has the scene.

The positions in the scripts are for a 1600x900 window, so pass
`--size 1600x900`. Paths are from the repository root.

| Script | Layer | Checks |
| --- | --- | --- |
| `frame_bounds.script` | `examples/simple_rig_anim.usd`, `examples/04_BlendShapeFace.usda`, `examples/06_LatticeBulge.usda` | F with nothing selected frames the drawn mesh from outside it |
| `view_cube.script` | `examples/simple_rig_anim.usd` | The view cube's house frames and goes to front-top-right, the faces light up under the pointer, a click on a face, an edge band or the top orbits to that view, a drag on the cube tumbles a quarter degree a pixel, nothing is picked through it, and Shift+V hides it |
| `deformer_scroll.script` | `examples/biped/Biped_stack.usda` | The deformer panel scrolls by wheel and by drag to all 73 of the body's deformers |
| `pie_pick.script` | `examples/biped/Biped_stack.usda` | The pie menu opens on the control a click at the same place selects |
| `rig_menu.script` | `examples/biped/Biped_stack.usda` | In Rig: Rig the menu on the body is the body's: Add operator and File on the wheel and all 73 operators in the list under it, with no tools of its own; a row selects an operator and opens it to the tools its type supports, Edit shapes opens the shape editor about that operator and Weights the weights panel on it, its dot turns it off and on, the list scrolls by wheel and by drag, Add operator by taps is four families and Open graph, adds a Smooth as one undo step and opens the node graph on the body's operators, and Animate's menu has no File |
| `weights.script` | `examples/11_VolumeWeights.usda` | Weights, by taps and drags on the menu and the panel, on a copy under the temporary directory: Animate has no panel; an operator's Weights row opens it on that mover's composite with the field drawn on the mesh; the display changes the colours; a painted layer is added and shown alone, the brush is widened by a drag on its radius, a stroke changes the colours as it goes and lands as one edit away from the drawing thread, and undo and redo take it back and bring it on; a combine's mode, a new sphere and a drag on its falloff are each one undo step the field follows both ways; the field is put away in Animate; closing the panel takes it off the mesh |
| `joint_weights.script` | `docs/examples/skin_mover.usda` | Joint weights, by taps and drags on the menu and the panel, on a copy under the temporary directory: a skin's Weights row lists its influences and the slots a point has; choosing one shows what it holds and arms the brush, whose reach is drawn on the surface; a stroke changes the colours while the points stay, lands as one edit away from the drawing thread and the points move; undo takes colours and points back; a stroke for a joint the points have no slot for grows every point by one, in the same undo step; the sum toggle turns off and on; the envelope row puts the brush down |
| `weight_nudge.script` | `docs/examples/skin_mover.usda` | Selecting points and nudging their weights, by taps and drags on the menu, the panel and the viewport, on a copy under the temporary directory: Select takes a point by a tap and more by a brushed drag, Shift adds and Ctrl removes; Surface and Volume falloff reach further points; with points taken a drag of the middle button raises a skin influence's weights as a preview and lands as one edit away from the drawing thread, which undo takes back; Shift makes it fine; the Nudge strip does the same; a painted envelope layer is nudged the same way; with nothing taken the middle button is the camera's |
| `selection_tools.script` | `docs/examples/skin_mover.usda` | The lasso, grow, shrink and mirror, by taps on the menu and the panels, drags in the viewport and Escape, on a copy under the temporary directory: the weights panel opens on the side of the pane away from the ribbon; an outline begun in empty space takes the 14 points inside it and writes nothing; Grow makes them 16 and Shrink 14; Mirror takes the 14 at the other end, where the same outline taking away finds none, and "+ Mirror" has both ends; Escape drops an outline half drawn and the lasso stays armed; a nudge then moves the weights of the points taken and the ribbon. In the subsets panel the same outline tags 7 faces as one undo step made away from the drawing thread, 21 edges by their midpoints and 14 points; grow, shrink and mirror change the tags, each one step; a tap still tags with the lasso armed |
| `subsets.script` | `docs/examples/skin_mover.usda` | Geometry subsets, by taps and drags on the menu, the panel and the viewport, on a copy under the temporary directory: the mesh's Subsets row opens the panel; a face, an edge and a point subset are made and named, tagged by taps and strokes and untagged with Ctrl, each one undo step; a drag begun beside the mesh is a box that tags the faces it reaches; Texture takes the flat copy off the mesh and Wire is switched on and off; a second tap on a face takes the whole row of faces through it as one step, and > and < grow and shrink the subset; the eye hides one; Invert swaps what a subset holds for what it does not; a row dragged onto another face subset's row pours its faces into that one, and onto a point subset's is refused and said; a second tap on a row renames it; a family and its type are set and what is wrong with it is said; rename, delete and undo; F frames the points of the active subset; the file is saved and opened again with the three subsets in it |
| `rigging_tutorial.script` | `examples/simple_rig_anim.usd` | The steps of `docs/rigging-tutorial.md`, in its order, by menu wedges, list rows, panel taps and drags and viewport gestures alone, on copies under the temporary directory: Rig: Rig from the Workspace wedge; the biped opened from the browser, its menu, operator rows and dots, Edit shapes, Firing poses, the exec stack and the Deformers panel; a Smooth added to a ribbon and taken back and brought on by the Undo and Redo pucks; a joint-weight stroke; points selected, softened and nudged; face, edge and point subsets and a family; a value changed in Edit as text and text that does not parse; Save as under a typed name; volume weights, a group, a painted layer and Save; Edit shapes saying why it has nothing to list; an opinion stack read, shown in text, authored by a scrub and cleared; and the saved file opened again with its weights, subsets and text edit in it. Nothing in the repository is written |
| `file_menu.script` | `examples/simple_rig_anim.usd` | File, by taps on the wedge, its ring and the file browser: Animate has no File; Open starts in the stage's directory, scrolls, walks up and down, leaves a file that is no layer alone and closes on Escape; a typed directory and a tap open a copy of `ArmShotAnim.usda` under the temporary directory in place of the stage on show; an edit marks one layer unsaved; Save as asks before it overwrites, then saves under a new name one directory down, where the reference to the rig is written again and still resolves; Save asks when the file changed on disk, and not after its own save; both files open again with the values they were saved with; Open asks about unsaved edits; a tap off the panel closes it; Live session opens its panel. Nothing in the repository is written |
| `live_session.script` | `examples/simple_rig_anim.usd` | File > Live session with no service to answer, in a build with `OVRIG_WITH_OVLIVE`: Animate has no panel; the wedge opens it on the remembered address; an address typed over it and Enter connect; a port nothing listens on is said in plain words within seconds, and again on Connect; Create has nothing to ask; the stage is the one opened, saved and in no session, and Save has nothing to save. No service, no network, and nothing written but two pictures under the temporary directory |
| `text_editor.script` | `examples/simple_rig_anim.usd` | File > Edit as text on a copy of `ovrig/checks/text_shot.usda` under the temporary directory: Animate has no editor; it opens on the edit target with the keyboard; find counts and goes to a match, and Escape closes find alone; a value typed over the match is unapplied until Ctrl+Enter, which changes one spec; a tap on the viewport takes the keyboard back and Ctrl+Z there undoes the apply; text that does not parse changes nothing and names its line; Escape asks before unapplied text is dropped; Revert takes the stage's text; a change on the stage under edited text asks which to keep; live apply applies after a pause; Ctrl+S applies and saves the file; the picker changes the layer; the editor is as it was after a visit to Animate. Nothing in the repository is written |
| `opinions.script` | `examples/simple_rig_anim.usd` | File > Opinions on the same copy: Animate has no panel; an avar's opinions are listed root layer, sublayer, fallback, with the winner and why each other loses; the fallback has nothing to show or clear; Show in text opens the editor on the opinion's layer at its line, for a sublayer and for a referenced layer; the x in front of the winner clears it, lets the next opinion win and undoes as one step; Edit here moves the edit target; the panel follows the selection and lists the prim's specifier; a referenced specifier's x only says why it cannot remove the spec, while the x before the prim's name and the edit target's specifier x each remove the wrist's spec from the sublayer (the referenced value shows through) and ctrl+z restores it; the panel is beside the outliner in Rig: Prim and Layer, and closes on its button |
| `undock_panels.script` | `ovrig/checks/text_shot.usda` | Edit as text, the opinion debugger and the outliner each have a grip across their top and no Undock button; a press on a docked grip that does not move does nothing, and dragged, each panel leaves for an OS window of its own where it was, carried with the pointer, and the viewport gets their room back; with all three out the main window's frame is no slower; a tap on a row in the outliner's window selects the prim and the text window's caret follows it to its over; a key in the opinions' window opens; text typed in the text window shows there within 16 ms on average while the main window's keys stay its hotkeys; the outliner's window is sized and the list fills it; closing the text window docks the editor with its unapplied edit and caret, and the opinions' window carried by its grip onto its place docks that; the outliner's window, carried by the grip across its top, lifts over its place in the main window (smaller, no border, the place lit up), springs back to its size when carried off it, and flies in and docks when let go there. Opens and closes windows of its own; nothing is applied or written but pictures under the temporary directory |
| `ikfk_match.script` | `examples/biped/Biped_stack.usda` | Switching a posed arm FK to IK and back leaves the wrist and elbow in place |
| `picker_transparent.script` | `examples/biped/Biped_stack.usda` | The hover picker's tab has no background: the scene shows between its buttons |
| `timeline_select.script` | `examples/ArmShotAnim.usda` | Shift and a drag select frames on the timeline; a middle drag moves the selection's keys or the key under it, Shift copies, a key never lands on another, and the playhead stays |
| `timeline_layer.script` | `ovrig/checks/anim_layers_arm.usda` | The key lane shows the active animation layer's keys alone, a middle drag moves that layer's key and no other's, and the graph editor's layer button narrows it to the active layer's curves |
| `timeline_keys.script` | `examples/ArmShotAnim.usda` | The key lane shows the selected controls' keys, whole on the end frames and over the playhead |
| `graph_curve_type.script` | `examples/ArmShotAnim.usda` | A double click on a curve keys it at that frame and one off every curve does not; the bar's first button switches the curves between Bezier and Hermite, and undoes |
| `graph_tangent_bar.script` | `examples/ArmShotAnim.usda` | The tangent bar sets a selected key's type, the number keys do too, T and the bar break and unify it, and the side button sends a type to one side |
| `graph_tangents.script` | `examples/ArmShotAnim.usda` | A drag on a tangent handle turns it and sets its length; unified, broken, turn-only and Shift-stepped handles |
| `graph_fields.script` | `examples/ArmShotAnim.usda` | The graph editor's typed Frame, Value and Pre fields, dual-valued keys and Make single |
| `graph_buffers.script` | `examples/ArmShotAnim.usda` | An edit keeps a buffer curve; showing it draws the old curve, swapping brings it back |
| `graph_dock.script` | `examples/ArmShotAnim.usda` | Docked, the graph editor is a lane on the timeline's frame axis and the scene stays lit |
| `graph_layer.script` | `ovrig/checks/anim_layers_arm.usda` | The graph editor keys and edits the active animation layer's curve |
| `graph_drag_perf.script` | `examples/biped/Biped_stack_anim.usda` | An open graph editor costs no frame time, and a key drag on 13 curves stays under 90 ms a frame |
| `gizmo_free_rotate.script` | `examples/biped/Biped_stack.usda` | A drag inside the rotate rings turns the control as a ball; rings and the view ring still win under the pointer |
| `control_wires.script` | `examples/biped/Biped_stack.usda` | Animate draws the control wires, hidden where the body is in front; clicking a wire selects its control, Shift toggles it, and a click on empty space clears |
| `touch_pose_look.script` | `examples/biped/Biped_stack.usda` | Touch Pose tints the hovered region on the skin and nothing at rest; the last region touched is lit as the lead, the others as selected, and hover wins |
| `noodles_pins.script` | `examples/ArmShotAnim.usda` | A solver's pins are rows grouped by namespace with its relationships wired from the right onto the tops of the prims they name; a click on a group's header folds it, a double click on the folded pin opens it and the title's caret collapses the node, none of which moves a node or the view |
| `noodles.script` | `examples/ArmShotAnim.usda` | The node graph pans with Alt and a drag, zooms with the wheel, makes a prim from Tab and the type-ahead, and authors a dragged node's place; undo takes each back; nodes running off the pane are still drawn and F frames the selection in the graph |
| `ikfk_touch.script` | `examples/biped/Biped_stack.usda` | Touching the IK hand of an arm in FK switches it to IK in place, and an FK control switches it back; one undo step each |
| `eye_material.script` | `examples/biped/Biped_stack.usda` | The eyes are drawn by the MDL port of the eye shader (pupil, iris and white differ), and turning an eye control moves the iris |
| `onion_skin.script` | `examples/biped/Biped_walk_anim.usda` | Onion skin draws the walk's frames before and after, takes more and fewer, follows the playhead, and leaves the frame as it was when off |
| `onion_drag.script` | `examples/biped/Biped_walk_anim.usda` | Ghosts and trails follow an edit while it is dragged: a trail dot's drag and a gizmo drag preview the other frames as the key would leave them, and the previews go when the drag ends |
| `avar_drag.script` | `examples/ArmShotAnim.usda` | A drag on a channel's name moves the avar HUD and edits nothing; the rows work where it now is, another control's HUD keeps the offset and the menu puts it back; the pin under its bottom right corner holds it to a place on screen until it is tapped again |
| `graph_layer_curves.script` | `examples/ArmShotAnim.usda` | The graph editor shows a channel's keys on a new animation layer as a curve of their own beside the avar's |
| `trail_knot_gizmo.script` | `docs/examples/tutorial_rolling_ball.usda` | A tap on a trail dot picks the knot and not the ball behind it; the gizmo goes to the knot, a drag on the dot or the gizmo keys the control at the knot's frame, and the pose at the playhead stays where it was |
| `trail_gizmo_priority.script` | `docs/examples/tutorial_rolling_ball.usda` | A drag that starts on the gizmo's arrow where a trail dot lies under it moves the control along the arrow and keys no knot |
| `hotkeys.script` | `docs/examples/tutorial_rolling_ball.usda` | The usdview plugin's keys: + and - size the handles, L goes between world and local axes, J held steps a move and X held lands it on the world grid, redo is Shift+Z and Ctrl+Y too, and on a trail knot's key 4 and 2 set flat and spline tangents and T breaks and unifies them |
| `motion_trails.script` | `examples/biped/Biped_walk_anim.usda` | The left foot's trail has a dot a frame; a touch on a dot picks its knot without moving the playhead, a drag moves the foot at that frame and keys it there, and undo puts it back |
| `onion_look.script` | `examples/biped/Biped_walk_anim.usda` | With onion skin on, a ghost nearer the eye tints the character, as usdview's does, and the ghosts show beside it |
| `trail_tangents.script` | `examples/ArmShotAnim.usda` | The hand's trail has both tangent handles on the playhead's key and none off it, with the slopes the graph editor set; a drag on one sets the slopes of every curve keyed there, both sides of a unified key, and the pose follows it before it is let go; a press let go in place is no edit; the drag steps wait on positions from a run |
| `trail_tangents_gizmo_key.script` | `docs/examples/tutorial_rolling_ball.usda` | A key the gizmo sets on a straight segment curves through it, the trail's handles show the eased slope the curve has, a short drag on one barely turns it and a longer one steepens both sides; undo puts each back |
| `trail_tangents_passing.script` | `docs/examples/tutorial_rolling_ball.usda` | A key on ty alone has trail handles along the motion, at the slope tx passes it at; a dragged handle ends under the pointer, keying tx there, and one undo takes it back |
| `trail_tangents_one_key.script` | `docs/examples/tutorial_rolling_ball.usda` | A trail handle turns a channel whose only key is on another frame: the drag keys it at the knot, the handle ends under the pointer, and one undo takes it back |
| `trail_tangents_layer_passing.script` | `docs/examples/tutorial_rolling_ball.usda` | On an animation layer that keys ty alone, a trail handle lies along the tx under the layer; a drag puts the other channels on the layer, the handle ends under the pointer, and one undo takes them off again |
| `trail_tangents_layer.script` | `examples/ArmShotAnim.usda` | With an animation layer keyed, the trail's handles on the playhead's key are the layer curve's; a drag on one edits that curve and one undo puts it back |
| `commit_away.script` | `examples/biped/Biped_stack.usda` | A gizmo drag ends with nothing written on the drawing thread and no frame over 60 ms; undo, redo and a key pressed while the scene is away still do what they did |
| `mesh_deforms.script` | `examples/biped/Biped_walk_anim.usda` | The mesh points the renderer is given move while a control drag previews, stay there once its edit lands, and move in playback; the same with several samples a frame and a drag begun while the last edit still has the scene. Playback runs on the wall clock and stops on a different frame each run, so the script goes back to the first frame before it presses on the arm's ring again, and waits with `until` for the ring to be held and for the points to move |
| `mesh_deforms_arm.script` | `examples/ArmShotAnim.usda` | The arm's mesh points move in playback and under a drag of the IK hand, and still play after |
| `outliner.script` | `examples/biped/Biped_stack.usda` | In Rig: Prim and Layer the outliner lists the stage's prims with their pictures, a control tapped in the scene is opened to with its properties and their set types, and a typed value is one undo step |
| `outliner_scrub.script` | `examples/biped/Biped_stack.usda` | A prim row's toggle closes and opens its attributes, a drag across a number scrubs it as one undo step, and a drag down the property rows still scrolls |
| `frame_cache.script` | `examples/ArmShotAnim.usda` | Every frame of the shot is ready soon after it opens, all but the shown one from the background workers; a key and its undo each void them and they warm again |
| `outliner_reorder.script` | `examples/biped/Biped_stack.usda` | A prim's row dragged onto the lower or upper half of a sibling's row moves it after or before it, one undo step; a drop on a row that is no sibling leaves it |
| `ikfk_switch_time.script` | `examples/biped/Biped_stack.usda` | Switching an arm that is already keyed between IK and FK edits a key and does not rebuild the rig: no frame over a second |
| `anim_layers.script` | `ovrig/checks/anim_layers_arm.usda` | Mute, solo, lock and influence on a three-layer stack give the wrist the mix says |
| `anim_layer_authoring.script` | `ovrig/checks/anim_layers_arm.usda` | A layer is added, keyed, raised, lowered and removed; a key is solved under the layers above it and refused under a full replace layer |
| `anim_layer_manage.script` | `ovrig/checks/anim_layers_arm.usda` | A layer is renamed, recoloured, duplicated and merged down; a layer's key shows on the key lane; a refused key is said in the viewport |
| `anim_layer_first.script` | `examples/ArmShotAnim.usda` | A rig's first layer makes its stack, and its first key takes in the avar's own keys |

```
ovrig --layer examples/biped/Biped_stack.usda --size 1600x900 --script ovrig/checks/ikfk_match.script
```

## Two people in a live session, by hand

No check here needs a Live Edit service, so none proves that two
participants see each other. This does, and is run by hand when the live
code changes. It needs a build with `OVRIG_WITH_OVLIVE` and a service to
talk to; ovlive's source has a reference one for its own tests
(`client/tests/reference_service`, which `client/tools/live/reference.py
serve` runs on a loopback port). Steps 6 to 8 need the ovlive that carries
animation curves (`docs/architecture.md`, Live sessions), loaded by every
participant.

1. Start the service and note its `host:port` and the token it takes.
2. Copy `examples/11_VolumeWeights.usda` somewhere outside the repository
   and open the copy: `ovrig --layer <copy> --workspace rig.rig`.
3. File > Live session. Type the address and the token, Connect, type a
   session name, Create, and tap the session. The Edits badge reads `live`
   and the name; the panel lists you.
4. Be the other participant with the smoke program, on the same copy. The
   last argument is the stage's address as the app's storage spells it:

   ```
   smokeOvrigLiveSession <copy> <host:port> <token> \
       /VolumeAsset/Rig/Weights/MidBall.inputs:falloffMin join <name> 7 20 \
       file:///<copy, with forward slashes>
   ```

   The panel lists a second person, and `falloffMin` reads 7 in the app
   within a couple of seconds without a file being marked unsaved.
5. In the app, open Weights on MidMatrix, choose MidBall and drag its
   falloff. A second run of the smoke program prints the dragged value on
   its first turn, before it sets its own.
6. Keys. Do steps 2 and 3 on a copy of `examples/ArmShotAnim.usda` and
   `ArmRig.usda`; the panel's `curves=yes` (the text under the people
   reads "Edits and keys go to the session"). In Animate select HandIK and
   drag `ty` in the avar panel: the key lands, with no notice. Then be the
   other participant, with the value the panel shows:

   ```
   smokeOvrigLiveSession <copy> <host:port> <token> \
       /Shot/HeroArm/Rig/Controls/HandIK.avars:ty join <name> - 8 \
       file:///<copy> wait=1001,<value> keys key=1001,9 key=1012,4 keys hold=3
   ```

   It prints `arrived: ... at 1001 = <value>` and the curve's three keys,
   then keys two of its own. In the app `ty` reads 9, the hand moves, the
   timeline's key lane gains 1012 and the graph editor draws the curve
   through both. One undo in the app takes back the app's own key, and
   with it the curve as it was before that key; a second undo does
   nothing, since the other's keys were no step here.
7. An animation layer. In a fresh session on the same copy, in Animate
   tap `+` on the Layers strip, select HandIK and drag `ty`. A smoke
   program that joins with `wait=1001,<value>` prints `arrived`: the
   layer's prims and its curve reached it and its stack mixes to the
   same number.
8. What is still refused. `offset-payload` among a smoke program's steps
   adds a payload with a layer offset: it prints `status 1: A live
   session cannot carry this edit (a payload with a layer offset)`, no
   arc on the prim and the attribute as it was, and its later steps still
   travel. With `OVRIG_OVLIVE_ROOT` naming a stock ovlive 0.2 the program
   prints `this ovlive carries animation curves: no`, a `key=` step
   prints `key refused: A live session cannot carry animation curves`,
   and joining a session that already holds a key ends with `layer phase
   5` ("The session's layer stopped"), which is why every participant
   needs the patched client.
9. Leave. `falloffMin` is 0 again, the keys are gone, nothing is unsaved,
   and the files are as they were, byte for byte.

Two smoke programs alone, one with `create` and one with `join`, are the
same test without the window:

```
smokeOvrigLiveSession <copy> <host:port> <token> /Shot.weight create <name> - 14 <copy> \
    offset-payload key=10,6 keys wait=20,3 keys
smokeOvrigLiveSession <copy> <host:port> <token> /Shot.weight join <name> - 5 <copy> \
    wait=10,6 keys key=20,3 keys
```

Two windows on the same copy do it too: the second connects, taps the
first one's session and sees its keys; each one's drag reaches the other
in about a second.
