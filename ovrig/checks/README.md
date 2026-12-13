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
| `mesh_deforms.script` | `examples/biped/Biped_walk_anim.usda` | The mesh points the renderer is given move while a control drag previews, stay there once its edit lands, and move in playback; the same with several samples a frame and a drag begun while the last edit still has the scene |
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
