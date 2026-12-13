# ovRig architecture

ovRig is the standalone animation and rigging application for usdRig. It
replaces the usdview tool plugins (`plugin/rigExecUsdview`, `plugin/touchPose`,
`plugin/shapeEditor`, `plugin/usdNoodles`) with one Rust application over C++
libraries, drawn by NVIDIA's ovrtx renderer on Windows and Linux and by our own
Metal renderer on macOS. RigExec stays the only rig evaluator: ovRig consumes it
through its public API and never re-implements a mover, solver or constraint.

This page is the plan for the base architecture that lands first. It records
the decisions, the library boundaries, the folder layout and the order in which
the tools return. The [parity map](parity.md) lists where every retired tool
lands.

## Decisions

| Question | Decision |
|---|---|
| Shell | A Rust application. C++ libraries sit behind C ABIs; Rust reaches them only through `ovrig-sys`. No Kit, no Kit extensions, no Omniverse UI. |
| Platforms | Windows and Linux render with ovrtx (RTX GPU required). macOS renders with ovRig's own Metal backend. Storm and EEVEE are not used. |
| Render path | No Hydra. ovrtx loads the USD stage itself into its runtime scene store (ovstage) and takes evaluated poses as mapped attribute writes. See [Render path](#render-path). |
| Omniverse pieces | ovrtx (RTX renderer, picking, selection outlines), ovstage (the runtime scene store that plays Fabric's role for ovrtx: per-attribute change tracking and CPU/CUDA mapped writes), Warp (CUDA preview kernels, compiled ahead of time). |
| Scope | 1:1 with the retired usdview toolset, touchPose, shapeEditor and usdNoodles. |
| Workspaces | Animate (animation authoring in the viewport) and three Rig workspaces: Prim and Layer, Rig, Graph. Rig workspaces can index off the authoring mover's rigExec space. |
| Panes | The viewport and the timeline only. Every editor is an in-viewport overlay, marking menu, contextual HUD or timeline lane. |
| Input | Pen and touch are first-class; mouse and keyboard map onto the same gestures. |
| First milestone | This branch: architecture, folders, build files, API boundaries and stubs; the old tooling removed. |

## Libraries

ovRig has two kinds of library. C++ libraries own anything that talks to
OpenUSD, RigExec, a GPU API or a vendored C++ codebase. Rust crates own the
application: session state, input, the in-viewport UI, tools and workspaces.

Every C++ library publishes exactly one C header under
`ovrig/libs/<lib>/include/ovrig/<name>.h`. The header is C11, holds opaque
handles, plain structs and status codes, includes only C standard headers and
`ovrig/abi.h`, and names no OpenUSD, RigExec, ovrtx, CUDA or Metal type. No C++
library includes another C++ library's headers: the application wires them
together through the shared plain types in `ovrig/abi.h`.
`ovrig/tools/check_layers.py` enforces the header rule, the library links,
the Rust crate graph below and where `unsafe` may appear, all from
`ovrig/layers.json`.

### C++ libraries (`ovrig/libs/`)

| Library | Public header | Owns | Links |
|---|---|---|---|
| `ovrigAbi` | `ovrig/abi.h` | The shared plain types: status, string and buffer views, path ids, ordinals, pose packets, camera, overlay draw lists, pointer samples. Header-only. | nothing |
| `ovrigScene` | `ovrig/scene.h` | The USD stage, RigExec evaluators and the background frame scheduler, the path table, rig and mover discovery with each mover's rigExec space, pose packets for the renderer, interactive overrides, and every authored edit (transactions, undo and redo, edit target, layer muting). The only ovRig library that writes to a USD layer. Built only with `RIGEXEC_WITH_USD`. | `rigExec`, `rigExecScene` (private) |
| `ovrigRender` | `ovrig/render.h` | The renderer API and its backends: `ovrtx` (Windows, Linux), `metal` (macOS) and `null` (tests, headless). Camera, pose publication, the overlay composite pass, picking, selection outlines and mapped point buffers for GPU writers. | the backend SDK, private |
| `ovrigDeform` | `ovrig/deform.h` | Display-only GPU previews written straight into renderer-mapped buffers: weight and falloff heat maps, brush previews, shape-delta previews before commit, onion tints. Warp kernels compiled ahead of time to CUBIN and launched through the CUDA driver API; no Python at run time. | Warp's native runtime, CUDA driver, private |
| `ovrigGraph` | `ovrig/graph.h` | The node-graph model, automatic layout and hit testing for graph authoring, built on the GL-free core of the noodles fork that usdNoodles used. | the vendored noodles core, private |

### Rust crates (`ovrig/crates/`)

Each crate may depend only on the crates listed beside it; `check_layers.py`
reads every `Cargo.toml` and fails on any other edge.

| Crate | Owns | May depend on |
|---|---|---|
| `ovrig-types` | Rust mirrors of the `ovrig/abi.h` plain types, plus the two values that cross from one native library to another through the app: the pose packet and the overlay draw list. Keeping them here lets `ovrig-render` take a packet without depending on `ovrig-scene`. | none |
| `ovrig-sys` | Raw `extern "C"` declarations for the five C headers. Links the C++ libraries when `OVRIG_NATIVE_LIB_DIR` is set. `unsafe` is allowed only here and in the `native.rs` of `ovrig-scene`, `ovrig-render`, `ovrig-deform` and `ovrig-graph`, which wrap these calls in safe types. | `ovrig-types` |
| `ovrig-core` | Session state: time, selection, edit target, commands and the undo stack's Rust side, the change bus. | `ovrig-types` |
| `ovrig-input` | Pointer samples from mouse, pen, eraser and touch; gesture recognizers; hotkeys and the input map. | `ovrig-types` |
| `ovrig-overlay` | The in-viewport UI system: marking menus, context menus, HUDs, full-viewport editor overlays, hit testing, layout and the overlay draw list. | `ovrig-types`, `ovrig-input` |
| `ovrig-scene` | The `Scene` trait, its native implementation over `ovrigScene` and a null implementation. | `ovrig-types`, `ovrig-core`, `ovrig-sys` |
| `ovrig-render` | The `Renderer` trait, its native implementation over `ovrigRender`, a null implementation, and the CPU compositor (`raster`) the null renderer draws its frame with. | `ovrig-types`, `ovrig-sys` |
| `ovrig-deform` | Safe wrapper over `ovrigDeform`. | `ovrig-types`, `ovrig-sys` |
| `ovrig-graph` | Safe wrapper over `ovrigGraph`, with a Rust fallback layout for headless tests. | `ovrig-types`, `ovrig-sys` |
| `ovrig-viewport` | The viewport: camera navigation, the active tool's input routing, and composing a frame from scene, renderer and overlay. | `ovrig-types`, `ovrig-core`, `ovrig-input`, `ovrig-overlay`, `ovrig-scene`, `ovrig-render` |
| `ovrig-timeline` | The timeline, the one pane beside the viewport, and its lanes: keys, cache strip, animation layers and the docked graph editor. | `ovrig-types`, `ovrig-core`, `ovrig-input`, `ovrig-overlay` |
| `ovrig-tools` | The `Tool` trait and one module per retired tool. | everything above except `ovrig-sys` |
| `ovrig-workspace` | Workspace definitions, the workspace registry and mover-space indexing. | `ovrig-types`, `ovrig-core`, `ovrig-input`, `ovrig-overlay`, `ovrig-scene`, `ovrig-viewport`, `ovrig-timeline`, `ovrig-tools` |
| `ovrig-app` | The executable: window and event loop (the `shell` module, feature `window`), backend selection, wiring. | everything except `ovrig-sys` |

The two-implementation rule (native and null) for scene, render, deform and
graph keeps `cargo test` runnable on any machine with no C++ build, no GPU and
no OpenUSD. The `native` Cargo feature switches the app to the C++ libraries.

Third-party crates are kept to what the shell needs, each permissively
licensed: `winit` (Apache-2.0) for the window and platform input,
`softbuffer` (MIT or Apache-2.0) for presenting CPU pixels. The compositor's
text is Poppins Medium (SIL Open Font License 1.1), drawn from a
multi-channel distance-field atlas the way noodles draws its text: the median
of the three channels, scaled to screen pixels, with a gamma lift. The atlas
in `ovrig-render/assets/fonts` is cut down from the noodles one by
`build_atlas.py` beside it, and `ovrig_types::font` holds the advances so
panels measure text as it will be drawn. `check_layers.py` checks only edges between
ovRig's own crates.

### The shell

`ovrig-app`'s `shell` opens one winit window and owns no app state. It turns
mouse, touch, pen and keyboard events into `PointerSample`s and `KeyChord`s
(a touch contact with an altitude angle is a pen, its force is pressure and
its altitude is tilt; Command is Ctrl on macOS), drives `App::frame` from a
monotonic clock and presents `App::present`, which lays the viewport above
the timeline strip. With the null renderer the viewport's pixels come from
the CPU compositor: a backdrop, the ground grid through the camera, the scene
dim and the overlay. ovrtx 0.7 has no window or swapchain API, only render
vars mapped to CPU or CUDA memory, so ovrigRender has a presenter of its own.
`ovrig_presenter_*` attaches it to a renderer and a native window. Each frame
it copies the frame's CUDA array into an image shared with D3D12 (Windows) or
Vulkan (Linux), orders that copy before the draw with a shared fence or
timeline semaphore, and draws the window in one pass. The shell hands it
winit's raw window handle (`App::attach_window`). `App::present_window` gives
it the timeline list, and the renderer rasterises the overlay and timeline
on the CPU into a premultiplied layer, uploaded only when it changes; the
scene dim and the blend run in the shader. The CPU path stays as the
fallback: `ovrig_render_read_color` copies the last frame back and the shell
composites with `raster::over_scene`. It is used for a renderer with no
presenter, for `--present cpu`, for headless runs and `--save`, and through
softbuffer. `raster::layer` and `raster::apply_layer` state the GPU blend on
the CPU, and a unit test holds them to that composite. The translation lives
in plain functions so it is tested without a display.

## Data flow

```
              authored edits (transactions, undo)          frames at time t
 ovrig-tools ───────────────────────────────▶ ovrigScene ─────────────────────▶ pose packet
     ▲                                          │  RigExec evaluator,           (path ids, xforms,
     │ gestures                                 │  background scheduler          points, primvars,
 ovrig-input ◀── pen / touch / mouse            │                               generation)
     │                                          │ change notices                    │
     ▼                                          ▼                                   ▼
 ovrig-overlay ── overlay draw list ─────────────────────────────────────▶ ovrigRender
                                                                         (ovrtx │ metal │ null)
                                                                                 │ mapped point buffers
                                                                       ovrigDeform (Warp previews)
```

* `ovrigScene` evaluates on RigExec's own threads and keeps every RigExec rule:
  evaluation never writes to the stage, edits go through authoring
  transactions only, and a background scheduler will warm frames (see
  [Scene](#scene)).
* A pose packet carries one generation's results as plain arrays keyed by
  path id: joint and provider transforms (row-vector `double[16]`), moved
  points, and display primvars. Its generation is the RigExec publish
  generation, which becomes the ovstage ordinal.
* The renderer never sees RigExec, and the scene never sees the renderer. The
  application moves packets from one to the other.

### Commits

A drag previews through overrides and writes nothing. When it ends, the tool
leaves its transaction on the session's outbox (`Session::commit`) with the
preview still up, and the app hands the whole scene to a thread of its own
(`App::launch`): the scene is moved into the thread, which drops the
overrides, applies the transactions and calls `Scene::settle` to do the
reading the edit made stale (the pose, the touch meshes, what the panels
list). Until it is back the app has a stand-in (`ovrig_scene::Away`), draws
the last frame again each frame (`Viewport::hold`) and holds pointer, key,
text and command input. `App::frame` asks the thread whether it is finished
and takes the scene back when it is, records the undo steps that landed,
logs the ones refused, and plays the held input in order, so an undo pressed
meanwhile undoes the commit it followed. Nothing waits: there is no lock, no
channel and no join on a thread that is still running.

The scene has one owner at a time, and that owner is the only thread that
touches the stage or an evaluator; ownership moves, it is never shared. The
gizmo, the avar HUD's scrub, the motion trail's dots and the graph editor's
key and tangent drags end this way. Edits that are not the end of a drag
(a typed value, a menu command, undo and redo) are still applied where they
are made. On the biped the frame a gizmo drag ends in went from 75 ms to
7 ms, with the scene away for 5 to 8 frames and the frame it comes back in
at 40 ms, which is what any frame that changes the pose and the overlay
costs there.

## Scene

`ovrigScene` is the USD adapter: the one place that holds a `UsdStage`, RigExec
evaluators and the authoring path.

| | |
|---|---|
| Rigs | Every prim with a `RigExecRoot` gets a `RigExecRigEvaluator`. Movers come from the rig's prims and its mover order, each with a role (control, joint, solver, constraint, mover, weights) and the rigExec space it is authored in: `rigExec:channelSpaces` for controls, `rigExec:space` or `rigExec:transformSpace` for compiled movers. |
| Evaluation | `acquire_pose` evaluates every rig at the scene time when something changed, shares the frame, and fills one packet: control and joint frames as world matrices (asset space times the rig parent's local-to-world), moved `points`, and the matrices a rig computes for a mesh's shader (`primvars:` values such as an eye projector's frame, taken to world space, and its dials). It returns `PENDING` when nothing is newer than the last packet. Evaluation never writes to the stage. |
| Bounds | `ovrig_scene_bounds` gives the world box around everything drawn at the scene time: every active, visible boundable prim that is not guide purpose, with a rig's moved points in place of the stage's. The viewport frames this box, on F with nothing selected and when a stage opens. The posed transforms are only controls and joints, which can all sit inside the mesh they move, so a camera aimed at their origins can end up inside it. |
| Control frames | `control_frame` returns a control's world matrix, its channel space and its channel values (translate, rotate, scale, spin, rotation order and signs), which is all the gizmo needs. |
| Other frames | `pose_at` evaluates the rigs at another time into a packet of its own and puts the displayed pose, its time and its generation back, so nothing the viewport holds changes. `ghost_layer` writes a usda layer of the rig's meshes, once per tint, for the renderer to draw those poses with: double-sided, casting no shadow, in a translucent tint. Each ghost is drawn where its pose is, as usdview's is: what is in front hides it, the character and the set included, and it tints what is behind it. It is scaled about the eye by a hair for each step from the current frame, which leaves it put on screen and only settles which of two coincident surfaces shows. Onion skin fills a cache of such poses a frame or two at a time. `set_overrides_keyed` gives the overrides a key time of their own, for an edit at another frame than the playhead's, so a motion trail's knot is edited without the playhead moving. Such a key comes with one at the scene time that holds what is there, so the pose being looked at stays as it is and only the knot moves; the edit that lands keys both (`gizmo::hold_keys`). A tap on a trail dot picks its knot (`Session::edit_frame`; the dots are tap claims, so the tap is not a pick of what is behind) and a second tap lets it go; while a knot away from the playhead is picked the gizmo sits on the control where it is at that frame, read by evaluating the rig there once and kept until the selection, the playhead or the history moves, and its drags preview and key at that frame. `pose_keyed` is `pose_at` for an edit still being dragged: the overrides count as keyed at one time and not held at every time, so each goes through its attribute's spline or samples, or through the animation layer mover that would take the key, and the pose is what the edit shows at that frame once it lands. While overrides are in force the ghosts and trails are drawn from such previews, kept apart from the cache and dropped when the drag ends, remade one a frame, the one made longest ago first, so the drag is never held up. An override that would need a new layer mover, or that its layer would refuse, shows only once it lands. |
| Overrides | `set_overrides` hands values to RigExec's interactive overrides. They change the next pose and author nothing; clearing them restores the authored pose. A bad override fails the whole call. |
| Edits | An edit is a transaction of value, target, define and remove operations, applied through the edit target. A failing commit rolls back what it applied. Every commit is one undo step that records each touched field or time sample (and a copy of a removed prim), so undo and redo restore exactly what was there. |
| Layers | `ovrig_scene_layers` reads the root layer's sublayer tree, strongest first, with each layer's file name, parent, muted and hidden state, unsaved edits and whether it is the edit target. Muted layers stay in the tree, read on their own, so a layer index never moves; the edit target and muting take that index. Muting is session state, not an undo step: the muted layers stay open so their unsaved edits survive, and an edit target that muting turns off moves to the root layer. |
| Opinions | `ovrig_scene_opinions` lists what each layer of a prim's spec stack says about it, strongest first: metadata fields, attribute defaults with their time-sample counts, connections and relationship targets, each as one clipped line, with the layer's tree index (none for the session layer and referenced layers) and whether it is the strongest of its kind and key. `ovrig_edit_clear_opinion` removes one of them from its own layer, whatever the edit target, inside an ordinary undoable edit. |
| Composition arcs | `ovrig_scene_arcs` lists the references, payloads, inherits, specializes and variant set names each layer in the tree authors on a prim, in list op order with the arm (explicit, prepend, append, delete), asset, target, layer offset and the variant selection. `ovrig_scene_arc_targets` lists the prims an arc can target, on the stage (classes only for an inherit) or in an asset resolved from the edit target. `ovrig_edit_add_arc` adds one to the edit target, creating the spec or variant set it needs, and refuses composition cycles and bad paths; `ovrig_edit_remove_arc` and `ovrig_edit_move_arc` remove or reorder one item in its own layer. All three are ordinary undoable edits. |
| Channels | `ovrig_scene_channels` lists a control's rig-namespace attributes as the avar HUD shows them: translate, rotate and scale in schema order, then its own dials, then config, each with its kind, value type, unit (the stage's length unit, scaled by `unitScaleFactor`, or degrees), whether a mover drives it, whether it is keyed, its range (the rig's `limits` in `customData`, or a default for its kind) and the schema's fallback that a reset writes. Values are read with `attribute_value`. |
| Deformers | `ovrig_scene_deformers` lists every mover whose `rigExec:moves` targets a `points` property, grouped by the prim it writes, with its type, its composed `inputs:enabled` at the scene time and whether the session layer holds a toggle. `ovrig_scene_set_deformers_enabled` writes those toggles into the session layer and `ovrig_scene_reset_deformers` removes them; neither is an undo step. |
| IK/FK limbs | `ovrig_scene_limbs` finds each `RigExecIkFkMatchConstraint` with its switch, controls, joints and the channels a switch may write (those that exist, read no connection and no mover writes). `ovrig_scene_published_values` reads a double array the newest evaluation published, such as the match's `outputs:ikValues` and `outputs:fkValues`. |
| Space switches | `ovrig_scene_space_switches` finds each `RigExecSpaceSwitch` with its control, the attribute selecting its space, the spaces' labels and the control's translate and rotate channels a switch may write. The rig publishes each space's match row as `<control>.spaces:matchValues`, read with `ovrig_scene_published_values`. |
| Touch regions | `ovrig_scene_touch_regions` lists each `RigExecTouchRegion` (face regions only) under a `RigExecTouchRegions` scope with its mesh, control and colour (its own, else the scope's palette, with the scope's alpha); `ovrig_scene_touch_meshes` gives each mesh's world bounds. `ovrig_scene_touch_cast` casts a world ray against the posed meshes (rig-moved points when a rig moves them, else the stage's at the scene time) and returns the nearest face's mesh, region (none on skin off every region) and distance; `ovrig_scene_touch_faces` and `ovrig_scene_touch_outline` give a region's face centres and normals and its boundary edges in world space. The face index comes from RigExec's touchPose mesh, compiled into `ovrigScene`; no Hydra. |
| Pose interpolators | `ovrig_scene_pose_interpolators` lists every `RigExecPoseInterpolator` by name, with its rig, driver joint, pose count and whether it is on. `ovrig_scene_interpolator_poses` lists an interpolator's poses, the neutral first, with each pose's `outputs:weight`, the `RigExecBlendInput` its weight drives (found by following the blend inputs' `inputs:weight` connections), its type (whole, swing or twist) and whether it is on. Weights are read like any output, through the published values; turning a pose or interpolator off is an ordinary value edit on its `inputs:enabled`. |
| Pose readers | `ovrig_scene_pose_readers` gives each of an interpolator's poses what it measures: the frame (the driver's parent), the twist axis and a side vector across it in that frame, carried by the driver's `rest:space` rotation and then the pose's `rigExec:rotation` (RigExec's own convention: a pose sits at the rest local rotation times its delta), the twist axis in the driver's own frame, `rigExec:rotationRadius`, `rigExec:falloff`, the pose type and its switch. Nothing is evaluated: the viewport carries the frame with the published world matrices. |
| Exec stack | `ovrig_scene_exec_stack` lists the rig's operations in the order its compile settled on: the compiled movers and constraints by stack slot (`GetMoverOrder`), then every `RigExec*` prim under the rig with a `rigExec:joints` relationship that the compile did not order (the solvers, scheduled by dependency, with the joints they declare), then the operations the compile set aside with its reason. `ovrig_scene_exec_targets` gives one entry's targets. Nothing is evaluated or inferred from a type. |
| Profiling | `ovrig_scene_profile` times a rig on demand: the shown frame evaluated again with nothing changed, then frames spread across the time range, with RigExec's profiler and operation timing on for both and restored after. It reads the compiled program's shape (`GetOpGraph`: operations, longest dependency chain, clusters), the profiler's scopes (`Summarize`) and each operation's last-run time (`GetLastOpTrace`), averaged over the runs that executed it and tied to the prim its label names. Nothing is authored; the shown frame is evaluated again on the next pose. `ovrig_scene_profile_write_trace` saves the Chrome trace. |
| Animation curves | `ovrig_scene_curve` says where an attribute's animation comes from: a spline, time samples (value clips count, and stay samples), or nothing, with its key count, extrapolation, whether the edit target can take edits and whether it has tangents and whether a spline is Hermite. `ovrig_scene_curve_keys` gives each key's time, values (both sides of a dual-valued key), slopes and widths, interpolation to the next key, and whether its tangents are auto or broken; a sample is a held or linear key. A number set at a time (`ovrig_edit_set_doubles`, as a gizmo's key is) is a spline knot with auto tangents, on a spline and on a channel with no key yet; only a channel already held in time samples takes one more sample. A key set on a straight segment makes it a curve through the key that still leaves and arrives straight at its old ends, a key on a stepped one steps, and a slope set on a straight side (`OVRIG_CURVE_SET_TANGENT`) makes that side's segment a curve the same way. `ovrig_scene_curve_values` draws the curve at evenly spread times. `ovrig_edit_curve` moves keys (on whole frames, never past a still key), sets their value, inserts a key where the curve already is, deletes keys, sets tangents on either side, sets one side's slope and length (a handle drag), breaks or unifies them, sets or drops the value a dual-valued key arrives with, moves those values alone, replaces every key at once (a buffer curve swapped in), sets the curve type (Bezier or Hermite) and sets the extrapolation, as one undo step written to the edit target; samples stay samples and refuse what they cannot hold. `ovrig_scene_curve_preview` applies one such edit to a copy of the curve and gives back its keys and values, authoring nothing: it is what a drag draws until it is let go. `ovrig_scene_preview_curves` holds such edited copies for the rigs to read in place of the attributes' own animation, at the scene time and at the times `ovrig_scene_pose_at` evaluates, until it is called again; an attribute with an override shows the override. |
| Animation layers | `ovrig_scene_anim_layers` lists every `RigExecAnimLayer`, stack by stack, top first, with its stack, rig root, blend, colour, influence at the scene time (and whether it is keyed), mute, solo, lock, mover count and whether it is the stack's active layer (the one its `usdRigAnimLayers:active` customData names, else the bottom one). `ovrig_scene_anim_layer_movers` lists a layer's `RigExecFloatMathMover` children. Edits to a layer's settings and its movers' `inputs:enabled` are ordinary value edits. `ovrig_edit_anim_layer` edits the stack itself (add, remove, raise, lower, activate, blend, rename, colour, duplicate, merge down), one snapshot of the stack's spec an undo step. While a rig has layers a keyed `ovrig_edit_set_doubles` on a control's scalar avar is routed to the active layer's mover, made if need be; `ovrig_scene_attribute_value` and the control frame read such an avar as the stack's mix; and an override on it holds its movers at no weight (`libs/ovrigScene/src/animLayers.cpp`). |
| Notices | A `UsdNotice::ObjectsChanged` listener marks the frame cache stale and queues change records (values, structure, rig, layers) for `poll_changes`. |
| Keys and frames | `key_times` lists the authored time samples on the given prims; `frame_states` reports each frame as empty, warming, stale or ready, and `warm` (`ovrig_scene_warm`), called once a frame, warms the timeline's frames around the playhead; see Background warming below. |

## Render path

There is no Hydra in ovRig. The reasons:

1. ovrtx 0.4 and later hand scene ownership to ovstage, which loads the USD
   stage itself, keeps per-attribute change tracking, and takes writes from
   CPU or CUDA memory at application-chosen ordinals.
   Feeding it through Hydra scene indices would add a second scene
   representation and a translation step for every pose.
2. Pose writes are the hot path. They land in ovstage once per generation,
   and Warp kernels can write preview points on the GPU without a CPU round
   trip: ovstage reads a write's source tensor straight from CUDA memory.
3. RigExec already publishes display-only results as values, not authored
   opinions, so writing them to ovstage keeps the "never write back to the
   stage" rule: ovstage is renderer state, not a USD layer.
4. The Metal backend has no Hydra delegate to reuse either; giving both
   backends the same pose-packet contract keeps one code path above the
   renderer.

`libs/rigExecImaging` (the Hydra scene indices) stays in the repository for
other hosts; ovRig does not link it.

### ovrtx backend (Windows, Linux)

| ovRig call | ovrtx and ovstage calls |
|---|---|
| `ovrig_render_create` | once per process: `ovstage_initialize`, `ovrtx_register_schema_paths`, `ovrtx_initialize`; then `ovstage_create_instance`, `ovrtx_create_renderer`, `ovrtx_attach_ovstage`; the root layer is opened into ovstage and a small layer of ours adds `/OvRig/Camera` and the `/OvRig/View` RenderProduct with an `LdrColor` var; a stage with no UsdLux light (an `ovstage_query` on `usd-prim-type`) also gets `/OvRig/DefaultLights`, a dome and a distant light |
| `ovrig_render_bind_paths` | records each path id's prim path, resolved to ovstage prims once; `publish_pose` refuses an id that was never bound |
| `ovrig_render_set_camera` / `resize` / `set_mode` | `ovstage_write_attribute` on the camera (`omni:xform`, projection, focal length, apertures, clipping range) and the RenderProduct (`resolution`, `omni:rtx:rendermode`) |
| `ovrig_render_publish_pose` | `ovstage_write_attribute` of world-space `omni:xform` matrices (`float64` 4x4, with `omni:resetXformStack` set once per prim) and per-prim `points` arrays, one query per distinct prim list. A rig's shader primvars go out as constant `float4` attributes, value `i` of `NAME` as `primvars:NAMEi`, which is how an MDL material reads them (`scene::data_lookup_float4`); the meshes that get them also get `primvars:viewer0`, the camera's position, with each camera change, because MDL does not tell a material where it is seen from and ovrtx allows its `__view_direction` lookup in emission only |
| `ovrig_render_set_ghosts` | `ovstage_population_add_usd_reference_from_string` of the ghost layer at `/OvRig/Ghosts`, replacing the last one; an empty string removes it |
| `ovrig_render_write_points` / `write_xforms` | the two halves of `publish_pose` on their own: points and world matrices for prims outside the pose packet, which is how the ghosts are posed and set back from the eye |
| `ovrig_render_map_points` / `unmap_points` | map: `ovstage_read_attributes` seeds a buffer of ours with the prim's points, in host memory or a CUDA allocation (driver API, loaded at run time); unmap: `ovstage_write_attribute` from that buffer, synced on the caller's CUDA stream. ovstage 0.4 maps arrays only on the host (`map_attribute_on_device` answers `OVSTAGE_ERROR_NOT_SUPPORTED` for them), so a mapping is ours, not ovstage's. Mapping seals pending writes first, since reads see sealed data only |
| `ovrig_render_frame` | `ovstage_advance_write_floor` to the newest ordinal, `ovrtx_update_from_stage`, `ovrtx_step_with_stage`, `ovrtx_fetch_results`, then `LdrColor` mapped to the CPU for `read_color` (skipped while a presenter takes the colour without `keep_cpu_color`) |
| `ovrig_render_read_color` | the last frame's `LdrColor` as 8-bit RGBA rows; `OVRIG_UNAVAILABLE` while a presenter takes the colour without `keep_cpu_color` |
| `ovrig_presenter_create` / `present` | with a presenter attached, `frame` also maps `LdrColor` as `OVRTX_MAP_DEVICE_TYPE_CUDA_ARRAY` with the presenter's CUDA stream as `sync_stream`; the presenter copies it into its shared image (`cuMemcpy2DAsync`), signals the imported fence or timeline semaphore, and the mapping is unmapped with that stream as `before_destroy_cuda_sync` |
| `ovrig_render_enqueue_pick` / `fetch_pick` | `ovrtx_enqueue_pick_query` with an NDC rectangle, then the `OVRTX_RENDER_VAR_PICK_HIT` output |
| `ovrig_render_set_selection` | `ovrtx_set_selection_outline_group_strings`, `ovrtx_set_selection_group_styles` |
| `ovrig_render_notify_edits` | `ovstage_population_apply_usd_changes` at a fresh ordinal; structural edits also drop the cached prim queries |

ovrtx is pre-release (0.7 at the time of writing) and licensed under NVIDIA's
software license; ovRig loads it as an optional SDK (`OVRIG_WITH_OVRTX`) and
never vendors it; [ovrtx.md](ovrtx.md) covers building and running with it.
Picking runs on CUDA device 0, which ovRig's device selection must respect on
multi-GPU machines.

### Metal backend (macOS)

NVIDIA ships no macOS build of ovrtx, and no open-source library offers the same
contract (embeddable C API, a runtime scene store with mapped writes, picking
and selection outlines) on Metal. Candidates looked at:

* Strelka: an OptiX and Metal path tracer with a Hydra delegate, but no
  embeddable library API.
* Autodesk Aurora: an open-source real-time path tracer with a Hydra
  delegate; no Metal backend that we could confirm.
* Cycles: Metal support, but an offline-first path tracer.

So ovRig builds its own `metal` backend behind the same `ovrigRender` API:

* A scene store that mirrors the ovstage contract: load the composed stage's
  renderable prims once (meshes, curves, xforms, preview materials, cameras,
  lights), keep per-attribute buffers in shared `MTLBuffer` storage, and take
  pose packets at monotonically increasing generations.
* Two modes: a rasterized interactive mode (forward+ with UsdPreviewSurface
  and MaterialX-to-MSL later) for animation, and a progressive path-traced mode
  using Metal ray-tracing acceleration structures, refit per generation rather
  than rebuilt.
* Picking from a primitive-id render target; selection outlines from a
  selection-group buffer, matching ovrtx's group model.
* `metal-cpp` for the C++ side, so the backend stays inside `ovrigRender` and
  the Rust side never touches Objective-C.

### GPU previews and the unified loop

RigExec's unified evaluation rule forbids a second evaluator. Warp therefore
never runs a mover: rig results come from RigExec on its CPU, CUDA or Vulkan
backends. `ovrigDeform` runs only display-side kernels over buffers the
renderer maps: weight and falloff colouring while painting, sculpt and shape
deltas shown before they are committed, touchPose region heat, and onion
tints. If a mover should run on Warp one day, it belongs in RigExec as a
registered GPU backend, not in ovRig.

## Workspaces

A workspace is a saved viewport mode: which tools are on the marking menus,
which overlays and HUDs show, which timeline lanes are open, and how the
camera and selection filters behave. Switching is a hotkey (Tab, or
Shift+Tab and Ctrl+Tab, which also step on from Rig: Graph, where Tab makes a
node), a pen barrel press-and-flick, or a two-finger swipe on the workspace
ring.

| Workspace | Focus | Tools (see the [parity map](parity.md)) |
|---|---|---|
| Animate | Animation authoring in the viewport | gizmos, picker and hover picker, avar HUD, IK/FK and space match, touchPose, keying, animation layers, graph editor (overlay, or docked on the timeline), cache strip, playblast, onion skins, view cube and axis |
| Rig: Prim and Layer | Prim and layer authoring | layer stack, layer opinions, composition arcs, prim outliner overlay, edit-target switcher |
| Rig: Rig | Rig authoring | mover and solver authoring, volume weights and weight painting, shapeEditor and pose readers, deformer toggles, exec stack, profiler |
| Rig: Graph | Graph authoring | the usdNoodles graph rebuilt on `ovrigGraph` as an overlay beside the outliner: prims as nodes, properties as pins, connections and relationship targets as wires; Tab makes a node |

Mover-space indexing: in a Rig workspace, picking a mover makes its rigExec
space the workspace's frame. Gizmos orient to that space, the view can frame
it, selection filters to prims the mover reads or revises, and the exec stack
and graph overlays open scoped to it. `ovrigScene` reports each mover's space
from the compiled rig, so the index follows the rig's wiring, never a scope
name or a fixed hierarchy.

## In-viewport UI

The window's icon, in the title bar and the taskbar, is the rig's pink
axolotl on a dark tile, drawn in code (`ovrig-app::icon`) so no image file
ships.

There are two panes: the viewport and the timeline. Everything else is drawn
by `ovrig-overlay` into the overlay draw list and composited by the renderer:

* Marking menus (radial, flick-selectable, nested) are the main command
  surface. Pen barrel press, a touch long-press or a held hotkey opens one at
  the pointer. An item that is a setting (`MenuItem::staying`: the onion
  skin's toggles and counts) leaves the menu open on its ring, pinned, with
  its labels read again, so a setting can be flipped or stepped several
  times; a tap outside closes it.
* Contextual HUDs follow the selection: the avar HUD beside a control, a
  space-switch chip on a mover, a layer badge on a prim with stronger opinions
  elsewhere.
* Big editors (graph editor, usdNoodles graph, layer stack, composition arcs)
  open as full-viewport overlays over a dimmed scene and close with the same
  gesture. The animation graph editor can also dock as a timeline lane.
* There are no floating windows and no docked panels.

Tools draw into the overlay draw list with points, lines, rectangles, discs,
text, icons and filled polygons (`OVRIG_OVERLAY_POLYGON`, even-odd fill with
stroked edges). A tool that draws something it means to be pressed, such as a
picker button, adds its rectangle to `Viewport::claims` while drawing. Taps and
drags that start in a claim go to the tools instead of the viewport's pick and
navigation, so a middle-drag on a picker tab fades it rather than panning;
everywhere else the viewport keeps them.

## Picker

The picker (`ovrig-tools::picker`) reads the asset's `RigPicker` prims through
`Scene::pickers`, which `ovrigScene` fills from `ovrig_scene_picker_*`, and
`Scene::attribute_value` for the dials its switches and modes read. Each panel
is a tab in the viewport with a round handle along the top edge: tap the handle
to collapse it, drag it to move, Shift-drag to scale and middle-drag to fade it;
the knob in the bottom-right corner fades every tab. P shows or hides the tabs.
Tapping a select button sets the selection (Shift toggles, Ctrl or the eraser
removes, Alt adds the mirror side), a drag from a button marquees, and a switch
button writes its next value through one transaction, keyed in Animate. The
tool re-reads the pickers when `Session::structure_epoch` changes, which the
workspace bumps on rig and structure edits.

Command buttons run in the app. Zero Ctrls clears every authored pose channel
(`Scene::pose_channels`: the `avars:`, `foot:`, `face:` and `spaces:`
attributes, less config channels and anything a mover writes) of the selected
controls and joints, or of every control in the picker's rig when none is
selected, with `Command::Clear` in one transaction. Clearing rather than
setting zero returns each channel to the rig's own value, so scale goes back
to 1 and a space switch to its default. Ctrl Vis hides or shows the rig's
controls with a session-layer visibility opinion through
`Scene::set_controls_visible`, so the rig's layers never change and it is not
an undo step; its box is ticked while the controls show.

## IK/FK match and switch

The rig does the matching. A `RigExecIkFkMatchConstraint` keeps the half its
switch is not on following the joints and publishes, every evaluation, the
values that half needs to drive the joints unchanged. `ovrig-tools::ikfk`
reads them through `Scene::published_values` and writes them with the new
switch value in one transaction, keyed in Animate and as rest values in the
Rig workspaces; a switch to FK also zeroes the IK solve's pin and twist.
Nothing is solved in the app. The marking menu on any control of a limb (the
switch control, the FK and IK controls, the pole, or anything under the IK
control) offers "Switch L_Arm to FK", and with several limbs selected it
switches them together as one step. A picker switch button on a limb's switch
does the same matched switch, and falls back to a plain toggle when the rig
published nothing to match with.

## Layer stack

In Rig: Prim and Layer, `ovrig-tools::layer_stack` draws the sublayer tree
in the viewport, one row per layer indented under its parent. The dot at the
left of a row mutes or unmutes the layer and everything it sublayers, and a
tap on the rest of the row makes it the edit target; the marking menu's
Layers ring does the same for pen and touch. Every other workspace shows a
badge naming the edit target. A layer change bumps the session's structure
epoch, since muting recomposes the stage.

## Prim outliner

In Rig: Prim and Layer and Rig: Graph, `ovrig-tools::outliner` draws the
stage's prims at the right edge of the viewport as a tree with four columns:
name, value, set type and type. A row has a checkbox for the prim's active
state, an arrow that opens it, and a picture for its type (an Xform is its
axes; any other rig or model
root is the axolotl). A prim's properties open under its row by the toggle at the end of
its name, and the lead selection's open by themselves until its toggle
closes them. Each shows its value at the current time and where the value
comes from (fallback, default, samples, spline, clips); a connection or
relationship shows its targets. A tap selects; a tap on a numeric value
opens a field, and a drag across one scrubs it under a preview override,
the edit leaving for the scene when the drag ends. Either is one undo step,
a key at the current time when the value is animated and the default
otherwise. The wheel scrolls, and so does a drag that starts on a property's
row, under the last row, or from a finger. A mouse or pen drag that starts
on a prim's row picks the prim up, with the selected siblings when it is one
of the selection: dropped on the upper half of a sibling's row it lands
before it and on the lower half after it, as `Command::MoveChild`
(`ovrig_edit_move_child`), which writes the parent's `primOrder` in the edit
target as one undo step named "Move X before Y" or "Move X after Y". A drop
anywhere else leaves it, and when a stronger layer's `primOrder` keeps the
prim where it was the edit is refused and the layer left as it was.
The scene side is `prim_children`, `prim_info`, `properties`,
`property_links` and `prim_types` on the `Scene` trait, backed by
`ovrig_scene_prim_children` and its siblings in `ovrig/scene.h`.

## Layer opinions

In Rig: Prim and Layer, `ovrig-tools::layer_opinions` draws the lead
selection's opinions at the right of the viewport, a header per layer and a
row per opinion. Overridden rows are dimmed. The cross on a row clears that
opinion from its own layer, not the edit target, as one undo step, and the
marking menu's Opinions ring clears the edit target's opinions for pen and
touch. Opinions in the session layer or a referenced layer, and a prim
spec's specifier, have no cross.

## Composition arcs

In Rig: Prim and Layer, `ovrig-tools::composition_arcs` draws the lead
selection's arcs at the bottom left of the viewport, a header per layer and a
row per arc in list op order. A row's arrows move the arc stronger or weaker
within its list op, and its cross removes it, in the arc's own layer as one
undo step. The marking menu's Arcs ring adds an arc to the edit target and
repeats the row actions for pen and touch. Adding opens a form at the top of
the viewport that asks for one field at a time (asset, target, then offset
and scale or the variants) with suggestions to tap, checks each field with
the same rules the scene authors by (`NewArc::checked`), and has Cancel,
Next or Add, and a strongest or weakest toggle as buttons. The form takes
the keyboard while it is open, as Text entry describes.

## Avar HUD

In Animate, `ovrig-tools::avar` draws the lead control's channels as a column
of rows beside it, clear of its gizmo (to the left near the right edge), or at
the right middle of the viewport when the control is off screen. Each row shows the value at the current time with previews, its
unit and a range bar. A drag along a row's value or bar scrubs the value through
`set_overrides` and keys it at the current time on release as one undo step
(rest values in the Rig workspaces); Ctrl scrubs ten times finer and
Ctrl+Shift ten times faster, as the usdview plugin's fields did, and the
rig's own limits clamp it. A tap on a value opens a text field, as Text entry
describes, and a tap on a switch flips it. Driven channels, config channels
and values that are not numbers are drawn dimmed and take no edits. A drag
that starts where nothing is edited (a channel's name, a dimmed row, the
panel's edge) moves the HUD; it keeps that offset from the control, for
every control after, inside the viewport. The pin, a tab under the panel's
bottom right corner, holds the HUD to its place on screen instead, whatever
is selected and wherever the control goes; a drag then moves that place and
a second tap on the pin lets the HUD follow the control again. The
marking menu's Avars ring resets the control to its rest values as one undo
step, hides or shows the HUD and puts a moved HUD back. The HUD routes gestures before the gizmo, so
a drag on it scrubs instead of starting a marquee.

## Animation layers

In Animate, `ovrig-tools::anim_layers` draws the stack of the rig the
selection belongs to at the bottom left of the viewport, top layer at the
top: colour, name, blend, Mute, Solo and Lock, and an influence bar with a
diamond when the influence is keyed. Above the rows a header has four
buttons: + adds a layer above the active one and makes it active, - removes
the active layer (a stack keeps its last), and the arrows move it up and
down. A rig with no layers shows the header alone; its first layer makes
the stack, a Scope named AnimLayers under the rig root, and replaces, where
later layers combine. A tap on a name makes the layer active, which the
stack's customData keeps; a tap on the blend letter changes the blend;
a tap on a switch flips it as one undo step, and mute and solo also set the
layers' movers' `inputs:enabled` so RigExec's live blend follows (a muted
layer is off; while an unmuted layer is soloed only soloed layers play). A
drag on the bar previews the influence and writes it on release as one undo
step, keyed at the current frame when the influence is keyed. The marking
menu's Layers ring offers the same. The stack routes gestures before touch
posing and the gizmo, so a drag on it never starts a marquee.

Keys go to the active layer. The scene does it, so every tool that keys an
avar is covered: a keyed write to a control's scalar avar on a rig with
layers becomes a key on the active layer's mover for that avar, whose value
is solved so that the stack, with the layers above and below, shows the
number that was set. A layer's first key on an avar makes the mover, and a
replace layer's first key also takes in what the avar shows at every time it
is keyed below, so one key does not flatten the curve. A mover that was
turned off (`inputs:enabled`) is turned on by its key, in the same undo
step, or the key would not show. The key is refused,
with the reason, when no value can show the pose: the layer is locked,
muted, silenced by a solo or at no influence, or a full-influence replace
layer above animates the avar. The avar's own value is what the stack
blends over; rest values (the rig workspaces) still write it. A drag
previews through the avar's override with its movers held at no weight, so
the viewport shows the value the release will key. A control's key times,
which the timeline's key lane shows, take in the keys its layers hold.

A tap on a layer's swatch gives it the next colour of the palette. The
Layers ring renames the active layer through a text field (the name is the
prim's displayName, so paths and connections stay), duplicates it above
itself, and merges it down: at every whole frame and every key the layer
below takes what the two show together, becomes a replace layer at full
influence and is made active, and the merged layer leaves the stack.

An input the app declines, such as a key no layer can take, is printed and
also shown for five seconds at the top of the viewport (`App::declined`).

## Shape editor

In Rig: Rig, `ovrig-tools::shape_editor` lists the rig's pose interpolators
at the top right of the viewport, under a line that counts interpolators,
poses, the poses driving a corrective, those firing and the interpolators
switched off. Each interpolator opens to its poses, the neutral first, each
with a bar for its live weight (the value the rig published this
evaluation), the corrective it drives and a switch. A tap on a name opens or
closes an interpolator and selects its driver joint; a tap on a switch turns
the interpolator or pose on or off as one undo step. Find filters as you type
by every word in any order, and Firing keeps only the poses carrying weight.
The list reads the interpolators again only when the stage's structure or
the undo history moves, and the weights every frame. It routes gestures
before the gizmo, so a drag on it scrolls.

`shape_editor::pose_readers` draws what the poses measure, at each driver
joint under the HUD: a cone for each swing or whole pose along its twist axis
and as wide as its reach, a fan for each twist pose from the neutral's side
to its own, and a line with a dot along the driver's axis where it points
now. A pose brightens with its weight, the neutral stays dim and a switched
off pose is barely drawn. The readers sit in the driver's parent's world
frame, so they turn with the parent and stay put as the driver moves, and
keep a fixed size on screen. They follow the selection and the open rows by
default; the Shapes ring switches them to firing interpolators, all or none,
and they stay drawn while the list is hidden. Sculpting correctives comes
next.

## Control wires

In Animate, `ovrig-tools::control_wires` draws every visible control's wire
guide over the scene and makes the wires a picker. The guides are read from
the `guide:*` attributes of each `RigExecControl` by `ovrigScene`
(`ovrig_scene_guide_lines`, `ovrig_scene_guide_points`): the unit shape,
plane normal, scale, orient and offset are baked into control-local points,
and colour and opacity are read at the scene time, following connections.
The tool places each line with the control's posed world matrix, so the
wires follow the pose. It claims taps over each wire's padded screen bounds
ahead of touch posing: a tap within 6 px of a wire selects the nearest
control by the picker's rules, and any other tap goes on to touch posing
and the viewport. Selected wires are drawn wider and lighter. The scene
occludes the wires: each segment's middle is tested with a ray from the eye
against the posed meshes the stage draws (`ovrig_scene_touch_occluded`):
the touch meshes and every other visible mesh of the default or render
purpose, a rig's in its pose. A hidden
segment is neither drawn nor picked. The rays are cast again only when the
camera, the wires or the published pose change.

## Touch Pose

In Animate, `ovrig-tools::touch_pose` makes the character itself a picker.
It claims taps over each touch mesh's screen bounds ahead of the viewport: a
tap on a region selects the region's control by the picker's rules (Shift
toggles, Ctrl or the eraser removes), a tap on the skin off every region
clears the selection, and a tap that misses the character goes back to the
viewport, which picks as usual. The gizmo's marquee also takes the controls
of the regions it covers whose faces look toward the camera.

Regions are lit as usdview lit them: a tint on the skin, never an outline,
and nothing at rest. The region under the pen or mouse takes its hover
colour (the scope's palette at `rigExec:touch:hilight`, else the region's
colour, brightest channel at 1), the region of the control that leads the
selection the scope's lead colour (brightest channel at 0.95, green by
default) and the regions of the other selected controls its selected colour
(0.62, grey by default); hover wins over lead and lead over selected. usdview
mixed the tint into the skin's shader. ovRig's renderer takes no shader, so
the tool fills the region in the overlay from its posed faces
(`ovrig_scene_touch_polygons`), leaving out faces turned away and faces the
character hides (`ovrig_scene_touch_occluded`). The faces that show are one
even-odd shape, so no seam runs between them, filled with
`colour * (0.45 + 0.55 * |N.V|)`, the facing averaged over the region, at
the scope's `rigExec:touch:alpha`. There are no
fades, and everything goes dark during a drag and while playing. Hidden
controls take no taps. Region painting and saving, select all, clear and
invert, the opacity and colour controls, the pointing-hand cursor, the
hover label, region heat and voice come next.

## Deformer toggles

In Rig: Rig, selecting a mesh or one of its deformers makes
`ovrig-tools::deformer_toggles` draw the mesh's deformers at the left of
the viewport. The dot on a row turns a deformer on or off, the rest of the
row solos it, and the buttons turn the mesh's deformers all on, all off,
invert them or reset every toggle on the stage. A list longer than the pane
scrolls: the wheel over the panel moves it three rows a notch, and a drag on
it with the mouse, a finger or the pen pulls it along. Toggles live in the session
layer, so the asset never changes and closing the stage throws them away.
While any toggle is held, Rig: Rig and Animate show a badge counting them
and the marking menu offers the reset.

## Space match and switch

A `RigExecSpaceSwitch` re-expresses its control's avars in the space its
selector picks, so a plain switch moves the control. The rig publishes, every
evaluation, `<control>.spaces:matchValues`: six values (translate, rotate) per
space that keep the control where it is in that space. `ovrig-tools::space_switch`
writes the new selector value and that space's row on the writable channels
in one transaction, keyed in Animate and as rest values in the Rig
workspaces. Scale is never written. The marking menu on the lead control
offers a Space ring with one item per labelled space and the current one
marked, and the chip beside the control names its space and the rigExec
space its mover evaluates in.

## Exec stack

`exec_stack` lists the rig's evaluation order at the bottom right of the
viewport in Rig: Rig, from an Exec stack ring on the marking menu. It shows
what `ovrig_scene_exec_stack` reports and infers nothing: compiled movers and
constraints by slot, solvers marked `dep` with the joints they declare, and
the operations the compile set aside, marked `off` with its reason. When the
workspace is indexed off a rigExec space, the list keeps the entries authored
in that space, the space itself and those writing under it. The type groups
of the old panel come back as a filter chip, find keeps rows whose type, name
or targets hold every word, and a tap on a row selects its prim so the other
tools follow. The list reads the stack again when the stage's structure, the
undo history, the rig or the indexed space moves.

## Profiler

`profiler` measures only when asked, from the Profiler ring, because a
measurement evaluates the rig a few dozen times. The panel at the bottom left
of Rig: Rig gives both workloads as a median with best and worst, the
program's shape, then the operations slowest first or the profiler's scopes
costliest first. The report stays with the scene (`Scene::last_profile`), so
the exec stack shows each entry's time from the same measurement without the
two tools talking to each other. The thread count covers recorded scopes
only: per-point kernels split their work inside one scope.

## Graph editor

`graph_editor` opens over the whole viewport in Animate (G, or Graph editor
on the marking menu), the scene dimmed beneath and the timeline live below.
It shows the editable channels of the selected controls that have keys, each
in its axis colour, and with each the curve every animation layer keys the
channel with, named for the layer (the first button of the bar, All layers
or Active layer, and Options show the active layer's curves alone), sampled from the engine (`Scene::curve_values`) so what
it draws is what USD evaluates. Taps select keys, drags move them on whole
frames, a drag from empty space draws a marquee, two fingers or Alt pan and
zoom; A and F frame, I keys, Delete removes. A second tap on a curve keys
it at the whole frame there. A bar at the plot's top right switches the
curves between Bezier and Hermite (those with selected keys, else every
shown one), sets the selected keys' tangent type, the side a type goes to (both, in or
out) and breaks or unifies them; T steps to the next type and B breaks or
unifies. The Graph ring sets tangents,
breaks and unifies them and sets extrapolation. It comes first in the
routing order while open, so the gizmo's marquee and touch posing stay out
of its way. Splines carry tangents and extrapolation; time samples move, key
and delete and stay samples.

Selected keys on spline curves show their tangent handles, each as long as
its tangent is wide, so a handle's end is a point of the curve's own
control polygon. A drag on an end sets the side's slope and, with weighted
handles on (the default), its length; a unified key's other side turns with
it, and Shift holds the handle to 45-degree steps on screen. The key row's
Frame, Value and Pre fields show what the selected keys share and take a
typed number; Pre makes keys dual-valued, and a dual key draws a second
mark for the value it arrives with, which drags on its own.

A drag authors nothing until it is let go: each move asks
`Scene::curve_preview` what the edit would make of the curve and draws that,
and hands the same edits to `Scene::preview_curves`, so the rigs read the
edited curves at every time and the pose, the ghosts and the trails follow
the drag; the release applies the edit as one undo step and drops the
preview as it lands. A motion trail's tangent handles preview the same way. The editor reads
its curves when the selection or the undo history moves (and every
`STALE_FRAMES` frames, for an edit the history never saw), not every frame,
and keeps each curve's sampled values until the curve or the view changes.

With Active layer on, a channel is replaced by the curve the active
animation layer holds for it (`layer_curve_path`: the layer's mover for
that avar, `inputs:value`), so keys land on the layer and not on the
blended result. Buffer curves keep each curve as it was before the editor
first changed it; they draw grey beneath the curves and Swap exchanges the
two (`CurveEdit::Replace`). Docked, the editor is a lane along the
viewport's bottom whose frame axis is the timeline's (`dock_plot`), and the
scene stays lit above it.

## Input

`ovrig-input` turns every device into pointer samples carrying position,
pressure, tilt, twist, hover and contact id, then into gestures:

| Gesture | Pen | Touch | Mouse and keyboard |
|---|---|---|---|
| Select, drag | tip | one finger | left button |
| Marking menu | barrel button, or press and hold | long press | right button, or held hotkey |
| Orbit, pan, zoom | drag from a navigation puck (bottom right) | two-finger rotate, pan, pinch, or the pucks | Alt with left, middle or right button; middle alone pans; wheel |
| Go to a view | tap a face, edge or corner of the view cube (top right), or its house for home; drag on the cube to tumble | the same | the same; Shift+V hides the cube |
| Frame selection | F | F | F |
| Scrub time | drag on timeline | one finger on timeline | drag on timeline |
| Select frames | not yet | not yet | Shift with a click or drag on the timeline |
| Move or copy keys | not yet | not yet | middle drag in the selected frames or on a key; Shift copies |
| Playback range | drag a range-bar handle, or its middle to slide it | one finger on the range bar | drag on the range bar |
| Play, step, jump | Playback ring on the marking menu | Playback ring | Space; Left and Right step a frame; Home and End jump to the range ends; comma and full stop jump between keys |
| Set key | Set key on the Playback ring | Set key on the Playback ring | S |
| Paint, sculpt, touchPose | tip with pressure | finger with contact size | left button, fixed pressure |
| Undo, redo | flick gestures on the workspace ring | two- and three-finger tap | Ctrl+Z, Ctrl+Shift+Z |

Tools receive gestures, never raw devices, so a tool written once works with
all three.

The wheel is a gesture too. `App::scroll` offers `Gesture::Scroll`, at the
pointer's last position, to the workspace's tools, and a panel that scrolls
takes it; when no tool does, the wheel dollies the camera. Tools are offered
a gesture in catalogue order, and the gizmo takes every drag it is offered
as a marquee, so the lists a drag scrolls come before it. Before a drag is
offered, the host asks each active tool whether a handle of its own is under
the pointer (`Tool::grabs`) and notes the answer in `Session::over_handle`:
the gizmo answers for its axes, planes, rings and centre, and the motion
trails, which come before it, leave such a drag to it. The free-rotate ball
is no answer, so a trail dot inside it is still picked.

### Text entry

Some tools need a typed value, such as an asset path, a prim path or a variant
name. They show an `ovrig-overlay` `TextField` in their viewport panel: a
single line with a caret and up to six completions under it, which a tap, a
click or Tab picks. While an active tool's `wants_text` is true, the shell
routes keys as `TextInput` (insert, backspace, delete, caret moves, Enter to
submit, Escape to cancel, Tab to complete) to `Tool::on_text` instead of the
hotkey map, lets keys repeat, and turns on the platform IME so a pen or touch
device shows its on-screen keyboard and committed IME text arrives as an
insert. Ctrl and Alt chords, and keys that type nothing, stay hotkeys, so undo
still works mid-edit. When no field is open, every key is a hotkey as before.

The hotkeys are the usdview plugin's where it had one. Undo is Ctrl+Z and
redo Ctrl+Shift+Z, Shift+Z or Ctrl+Y. A binding can be a hold
(`Action::Hold`): the shell reports the key coming up as well as going down
(`App::key_up`), the session's `Holds` say what is held, and losing the
keyboard lets go of them all; J (step snap) and X (grid snap) are holds. A
key can also mean one thing in an open editor and another in the viewport
(`Action::Tools`, the first command a tool takes): 1 to 5 make tangents
auto, spline, linear, flat or stepped and T breaks or unifies them, on the
graph editor's selected keys while it is open and else on the motion
trail knot's key, the picked knot's or the playhead's, of every spline
curve the selected controls have keyed there.

## Gizmos

The gizmo (`ovrig-tools::gizmo`) works on the selected controls' avars, never
on raw transforms. `Scene::control_frame` gives a control's world matrix, its
rigExec channel space and its channel values; the gizmo turns a world-space
drag into new avars (`world = avars * channel_space`, avars composed as
`S * R(order) * Rspin * T` in `ovrig_types::math`), previews them through
`Scene::set_overrides` so RigExec evaluates the pose without authoring it,
and on release writes only the channels that changed as one transaction. In
Animate that keys the current frame; in the rig workspaces it sets the
default value.

| | |
|---|---|
| Modes | Select only, Move, Rotate, Scale: Q, W, E, R, or the marking menu's Gizmo ring |
| Move | Axis arrows, plane squares and a screen-plane centre box; Ctrl on an axis moves in the plane across it |
| Rotate | Axis rings and a view ring; the angle accumulates, so a drag can wind past half a turn. The inside of the rings is a ball: a drag there turns the controls about the axis across the pointer's move, half a turn for a drag as long as the ball is wide, composed in world space from the pose at the press; step snap rounds the whole turn's angle |
| Scale | Axis boxes and a uniform centre box, by the cursor's distance ratio from the pivot; negative scale is prevented by default |
| Orientation | World, Object (the lead control) or Parent (its channel space): L goes between World and Object, as the usdview plugin's L went between Global and Local, and the menu cycles all three |
| Group pivot | Centre, Lead or Individual origins: Shift+P cycles |
| Step snap | In force while J is held, or switched on in the menu; a pen pressed firmly (pressure 0.9 and up) snaps for that drag. Steps are 1 unit, 15 degrees and a factor of 1, the plugin's |
| Grid snap | While X is held a move lands the pivot on the world grid (1 unit): an arrow along a world axis rounds that coordinate, a plane facing one rounds the other two, halves away from zero, and handles that are not the world's step the travel instead. It comes before step snap; rotating and scaling have no grid |
| Handle size | + and - step it a tenth, between 20 and 400 px from 90 |
| Cancel | Escape, or the platform cancelling the stroke, drops the preview |
| Marquee | A drag that starts off the handles selects the controls whose origins fall inside, and in Animate the controls of the touch regions it covers; Shift toggles, Ctrl or the eraser removes |

Point, edge and surface snapping, pivot editing, gimbal rotation and
Preserve Children follow once `ovrigScene` exposes evaluated geometry and
rest spaces.

## Timeline and playback

`Session` owns the clock. It plays whole frames at the scene's rate over the
playback range, which sits inside the scene's range and is the pair of inner
handles on the range bar along the timeline's bottom (Maya's range slider):

| | |
|---|---|
| Real time | Skips frames to keep pace with the wall clock (default) |
| Every frame | Plays each frame once, however long it takes, and drops the backlog |
| Loop or once | Loops by default; once stops on the last frame, and Play starts it again from the first |
| Measured rate | While playing, the ruler shows the rate playback reaches beside the scene's rate |

The timeline's lanes come from the active workspace. The key lane shows the
selection's keys from `Scene::key_times`, on the active animation layer
alone where the rig has layers (`key_shift::LaneKeys`: the avars' own keys
and the other layers' are left out, and a channel the active layer does not
move yet has none), which is also what the key jumps and the key drags
keep to; the cache strip shows
`Scene::frame_states` per frame in the old cache strip's colours: cached
green, evaluating blue, stale red, not evaluated grey. Setting a key writes
every transform avar of the selected controls at the current frame as one
undo step.

### Background warming

`ovrigScene` keeps a frame per rig for every whole time it has evaluated
with nothing held over the stage's values (no override, no curve preview),
and shows a kept frame again without evaluating. `ovrig_scene_warm` fills
that ahead of the playhead (`warm.h`): on the thread that owns the scene it
freezes each rig's program (`RigExecFreezeProgram`), samples the inputs of
the nearest frames not yet kept (`RigExecSampleFrameInputsWithBurstCache`,
ahead before behind, until the call's budget is spent; the app gives it 2 ms
a frame, and a sample that runs over, as a frame of the biped does at about
6 ms, is paid off by the next calls sampling nothing), and
hands the values to background workers, which evaluate them
(`RigExecEvaluateFrozen`) on workspaces of their own, at below-normal
priority, and hand the frames back. A worker never sees the stage or an
evaluator, and a frame RigExec will not evaluate that way is left to be
evaluated when it is shown.

There are no locks in it: each worker has a single-producer,
single-consumer ring in each direction, a job belongs to whichever side
holds its pointer, and the owner never waits; it collects what has come
back on its next call. Any stage change voids every kept frame and cancels
the jobs in flight, whose results are dropped by their epoch; nothing warms
while an override or a curve preview is held or a commit has the scene.
After a stage change the program usually stands, and the snapshot is kept
with the moved avar values carried as a patch
(`RigExecCaptureFrozenAvarPatch`); the chain bindings and the burst sample
cache are made again. That costs the owner one long frame (about 65 ms on
the biped; about half a second the first time, when the program is frozen),
so it waits until eight calls have passed with no further change, and
freezes in one call and starts sampling in the next.
`OVRIG_WARM_WORKERS` (0 to 4; by default a quarter of the cores, at least
one) and `OVRIG_WARM_CACHE_MB` (1024 by default; the frames farthest from
the playhead go first) are read when the scene opens.

Frame selection and key drags follow rigExec's usdview timeline. Shift with
a click or a drag selects a span of whole frames, both ends in it, and
leaves the playhead alone; a plain press drops the span and scrubs. A
middle drag that starts in a span holding keys moves those keys, one that
starts on a key mark moves that key, and any other scrubs and keeps the
span. Shift at the press makes it a copy. The timeline only reports the
drag (`take_key_move`); `ovrig-tools::key_shift` applies it to every curve
the lane shows as one undo step, Move Keys or Copy Keys, with each key's
value and tangents kept. It is all or nothing: a moved key may land on a
frame another moved key leaves but on no other key, a copy on no key at
all, and a refusal names the frame. A span moves with its keys. Pen and
touch have no gesture for either yet. The outer handles that edit the
scene's own range, and sound, come with milestone 3.

## Folder layout

```
ovrig/
  CMakeLists.txt          C++ libraries and their tests (added from the root CMakeLists)
  Cargo.toml              Rust workspace
  docs/                   this plan and the parity map
  checks/                 `--script` checks run on real rigs, and the layered arm they use
  libs/
    ovrigAbi/include/ovrig/abi.h
    ovrigScene/           include/ovrig/scene.h, src/
    ovrigRender/          include/ovrig/render.h, src/, backends/{null,ovrtx,metal}/
    ovrigDeform/          include/ovrig/deform.h, src/ (Warp kernel sources for AOT arrive with milestone 3)
    ovrigGraph/           include/ovrig/graph.h, src/, thirdparty/noodles/
    tests/                C ABI tests (ctest)
  crates/
    ovrig-types  ovrig-sys  ovrig-core  ovrig-input  ovrig-overlay
    ovrig-scene  ovrig-render  ovrig-deform  ovrig-graph
    ovrig-viewport  ovrig-timeline  ovrig-tools  ovrig-workspace  ovrig-app
  tools/check_layers.py   the boundary check (run by bin/lint and CI)
  layers.json             the allowed crate edges, unsafe files, header includes and library links
```

## Building

C++: the root `CMakeLists.txt` adds `ovrig/` when `RIGEXEC_BUILD_OVRIG` is on
(the default). `ovrigAbi`, `ovrigRender` (null backend), `ovrigDeform` and
`ovrigGraph` build in the USD-free configuration too; `ovrigScene` needs
`RIGEXEC_WITH_USD`. `OVRIG_WITH_OVRTX=ON` with `OVRTX_ROOT` and `OVSTAGE_ROOT`
enables the ovrtx backend ([ovrtx.md](ovrtx.md)), `OVRIG_WITH_WARP=ON` with `WARP_ROOT` the preview kernels; the Metal
backend builds on Apple platforms. On Windows `ovrigRender` links `d3d12`,
`dxgi` and `d3dcompiler` for the D3D12 presenter.
`OVRIG_WITH_VULKAN_PRESENTER=ON` adds the Vulkan presenter. It needs the
Vulkan headers and `glslc`, which compiles its two shaders at build time,
and opens the loader at run time.

The noodles core builds as `ovrigNoodles`, a static, position-independent
archive linked privately into `ovrigGraph`; it carries the vendored marker so
the repository's own lint rules skip it.

Rust: `cargo test --manifest-path ovrig/Cargo.toml` builds and tests every
crate with the null backends. Two features switch to the C++ libraries:
`native` links `ovrigRender`, `ovrigGraph` and `ovrigDeform`, and
`native-scene` adds `ovrigScene` (an OpenUSD build). Both read the libraries
from `OVRIG_NATIVE_LIB_DIR`, normally `<build>/ovrig/lib`. A Cargo build
script's run path does not reach the crates that depend on it, so running a
native build needs that directory on the loader path too: `LD_LIBRARY_PATH`
on Linux, `PATH` on Windows, `DYLD_LIBRARY_PATH` on macOS.

```
cmake -S . -B build -G Ninja -DRIGEXEC_WITH_USD=OFF
cmake --build build --target testOvrigHeaders testOvrigGraph testOvrigRenderNull
export OVRIG_NATIVE_LIB_DIR=$PWD/build/ovrig/lib LD_LIBRARY_PATH=$PWD/build/ovrig/lib
cargo test --manifest-path ovrig/Cargo.toml --features ovrig-app/native
cargo run --manifest-path ovrig/Cargo.toml -p ovrig-app -- --workspace rig.graph
cargo run --manifest-path ovrig/Cargo.toml -p ovrig-app -- --workspace rig.graph --frames 24
```

`ovrig` opens a window. `--headless`, or `--frames N`, runs without one: it
plays the frames through the viewport, timeline and workspace host and prints
which renderer it used and why, which is how CI runs it. Building with
`--no-default-features` leaves the window out and always runs headless.

## Milestones

1. **Base (this branch).** Architecture, folders, build files, C ABIs and Rust
   traits with null implementations, the boundary checks, the noodles core
   moved under `ovrigGraph`, the usdview tooling removed.
2. **Viewport.** Window and event loop, the ovrtx backend end to end
   (load, pose publication, pick, selection), `ovrigScene` over RigExec, camera
   navigation, the timeline with playback and the frame cache, gizmos and the
   picker.
3. **Animate.** Marking menus, avar HUD, keying, animation layers, graph
   editor, cache strip, IK/FK and space match, touchPose, playblast.
4. **Rig.** Layer stack, opinions, composition arcs, exec stack, deformer
   toggles, volume weights and painting, shapeEditor and pose readers,
   profiler, and the Graph workspace on `ovrigGraph`.
5. **Metal.** The macOS backend to parity with the ovrtx feature set ovRig uses.
6. **Assistant.** The AI Assistant's local MCP server, hosted by the app.
