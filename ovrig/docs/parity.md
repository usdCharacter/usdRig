# Parity map

Every tool of the retired usdview toolset, with where it lands in ovRig. The
retired sources stay readable on `main` (last at `64823a9c`) and are the
behavioural reference when each tool is ported: each `*Model.py` holds the
Qt-free logic and its tests in `tests/python/` pin the behaviour to match.

Columns: **Home** is the crate module (all in `ovrig-tools` unless named);
**Workspace** is where the tool is on by default; **Surface** is how it shows
up, given that only the viewport and the timeline are panes.

## plugin/rigExecUsdview

| Retired modules | Tool | Home | Workspace | Surface |
|---|---|---|---|---|
| `gizmoModel`, `gizmoUI`, `gizmoDrag`, `gizmoFrames`, `gizmoRotation`, `gizmoScreen`, `gizmoSnap`, `gizmoTargets`, `gizmoSettings`, `gizmoPreview`, `gizmoPerformance`, `gizmoWidgets`, `gizmoIcons` | Gizmos (translate, rotate, scale, preview while dragging). Ported: the three modes, World/Object/Parent orientation, Centre/Lead/Individual pivots, step snap, handle size, Escape, one undo step per drag. Still to come: grid, point, edge and surface snap, pivot editing, gimbal rotation, Preserve Children | `gizmo` | Animate, Rig | Viewport manipulator; settings on its marking menu |
| `gizmoMarquee` | Marquee selection (ported) | `gizmo` | Animate, Rig | Viewport drag off the handles |
| `controlPicking` | Control picking | `viewport` crate, pick routing | all | Viewport tap |
| `pickerModel`, `pickerScene`, `pickerUI`, `pickerHoverModel`, `pickerHoverUI` | Picker. Ported: the `RigPicker` panels and buttons (select, switch, decoration; circle, ellipse, hexagon, triangle, trapezoid, polygon and bezier shapes with rotation), IK/FK modes and visibility, click and marquee selection with Shift, Ctrl and the eraser, Alt for the mirror side, switch buttons keyed as one undo step (matched first on an IK/FK switch), and the hover tabs: move, collapse, Shift-drag to scale, middle-drag to fade one tab or the knob to fade them all, and the Zero Ctrls and Ctrl Vis commands. Still to come: a menu for switches with more than two values, saving the layout per user, Ctrl+A, Ctrl+I and the 1 to 9 panel keys | `picker`, `picker::hover` | Animate | Tabs drawn in the viewport, one per panel, toggled with P; they replace the old docked picker and hover window. A tap replaces the old double-click on a handle or the knob |
| `markingMenuModel`, `markingMenuUI`, `markingMenuDefs` | Marking menus | `ovrig-overlay` `marking_menu`; definitions per tool | all | Radial overlay |
| `avarEditorModel`, `avarEditorUI`, `avarDock`, `avarWidgets` | Avar editor. Ported: the lead control's rig channels (translate, rotate and scale, then its own dials, then config) with the value at the current time, unit and range; dragging a row scrubs it with a preview and keys it on release as one undo step, Shift for fine steps; tapping a value types a new one, tapping a switch flips it; driven, config and non-number channels read only; Reset avars to the rest values as one step. Still to come: several controls at once, keying all channels, and the channel sets and filters | `avar` | Animate | Contextual HUD beside the selection; Avars ring on the marking menu |
| `animLayerModel`, `animLayerMath`, `animLayerScrub`, `animLayersUI`, `mungLadder` | Animation layers. Ported: the rig's stack read from its `RigExecAnimLayer` prims, top first, with blend, colour, influence (and whether it is keyed), mute, solo and lock; picking the active layer; mute, solo and lock as one undo step each, with the layers' movers switched on or off so the mix follows; dragging the influence with a preview, written once on release and keyed when the influence is keyed, Shift for fine steps, Escape to drop it. Still to come: keys landing on the active layer, add, duplicate, reorder, delete and merge down, saving the active layer and the key-the-animating-layer setting in the stack's customData, rename, colour and blend changes, influence key and clear, export, the graph editor's active-layer view, and the mung ladder's step readout | `anim_layers` | Animate | The layer stack at the bottom left of the viewport; a Layers ring on the marking menu |
| `graphEditorModel`, `graphEditorUI`, `graphModel`, `graphCanvas`, `graphScreen`, `pathCurveModel` | Graph editor (curves) | `graph_editor` | Animate | Full-viewport overlay, or docked as a timeline lane |
| `timelineModel`, `timelineUI`, `timelineKeysModel`, `timelineKeysUI`, `playbackDriver` | Timeline, keys, playback. Ported: scrub, play range and its handles, loop or once, real time or every frame, step, key jumps, the key lane, the measured rate. Still to come: dragging keys, editing the scene's range, sound | `ovrig-timeline` | all | The timeline pane |
| `cacheStripModel`, `cacheStripPanel`, `cacheStripUI`, `cacheTimelineOverlay` | Frame cache strip (ported, in the old colours; the native scene reports ready and stale frames, and background warming comes next) | `ovrig-timeline` `cache_strip` lane | all | Timeline lane |
| `playblastModel`, `playblastUI` | Playblast | `playblast` | Animate | Marking menu command; progress HUD |
| `ikfkMatch` | IK/FK match and switch. Ported: limbs found from their match constraints, matched switches from the values the rig publishes (pin and twist zeroed for FK), one undo step for any number of limbs, keyed in Animate, from the marking menu and the picker's IK/FK switches. Still to come: switching a limb when a gizmo grabs a control of the half that is not driving it, and drawing that half's controls on the joints | `ikfk` | Animate | Marking menu on a limb's controls, and the picker's IK/FK switches |
| `spaceMatch` | Space match and switch. Ported: switches found from each `RigExecSpaceSwitch`, matched switches from the rows the rig publishes in `spaces:matchValues` (scale and rig-written channels left alone), one undo step keyed in Animate and rest values in the Rig workspaces, from a Space ring in the marking menu with the current space marked, and a chip naming the space. Still to come: switching several controls in one step, and a picker or gizmo shortcut for it | `space_switch` | Animate | Space ring in the marking menu, and a space chip on a control |
| `layerStackModel`, `layerStackUI` | Layer stack, muting, edit target. Ported: the sublayer tree with muted branches still shown, muting and unmuting a branch as session state with its unsaved edits kept, the edit target (moved to the root when muting turns it off), unsaved-edit marks, and the same acts on the marking menu. Still to come: saving layers, adding, removing and reordering sublayers | `layer_stack` | Rig: Prim and Layer; badge in all | Layer tree drawn in the viewport; edit-target badge in every workspace |
| `layerOpinionsModel`, `layerOpinionsUI` | Layer opinions. Ported: every opinion of the selected prim grouped by layer, strongest first, metadata then properties, attribute defaults with their key counts, connections and relationship targets, overridden opinions dimmed (an over and an additive list op override nothing), the session layer and referenced layers shown read only, and clearing one opinion from its own layer as one undo step, by its cross or the marking menu. Arcs are edited in Composition arcs. Still to come: typing a new value into a row, sublayer and relocate rows, and removing a prim spec | `layer_opinions` | Rig: Prim and Layer | Panel of the selected prim's opinions, drawn in the viewport |
| `compositionArcsModel`, `compositionArcsUI`, `outlinerArcMenu` | Composition arcs. Ported: the selected prim's references, payloads, inherits, specializes and variant sets in every layer that is on, grouped by layer in list op order with each arc's arm, asset, target, time offset and selected variant; adding one to the edit target as strongest (prepend) or weakest (append) from a form that suggests the usd files beside the edit target and the asset's or stage's prims, refuses composition cycles and bad paths while typed, and asks once before keeping an asset that does not open; making an arc stronger or weaker and removing it in its own layer, each one undo step, from the panel or the marking menu. Still to come: editing an arc in place, switching a variant selection, arcs in the session layer, sublayers and relocates | `composition_arcs` | Rig: Prim and Layer | Panel of the selected prim's arcs and an add form in the viewport; arc commands on the marking menu |
| `execStackUI` | Exec stack. Ported: the rig's evaluation order as its compile left it, compiled movers and constraints by stack slot, then solvers with the joints they declare, then the operations set aside with the compile's reason; each row's slot, type, name and what it writes, disabled entries dimmed; scoped to the indexed rigExec space; the old type groups as a filter, find on type, name and targets, a tap selecting the row's prim, and stepping between rigs. Each entry's time shows once the profiler has measured the rig. Still to come: reordering | `exec_stack` | Rig: Rig | List at the bottom right of the viewport, scoped to the indexed space; Exec stack ring on the marking menu |
| `deformerTogglesUI` | Deformer toggles. Ported: every mover that writes a prim's points, grouped by that prim, turned on or off, soloed (also by Alt and a tap), all on, all off and inverted per mesh, every toggle an `inputs:enabled` opinion in the session layer that is not an undo step, and Reset clearing them so a deformer the asset ships off stays off. The text filter becomes the panel's scope to the selected mesh, and a badge in Rig: Rig and Animate counts the toggles still held | `deformer_toggles` | Rig: Rig, Animate | Panel of the selected mesh's deformers drawn in the viewport; marking menu |
| `volumeWeightModel`, `volumeWeightUI`, `weightViewport` | Volume weights and weight overlay | `weights` (previews through `ovrig-deform`) | Rig: Rig | Viewport paint with pressure; falloff HUD |
| `profilerModel`, `profilerUI` | Profiler. Ported: measured on demand, never by itself; the shown frame evaluated again and frames across the time range, each as a median with best and worst; the compiled program's operation count, longest dependency chain, clusters and threads that recorded a scope; the operations slowest first and the profiler's scopes costliest first, with bars; a tap on an operation selecting its prim; times on the exec stack's rows; 10, 30 or 100 runs; and the Chrome trace saved where typed. Nothing is authored. Still to come: the drag and authored-edit workloads, which need a control to move | `profiler` (the model moved to `tools/profilerModel.py` for `rigexec_schedule.py`) | Rig: Rig | Panel at the bottom left of the viewport; Profiler ring on the marking menu that measures |
| `viewCubeMath`, `viewCubeUI`, `viewAxisMath`, `viewAxisUI` | View cube and axis | `ovrig-viewport` `view_cube`, `view_axis` | all | Viewport corner widgets |
| `rigExecUndo`, `editorExtension`, `sessionRegistry` | Undo, edit target, host hooks | `ovrig-core` commands, `ovrigScene` transactions | all | Gestures and hotkeys |
| `imagingHandle`, `stageViewReady`, `rigExecUsdview`, `sitecustomize`, `pathSpelling`, `panelIcons` | usdview hosting glue | not ported: replaced by `ovrig-app` and `ovrigScene` | none | none |
| `assistantUI`, `usdRigAssistant/` | AI Assistant and its MCP server | `assistant` | all | Overlay chat; the MCP server runs in the app |

## plugin/touchPose

| Retired modules | Tool | Home | Workspace | Surface |
|---|---|---|---|---|
| `touchPoseModel`, `touchPoseUI`, `touchPoseNative`, `touchPoseUsdview`, `touchpose/` | Touch Pose. Ported: the rig's touch regions read from `RigExecTouchRegions` and cast against the posed mesh in `ovrigScene`; a tap on a region selects its control by the picker's rules (Shift toggles, Ctrl or the eraser removes), a tap on bare skin clears, a tap off the character is left to the viewport; the marquee takes the regions it covers; hover lights a region and selected regions are outlined in their colour; stands down during a drag and while playing. Still to come: painting and saving regions, select all, clear and invert, the marking menu on a region, region heat through `ovrig-deform`, and export | `touch_pose` | Animate | Taps and hover on the character, pen and touch first-class; the gizmo's marquee |
| `touchPoseVoice` | Voice commands for Touch Pose | `touch_pose::voice` | Animate | Push-to-talk on the marking menu |

## plugin/shapeEditor

| Retired modules | Tool | Home | Workspace | Surface |
|---|---|---|---|---|
| `shapeEditorModel`, `shapeEditorUI`, `shapeEditorUsdview` | Shape editor. Ported: every `RigExecPoseInterpolator` with its driver and poses (neutral first), each pose's live weight from the rig's published values, the corrective's blend input it drives, and its switch (`inputs:enabled`, one undo step); a count of interpolators, poses, those driving a corrective, those firing and those off; find by any words in any order; firing only; open and close all; a tap selects the driver. Still to come: sculpting corrective deltas with pressure, previewed through `ovrig-deform`, adding and removing poses and correctives, and mirroring | `shape_editor` | Rig: Rig | A list at the top right of the viewport; the marking menu's Shapes ring |
| `poseReaderModel`, `poseReaderOverlay` | Pose readers. Ported: each pose's reader from the engine (twist axis and a side vector in the driver's parent frame, reach, falloff, type), drawn at the driver as a cone for swing and whole poses and a fan for twist poses, brighter with weight, with the driver's axis where it points now; drawn for the selection and open rows, firing interpolators, all or none. Still to come: spheres for translation poses and the falloff ring | `shape_editor::pose_readers` | Rig: Rig | Drawn in the viewport at each driver; the Shapes ring's Pose readers ring |

## plugin/usdNoodles

| Retired parts | Tool | Home | Workspace | Surface |
|---|---|---|---|---|
| `native/noodles` core (layout, spatial index, link geometry) | Graph model and layout | `ovrigGraph` (moved, kept) | Rig: Graph | none (library) |
| `native/noodles` GL renderer, shaders, font atlases | Graph drawing | rebuilt on the overlay draw list | Rig: Graph | Full-viewport overlay |
| `model/`, `viewmodel/`, `view/`, `api/`, `models.py`, `nodeFactory.py`, `nodeGraph*.py`, `nodeLayout.py`, `pinNames.py`, `pinUtils.py`, `schemaGraphHints.py`, `apiSchemas.py`, `_schema_pin_names.py` | Graph authoring: nodes from prims, pins from properties, links from connections and relationships, folding, renames, values | `noodles` | Rig: Graph | Full-viewport overlay |
| `nodeLibs/`, `nodeLibraries.py`, `widgets/nodeCreationHotbox.py`, `widgets/libraryToggleMenu.py` | Node creation | `noodles::create` | Rig: Graph | Marking menu and type-ahead HUD |
| `undoHistory.py`, `usdNoticeHandler.py` | Graph undo and stage notices | `ovrig-core` commands, `ovrigScene` change notices | all | none |
| `widgets/minimap.py`, `widgets/groupSticker.py`, `widgets/statusOverlay.py`, `widgets/hotkeyPopup.py` | Minimap, stickers, status, hotkeys | `noodles::overlay` | Rig: Graph | Overlay corners |
| `widgets/keyBindingDialog.py`, `noodlesPreferences.py`, `noodlesSettings.py` | Settings and key bindings | `ovrig-input` input map; `noodles` settings | Rig: Graph | Marking menu settings ring |
| `host/usdview/` | usdview host | not ported | none | none |

## Engine coverage that left with the tools

These suites tested engine behaviour through a tool module and were removed
with it. Each returns as a RigExec test (C++ or `python/rigexec`) before the
tool that borrowed it is ported:

`test_auto_clavicle`,
`test_anim_layer_engine`, `test_pose_reader_viz`, `test_rest_migration`, and
parts of `test_rigexec_undo` and `test_rigexec_panel_undo`.
`test_ikfk_match` returned as the IK/FK limb checks in `testOvrigScene`, which
switch the biped's left arm matched and check its wrist holds.
`test_space_match` returned as the space switch checks in `testOvrigScene`,
which move the space switch example's hand onto its cart, matched, and check
it holds.
