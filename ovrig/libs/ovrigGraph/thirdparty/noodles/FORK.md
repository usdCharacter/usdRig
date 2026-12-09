# usdNoodles fork record

usdNoodles started as two upstream codebases. Both are now forks: nothing is
synced from either upstream any more, and changes land here only. Terms and
attribution for both bases are recorded in `NOTICE`, `THIRD_PARTY_NOTICES.md`
and the text files next to this one; this file records only where the code
came from and how it has moved since.

## Bases

| Part | Upstream | Base revision | How it arrives |
| --- | --- | --- | --- |
| C++ node-graph core (`noodles`) | `facebookexperimental/noodles` | `ff5d473f10e8c37ceaf0da11ea7cb80805bc8314` | Vendored under `native/noodles/` and built by `native/CMakeLists.txt`; nothing is downloaded |
| Python editor (this directory) | OpenUSD PR #4156, `pxr/usdImaging/usdNoodles` | `4b753359d308d7d0416dcee464e1c7d130bc39dc` | Localized into `plugin/usdNoodles/` and edited in place |

Upstream is no longer synced. Do not merge, cherry-pick or re-vendor from
either upstream without recording the change in the divergence list below.

## Divergence so far

### Stage 1: removals and untangling

Removed outright:

- The prim registry: `usd/UsdPrimRegistry.{h,cpp}` and
  `bindings/wrapUsdPrimRegistry.cpp`.
- The C++ undo binding `bindings/wrapUndo.cpp`; undo is the Python
  `Editor`/`Journal` history.
- TouchPose: `touchPose.py`, `nodeLibs/touchPoseLibrary.py` and their tests,
  replaced by typed touch regions.
- Blueprint and JSON graph modes: `nodeGraphBlueprint.py`,
  `nodeGraphBpContainer.py`, `nodeGraphJson.py`, `scopeEndpoints.py` and the
  sample graphs under `assets/` (`body_graph.json`, `body_graph2.json`,
  `my_nodes.json`, `test_single_node.json`).

Restructured:

- One `LinkKey` (`graphview/keys.py`, now `model/internal/keys.py`)
  replaces the two copies in `graphview/model.py` and
  `graphview/selection.py`.
- Pin-name rules moved to `pinNames.py`, breaking the
  `pinUtils` / `_schema_pin_names` cycle; `selection` and `intents` no longer
  import each other in a cycle.
- `widgets/groupSticker.py` authors through an `EditSticker` intent on the
  `Editor`, so backdrop edits are journaled and undoable.
- `graphview/editing.py` maps screen to world positions with a tuple helper
  instead of `QtCore.QPointF`.

### Stage 0: the target layout

- Empty sealed packages `model/`, `viewmodel/`, `view/`, `api/` and `host/`.
  Each exposes only `api.__all__`; everything else lives under `internal/`.
- `tools/check_graphview_layers.py` enforces the target layer map
  (`tools/usdNoodlesLayers.json`), the public surface
  (`tools/usdNoodlesApi.json`) and ratchets that may only fall.

### Stage 2: ports

- The model reaches usdview only through `SettingsPort`, `HistoryPort`,
  `EditTargetPort` and `SelectionSink` (`model/internal/ports.py`), with
  usdview adapters in `host/usdview/`.

### Stage 3: the graph document

- The graph's state moved out of `graphview/model.py` into the model layer:
  `GraphModelState`, `GraphDelta` and its ops, and `ChangeSet` live in
  `model/internal/state.py`, with the bounds helpers they need in
  `model/internal/geometry.py`. `graphview/keys.py` moved to
  `model/internal/keys.py`. All are imported from `UsdNoodles.model`.
- `model/internal/document.py` adds plain, frozen `NodeRecord`, `PinRecord`,
  `LinkRecord` and `GroupRecord` and a `GraphDocument` over them.
  `GraphModelState.document` answers one per revision.
- Population and reconciliation read a stage and return deltas
  (`model/internal/usd/populate/`): `nodeGraphStage.load` and
  `stage_adapter.validateNodesAgainstStage` apply them. A load now builds
  every node before inserting any.
- `model/` imports `native.core` only, behind a guard, so it imports without
  the extension, Qt, OpenGL or the renderer.
- `NodeModel` no longer subclasses the native `NodeData`: it is a facade
  over one (`NodeModel.native`), and forwards every bound field it does not
  define to it. `NodeGraph` no longer subclasses the native `GraphModel`; it
  lays nodes out through the free `layoutNode` and answers
  `getConnectedNodeIds` from its Python links. `NodeGraphStage.load` no
  longer calls `GraphModel.clear()`, which only ever cleared the native base.
- The graph exists twice instead of three times: the Python graph and the
  renderer's mirror. The live node, port-highlight, text and icon passes and
  the port hit-test hand the bindings a `LiveGraph` (`graphview/live_graph.py`)
  whose `native` is the mirror, and copy laid-out nodes into it with
  `Renderer.sync_layout`. `GraphModelState` no longer syncs a native graph on
  commit, and `_rebuildConnectionCache` is gone: the mirror builds its
  connection index with each candidate.
- The model-bound files read the host's stage and time through a `StagePort`
  (`model/internal/ports.py`) that the view answers from its usdview api;
  `_isStageViewMidTeardown`, a usdview app-controller query, moved to
  `graphview/view.py`.

### Stage 4: one write path

- The intents, the `Editor`, its journal and the prim authoring code moved
  into `model/internal/edit/` and are imported from `UsdNoodles.model`
  (`intents`, `Editor`, `EditObserver`, `Journal`, `authoring`).
  `nodeActivation.py`, `primAuthoring.py` and `primRename.py` became
  `authoring/activation.py`, `prims.py` and `rename.py`. The schema writes
  left `apiSchemas.py` for `authoring/schemas.py`, `write_node_position`
  left `models.py` for `authoring/positions.py`, the title-fold write left
  `NodeModel` for `authoring/expansion.py`, and `write_value` and the value
  drag's opinion capture left `noodlesValues.py` for `authoring/values.py`.
  `noodlesValues` keeps the value model (types, packing, editability) and
  authors nothing.
- The `Editor` takes the stage, its ports (`record`, `library_for`, `warn`)
  and a registry. It never receives a view. It reaches the canvas through the
  `EditObserver` port, which `graphview/editing.py` implements as
  `ViewEditObserver`. `editor_for_view` and `view_editor` compose it, and
  replays get an observer for the view that undoes or redoes.
- Every view has an `Editor`; one built without gets one on first use. The
  legacy `GraphView` write paths for views without one are gone: activation
  undo, delete, rename undo, the connection fallbacks
  (`_make_connection_edit`, `_make_reconnect_edits`,
  `_resolveConnectionEndpoints`, `_deleteOldConnection`, `_abortConnection`),
  position restore and `_authorNodePosition`, and the layer-routing helpers
  (`_editOnLayer`, `_runLinkOperationOnLayer`, `_groupLinksByLayer`,
  `_buildConnectionKwargs`). Without a `Usd.Stage` a gesture only updates
  the display, cancels or warns; it never writes.
- New intents: `SetExpansion` (a title fold; no history step, never raises),
  `SavePositions` (the save-time flush of positions into the layer being
  saved), and `PreviewValue` / `EndValuePreview` (a value drag authors live
  and becomes one undo step, or restores what it replaced, through a
  `ValuePreview` handle the gesture keeps). Deleting the selection
  (`Delete`) and moving nodes (`SetPositions`) became intents earlier in
  this stage; values, renames, backdrops, API schemas and connections
  already were. The rename status constants (`RENAMED`, `NAME_TAKEN`, ...)
  live in `intents`.
- `NodeModel`'s `position` and `type` setters and its title fold only
  change the display; the gestures behind them send `SetPositions` and
  `SetExpansion`.
- Node libraries describe and resolve, and author nothing. `node_spec`
  returns an `intents.NodeSpec` (type, base name, attributes, API schemas
  to prepend, status and failure messages) that `Create` authors through
  `authoring.PrimAuthor.create_from_spec`; `Editor.creation_library` creates
  as a given library describes. `create_node` stays as the
  hook for an external library a `NodeSpec` cannot describe, and runs inside
  the `Create` transaction. `create_connection` and `delete_connection` are
  no longer part of `NodeLibrary`: `Connect`, `Disconnect` and `Reconnect`
  author the list ops, and a library only resolves endpoints
  (`prepare_connection_removal`, `_resolve_attr`, `_resolve_endpoint_path`)
  and validates (`can_connect`).
- A rename's undo and redo keep the prim where it stood among its siblings
  (`Sdf.NamespaceEdit.same` in the journal's namespace patches), as the
  rename itself does; before, a replayed rename moved it to the end.
- R13 in `tools/check_graphview_layers.py` allows Usd/Sdf writes only in
  `model/internal/edit/`, and counts a use of `authoring` outside the model
  as a write. The count (`usd_writes_outside_edit`) is 0, and no file is
  allowlisted to reach into `model/internal/`.

### Stage 5: the view model

- `viewmodel/` holds `GraphEditorViewModel`: the viewport (zoom, pan and its
  animation), the selection and marquee, the pointer, hover, link-drag,
  reconnect, edit and navigation state, the display toggles, the per-frame
  settings (`ViewSettings`) and the `Keymap`. `handle(InputEvent)` applies
  an event and returns the intents it produced; model writes go to the
  injected editor. Pan, zoom, node drag (one `SetPositions` on release),
  marquee and the keymap run headless; the gesture state records stay
  internal.
- `graphview/frame.py` moved to `viewmodel/internal/frame/` as
  `FrameBuilder.build(viewport, interaction_state)`; `FrameSource` and
  `capture_from_view` are gone. The widget's adapters moved to
  `graphview/canvas_inputs.py` as `WidgetCanvas`, the canvas the widget
  hands its view model. `Selection` moved from `graphview/selection.py`.
- `GraphView` creates `view.viewModel` and no longer keeps that state.
  `graphview/view_state.py` installs properties that forward the old
  attribute names (`zoom`, `draggingNodes`, `_cachedLinkLineWidth`, ...) to
  the view model, so the widget and its handlers behave as before.
- `GraphWidgetBase` moved from `interaction.py` to `interaction_events.py`,
  which breaks the `interaction` / `interaction_events` import cycle.
- In this stage `view.*` attributes used outside the view layer fell only
  from 372 to 352, and the handlers still read the widget through the
  forwarding properties. Stages 6 and 7 finished the job: the handlers take
  the `EditorSession`, which owns the view model and reaches the widget only
  through `CANVAS_PORT`, and the count is now 3, all in `undoHistory.py`,
  whose replay hooks still name the session `view`.

### Stage 6: the thin view (every canvas pass is gated or fed by the frame; see the second review follow-up for what still reads the session)

- No import cycles are left. `auto_layout_nodes` moved from
  `graphview/model.py` to `graphview/editing.py`, since it sends a
  `SetPositions` edit, which broke `editing` -> `model` -> `stage_adapter`.
  The record-to-native link copy the mirror build and the temporary link
  share moved from `graphview/render.py` to `graphview/live_graph.py`
  (`populate_link`), which broke `render` <-> `render_links`.
- The Qt mapping gathers in `graphview/interaction_events.py`: the mouse
  handlers' per-event phases (`press_*`, `move_*`, `release_*`,
  `double_click_gesture`), the value-cell cursor and property-tooltip
  helpers and `start_refresh_timer` moved there from `interaction.py`,
  which keeps the picking queries and the gesture cores. The `view.*`
  attributes used outside the view layer fell from 342 to 312.
- The view-based paint adapters that the frame passes had replaced are
  gone: `paintLinks`, `_renderRelationshipArrowheads`,
  `_renderDanglingIndicators`, `_renderTemporaryLink` and
  `_relationshipArrowheadPoints` (`render_links.py`), `paintStatusOverlay`
  and `paintMarquee` (`render_overlays.py`) and `_paintNodeCreationHotbox`
  (`render_hotbox.py`). Their tests moved from
  `testUsdNoodlesGraphViewRelationships.py` to
  `testUsdNoodlesRenderLinks.py`, which drives `render_links.draw` with a
  frame. `paintNodes` and `paintText` went later in this stage (see the
  last bullets).
- `GraphView` is split in two (the names below are where they stood
  before the handlers moved out of `graphview/`; see the last bullets).
  `api.EditorSession`
  (`api/internal/session.py`) owns the graph, the view model, the
  `Editor`, the command registry, the stage sync and the host ports, and
  the graphview handlers (`interaction.py`, `editing.py`, `selection.py`,
  `model.py`, `stage_adapter.py`, `intents.py`) take it instead of the
  widget. `view.GraphCanvas` (`view/internal/canvas.py`) is the Qt widget:
  it maps events, paints and owns the render resources, overlays and
  text inputs. `graphview/view.py` composes the two as `GraphView`, and
  `graphview/compat.py` forwards every session-owned name from the widget
  to `view.session`. The session reaches the widget only through the 48
  names in `CANVAS_PORT` (Qt calls, popups, render caches and the
  text-input widgets). `graphview/view_state.py` is gone; its forwarding
  table moved to the session. The `view.*` attributes used outside the
  view layer fell from 312 to 4; session-side code reaches 47 canvas-port
  names.
- `viewmodel.api` no longer exports `Selection` or `ViewSettings`. The
  session takes the setting names from `GraphEditorViewModel.SETTING_KEYS`
  and the graphview handlers make empty selections from the view model's
  own (`graphview/selection.py` `empty_selection`). The `Selection` tests
  moved to `testenv/viewmodel/testUsdNoodlesViewModelSelection.py`; the
  `PrimTreeAdapter` tests stay in `testUsdNoodlesSelection.py`.
- `view.api` exports `make_resources()` (`view/internal/resources.py`):
  the renderers, render managers and profiler a canvas paints with. The
  canvas makes its own unless the composer hands it `resources`.
- `render.py`, `render_nodes.py` and `render_text.py` no longer read the
  legacy `graphView` module: `NodeVertex` comes from `UsdNoodles.render`,
  the config from `noodlesConfig` per call, `QtWidgets` from the Qt shim
  and `_ProfileSection` from `render.py` itself. No test patched those
  names on `graphView`.
- `graphview/` is gone. Its handlers moved to `viewmodel/internal/handlers/`
  (`stage.py` from `stage_adapter.py`, whose stage service had already
  moved to the model as `stage_source.py`, `graph.py` from
  `model.py`, `link_records.py` from `intents.py`, and `editing.py`,
  `selection.py` and `interaction.py`), and the binding table that made
  them session methods is `SessionHandlers` there, which `EditorSession`
  derives from. The handlers import no Qt: `interaction.py` maps screen
  points to a `WorldPoint`, posts its delayed hover refresh through the
  canvas (`_postDeferred`) and resets the cursor through it
  (`_resetCursor`). The canvas calls them through the view model's
  `gesture_*` functions, `delete_selection`, `persist_title_fold`,
  `close_stage_lifecycle` and `api_schema_hotbox_items`, so the view never
  imports `UsdNoodles.model`. `interaction_events.py` became
  `view/internal/events.py` and `canvas_inputs.py` became
  `view/internal/canvas_inputs.py`. `widgets/valueCell.py` moved to the
  model as `value_cell` (it breaks a `nodeGraph` -> handlers -> `nodeGraph`
  cycle there), and the view model re-exports it. The reload's GL cache
  clear is one canvas call (`_clearRenderCacheInContext`), so
  `CANVAS_PORT` fell from 50 names to 46.
- The handler tests moved to `testenv/viewmodel/` (17 suites) and the
  event and canvas-input tests to `testenv/view/`; their patch strings name
  the new modules. One test's subject is gone: the import-identity check
  that `UsdNoodles.graphview` is the `graphview/` directory is now a check
  that the retired spelling binds nothing.
- The node and text passes draw from the frame. `_paintGLInner` builds
  one frame through the view model and hands it to `_drawFrameNodes` and
  `_drawFrameText` (`view/internal/render/renderer.py`), which replaced
  `GraphCanvas.paintNodes` and `paintText`; both are gone. The quads,
  title-bar icons and node text take the viewport, the projection
  (`transforms_for_viewport`), the content-changed flag and the selection
  from the frame, through `render_nodes.submit_node_quads`,
  `submit_node_icons` and `render_text.submit_node_text`, the submits
  `Renderer.draw` already used. The gaps the earlier note named are closed
  on the paint path: the text-change relayout and `syncNodesFromModels`
  run as an explicit pre-pass (`render_nodes.sync_live_layout`) right
  before the quads, after `mark_selection_dirty`, as `paintNodes` ran
  them; the quads take the canvas's cached `RenderConfig` and
  selected-stroke colour instead of reading the theme; the bindings read
  the renderer's mirror through the `LiveGraph`, so the icon and text
  passes still re-sync it from the live nodes when they rebuild; the
  selection change still marks the quads dirty, now remembered on the
  render resources; a failed pass warns (`Error rendering nodes`,
  `Error rendering text`) and the paint goes on; and a successful text
  pass clears the session's `textChanged`. `Renderer.draw` keeps its own
  defaults (a config built per call, the themed stroke, no relayout). The
  function-scope import ratchet fell from 65 to 63. The binding tests no
  longer list `paintNodes` and `paintText`; `PaintPathNodesTest` and
  `PaintPathTextTest` cover the new path.
- Not done when this stage first landed: the group stickers, port
  highlights, value cells, minimap, popups, text inputs and mung ladder
  still painted from the canvas. The second review follow-up below moved
  what the frame can carry; what it left is listed there. The view also
  still imports two flat files that the layer map gives a second target:
  `nodeGraph.py` (model and view) and `noodlesValues.py` (model and view
  model).

### Stage 7: the api and the usdview adapter

- `UsdNoodles.api.open_editor(parent, settings)` (`api/internal/compose.py`)
  builds the editor: a `GraphCanvas` whose `EditorSession` is made with the
  native helpers from `viewmodel.session_natives()`. `graphView.py`,
  `graphview/view.py`, `graphview/compat.py` and `graphview/legacy.py` are
  gone, and nothing binds session names onto the canvas: the canvas,
  renderers, minimap, settings dialogs and the usdview windows reach
  session-owned state as `canvas.session.<name>`, and the graphview
  handlers take the session. The extracted modules import what they use
  directly instead of resolving it through the old `graphView` module.
  `CANVAS_PORT` had 50 names at the end of this stage (46 after the
  reload cache clear moved into the canvas).
- The usdview plugin is the host adapter `host/usdview/`: `_qt_editor.py`
  became `internal/editor.py`, and the container registration and the
  installed-copy supersession left the package `__init__.py` for
  `internal/plugin.py` (`register()`). The plugInfo.json type
  `UsdNoodles.NoodlesPluginContainer` and the package's editor names are
  unchanged. The editor reads `LinkSelectionMode` through
  `viewmodel.link_selection_modes()`.
- `_usdNoodles.py` and the package's `Tf.PreparePythonModule()` are gone;
  callers import `UsdNoodles.native.core` and `UsdNoodles.native.render`.
- Tests address `EditorSession` and `GraphCanvas` directly. The
  editor-window tests moved to `testenv/host/`, and the usdview suites
  (`tests/testUsdviewNoodles*.py`) find the canvas through
  `api.EditorSession`.

### Review follow-up: model writes, the view's session surface, fewer compatibility names

- A delete has one dispatch point. `delete_selection` sends
  `DeleteSelection` through the session's command registry and no longer
  falls back to `_deleteAllSelected`; a registry is always made with the
  session, and without a shared one the `DeleteSelection` command
  registers to the same expansion, `_delete_selection`. The headless view
  model keeps its own expansion (`GraphEditorViewModel.delete_selection`):
  the session never routes its delete through `vm.apply`, and the two
  differ in incident links, layer routing and popups, so they were not
  merged. The value-preview cancel on a synchronous notice was checked:
  the preview handle is stored before the first write and the lifecycle
  close clears the value interaction before it closes the stage service.
- The handlers no longer assign node fields or import `pxr.Usd`/`Sdf`.
  Node changes go through the model's `node_ops` (exported from
  `model.api`), and path, stage-type, time-code and moved-destination
  questions through new `stage_source` helpers; `MoveNodes` in
  `GraphModelState` re-keys with `node_ops.rekey`. The checker counts
  `pxr.Usd`/`Sdf`/`Gf` imports under `viewmodel/` (R14; 6, all `Gf`)
  and node attribute assignments there (R14; 0).
- The view reaches the session through `viewmodel.SessionView`: every
  private session name the view spelled (264) became a named member that
  forwards to the session when used, so test doubles and `patch.object`
  still work. `events.py` imports no pxr (`SessionView.world_point`,
  `warn`, `status`). The checker counts private session names under
  `view/` (R15; 0).
- `CANVAS_PORT` fell from 46 names to 42 (`_resetCursor`,
  `_cachedRenderConfig`, `_clearRenderCacheInContext` and `_disposeView`
  are reached as `session.canvas`) and `VIEW_MODEL_FORWARDS` from 80 to
  67 (seven setting forwards nothing read, the draw toggles, the
  value-edit error flag and the pin-cycle indices are reached on
  `session.viewModel`). The checker counts both (R16). The remaining
  names are the handlers' and tests' spellings of canvas calls, popups,
  render caches, text-input widgets and the view model's interaction
  state.
- View-model tests cover the marquee grow, shrink and threshold
  sequence and hover gating during drags and pans by dispatching
  `InputEvent`s; the widget tests that mock session methods stay.
- Still not done at this point: the stage 6 paint leftovers (stickers,
  port highlights, value cells and their flash, minimap, popups, text
  inputs, mung ladder, the live layout pre-pass), and the link colour
  settings never reached `render/links.py`. The second follow-up below
  takes both up.

### Second review follow-up: the rest of stage 6, two fixes, narrower handlers

- Two fixes, each with headless tests (they change what usdview shows):
  - The link colour settings reach the frame. `canvas_inputs` read
    `_cachedLink...Color` on the canvas, which has none, so every frame
    used the default colours. `GraphEditorViewModel.link_colors()` reads
    the five link colours from the view model's settings
    (`settings.link_colors`, falling back per key) and the canvas inputs
    and the headless interaction state pass them on. The relationship
    arrowhead takes the relationship colour at full opacity, as the old
    `_relationshipLinkColor` did.
  - `WidgetCanvas.advance_animations` asked the widget for
    `_updateAnimator` / `_updatePanAnimation`, which the widget does not
    have, so the frame built before the first paint never stepped the
    animator or the pan. It now steps the session's, through
    `SessionView`.
- The rest of stage 6. The frame now carries `StickerRecord`s,
  a `PortHighlightRecord` (the hovered port, the link drag's source,
  whether the port geometry must be rebuilt, and the port appearance),
  the draw toggles, the minimap toggle, the value font size and the
  value-cell flash with its start and end times. The flash belongs to the
  view model (`start_flash`, `clear_flash`; 0.12 s for a commit, 0.6 s for
  an error), so the canvas's `_valueFlash` and `_activeValueFlash` are gone
  and `CANVAS_PORT` fell from 42 names to 41. The stickers
  (`render_nodes.submit_group_stickers`) and port highlights
  (`submit_port_highlights`) read only the frame and the render
  resources, as does the live layout pre-pass (`sync_live_layout`, over
  `LiveGraph.layout_node`). The value cells take their targets, hover,
  flash, zoom, minimum height and font size from the frame and still
  pump `update()` while a flash runs; the value editor takes its target
  and error state from the frame; the rename input, token popup, mung
  readout, hotkey popups and minimap draw when the frame's records say
  so.
- What still reads the session or the widget at paint time, and why: the
  value cells' row geometry, state colours and fitted texts and the
  minimap's body read the live nodes after the layout pre-pass, which the
  frame's node records (captured before it) would show one frame late
  after a content change; the popups' and text inputs' bodies are widget
  state; and the mung ladder reads the keyboard modifiers when it draws.
  `GroupStickerRenderer` has no `renderStickers` and no code builds
  `GroupSticker`s from prims, so the sticker list is always empty and the
  pass would warn if it ever ran; this was not changed.
- The handlers start taking less than the whole session. The checker's
  R17 counts handler functions whose first parameter is `session` and the
  private session names the handler modules reach; both may only fall.
  Pure helpers that never used the session (the link-bounds, pin-index,
  port-name, visible-port, authored-position, row-layout, row-metrics and
  row-edge helpers, the value state colours, the scope path and the load
  mode) take only their inputs and are bound as staticmethods; the
  connection-record helpers call their own module; the library lookup
  takes the libraries; and `_selectedNodes` / `_selectedLinks` read
  `GraphEditorViewModel.selected_node_ids()` / `selected_link_indices()`.
  R17 fell from 252 functions and 964 private names to 235 and 956.
  `VIEW_MODEL_FORWARDS` fell from 67 to 64 (render profiling, the active
  link colour and the mung drag threshold are read from
  `viewModel.settings`).
- Still not done: most handlers still take the session, because the test
  doubles that drive them (`SimpleNamespace` views, duck classes that copy
  `EditorSession` methods, `MagicMock` sessions) supply private session
  names directly, often without a view model, and most of those suites
  need Qt or the native core to run; narrowing further means rewriting
  those doubles with the code. `CANVAS_PORT` stays at 41: every remaining
  name has handler callers, and stand-in sessions in those suites supply
  the names themselves rather than a `canvas`.

## native/

The `noodles` C++ is vendored at `ff5d473f10e8c37ceaf0da11ea7cb80805bc8314`
under `native/noodles/` (stage 8).

- Copied: `core/`, `spatial/`, `render/` (minus `GraphRenderer.{h,cpp}`),
  `LICENSE.txt` and `THIRD_PARTY_LICENSES.txt`. Every copied file is still
  byte-identical to upstream.
- Not copied: `tests/`, `undo/` (no C++ used it), `assets/` (the shaders and
  fonts already live in `assets/` here), the upstream `CMakeLists.txt` and the
  upstream project documents.
- Built by our own `native/CMakeLists.txt` as two static libraries:
  `noodles_core` (no GL) and `noodles_render`. `core/NodeVertex.cpp` makes GL
  calls, so it builds into `noodles_render`.
- The single `_usdNoodles` extension is split into `_noodlesCore` and
  `_noodlesRender`; `native/core.py` and `native/render.py` are the only
  Python importers. `_usdNoodles.py`, which re-exported both, went in
  stage 7.
- Bound names with no Python caller are no longer bound.
- `CMakeLists.txt` no longer fetches `noodles`. GLEW, stb and RapidJSON are
  still taken from the system or, failing that, downloaded.
- Native handle protocol (stage 3, `native/nativeHandles.h`): Python model
  objects no longer derive from the bound `NodeData` and `GraphModel`. Every
  binding that takes a `NodeData` or a `GraphModel` (`GraphModel.layoutNode`,
  `calculateNodeSize`, `syncNodesFromModels`, `layoutGraphPositions`,
  `buildDisplayPins`, `assignRowSlots`, the `GraphNodeRenderer` node methods
  and the six `*FromGraph` render-manager entry points) accepts the bound
  object or any object whose `native` attribute is one. Only our binding
  sources changed; no upstream file under `native/noodles/` did.
- New bindings: the free `layoutNode(node, calculateTextWidth, fontMetrics,
  config)`, since `GraphModel::layoutNode` reads no graph state, and
  `GraphModel.copyNodesFrom(other)`, which the renderer's mirror uses to carry
  its node snapshot over to a rebuilt candidate.
