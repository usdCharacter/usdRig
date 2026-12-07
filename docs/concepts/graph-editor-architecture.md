# usdNoodles graph editor architecture

usdNoodles is the node editor bundled with usdRig. It displays and edits USD
prims, attribute connections, and relationships; it is not the RigExec
engine's evaluation graph. The [RigExec Graph Editor](../specs/graph-editor.md)
is a separate tool for editing animation splines in `usdview`.
[Editor extensions](../specs/editor-extensions.md) describes the host input,
undo, and edit-target hooks in `plugin/rigExecUsdview/editorExtension.py`,
not the usdNoodles command registry or replay contract.

## Layer owners

`UsdNoodles.api.open_editor(parent, settings)` builds the editor: a
`GraphCanvas` (`view/internal/canvas.py`, the Qt widget that maps events and
paints with the render resources `view.make_resources()` makes) hosting an
`EditorSession` (`api/internal/session.py`, which owns the graph, the
`GraphEditorViewModel`, the `Editor`, the command registry and the host
ports). Code holding the canvas reaches session-owned state as
`canvas.session.<name>`, and the view (`view/internal/`) reaches anything
private on it only through `viewmodel.SessionView`, a surface of named
operations and state that forwards to the session at the moment of use. The
session reaches the widget only through the names in `CANVAS_PORT` (41), or
as `session.canvas` in code that only runs on a real session, and forwards
64 old interaction-state names (`zoom`, `draggingNodes`,
`_cachedLinkLineWidth` and the rest) to its view model. Both tables are
compatibility names for handlers that still spell the old names; a name no
caller spells is dropped, and its state is reached on `session.viewModel`. The native helpers a session runs on (animator, spatial index, drag
link) come from `viewmodel.session_natives()`.

The session's handlers are in `viewmodel/internal/handlers/`. Most take the
session as their first argument, and none imports Qt; `EditorSession` derives
from `SessionHandlers` (the package's `__init__.py`), the table that binds
them to it. A helper that needs no session (a pure geometry, row-layout or
connection-record function) takes only its inputs and is bound as a
`staticmethod`, and selection reads go to `GraphEditorViewModel`
(`selected_node_ids()`, `selected_link_indices(links)`). The checker counts
the handler functions that still take the whole session and the private
session names the handler modules reach (R17), and both may only fall:

| Module | Responsibility |
| --- | --- |
| `stage.py` | Binds a session to its stage service: population, the reconcile pass the USD notice receiver runs on the owner thread, reload and close (`close_stage_lifecycle`). |
| `graph.py` | Finds the `GraphModelState` for a session and holds the session-side model helpers (port positions, layout, value rows). |

The handlers change a live node only through the model's `node_ops`
(position, selection flag, draw order, drag state, title fold, cached
fields, re-keying after a namespace move) and ask `stage_source` for paths,
stage tests, time codes and moved destinations, so no handler imports
`pxr.Usd` or `pxr.Sdf` or assigns a node field. A delete has one dispatch
point: `delete_selection` sends `DeleteSelection` through the session's
command registry, which runs the session's own expansion (the headless view
model has its own, `GraphEditorViewModel.delete_selection`).
| `selection.py` | Applies the view model's `Selection` (node IDs and `LinkKey`s) to the session: remapping, model selection flags and prim-tree synchronization. |
| `link_records.py` | Holds the legacy link-record helpers the session calls; the intents themselves live in the model. |
| `editing.py` | Composes the model's `Editor` for a session, follows its edits through `ViewEditObserver`, and bridges its replays to the existing per-stage history. |
| `interaction.py` | Picking and hover over live helpers, and the gesture cores the command registry dispatches. Screen points become `WorldPoint`s; the canvas runs anything deferred (`_postDeferred`) and resets the cursor (`_resetCursor`). |

The view model exports the entry points the canvas calls: `gesture_*` for
node drag, marquee, pan and zoom, `delete_selection`, `persist_title_fold`,
`close_stage_lifecycle` and `api_schema_hotbox_items`. The canvas side is
in `view/internal/`:

| Module | Responsibility |
| --- | --- |
| `events.py` | The Qt mapping: the mouse, key and wheel handlers and their per-event phases, the cursor and tooltip helpers, shortcuts, menus and popups, and `GraphWidgetBase`, the base of `GraphCanvas`. |
| `canvas_inputs.py` | `WidgetCanvas`, the widget's side of the view model's canvas port, and the adapters that detach the viewport and interaction state from the widget. |
| `canvas.py` | `GraphCanvas`, the Qt widget: it maps events, paints and owns the render resources, overlays and text inputs. |

The inline value-cell geometry (`value_cell`) is in the model
(`model/internal/value_cell.py`); the view model re-exports it.

The render passes live in `view/internal/render/`:

| Module | Responsibility |
| --- | --- |
| `resources.py` | Owns the GL managers, atlas, buffers, and shaders. Allocation and disposal require the owning context to be current. |
| `renderer.py` | Orchestrates paint and owns the renderer's native graph mirror, the one native copy of the graph. |
| `live_graph.py` | `LiveGraph`, the graph as the live node, port, text and icon passes and the port hit-test hand it to the bindings: the Python graph's nodes and links, with the renderer's mirror as its native graph. |
| `nodes.py`, `links.py` | Draw node bodies, ports, icons, and stickers; and complete, dangling, and temporary links, respectively. The node quads and icons and `links.draw` paint from a frame; `nodes.py` also holds the paint path's live layout pre-pass. |
| `text.py`, `overlays.py`, `hotbox.py` | Draw text and inline values/editors, status and marquee overlays, and the node creation hotbox, respectively. Node text and the overlay and hotbox passes paint from a frame. |

The usdview plugin is the host adapter in `host/usdview/`: `register()`
(`internal/plugin.py`) defines the plugin container the package's
`plugInfo.json` declares as `UsdNoodles.NoodlesPluginContainer`, and
`internal/editor.py` holds the Noodles Editor and Layer Editor docks, which
embed the canvas `open_editor()` builds. The package `__init__.py` only runs
`register()`. The former `graphView.py`, `graphview/view.py`,
`graphview/compat.py`, `graphview/legacy.py`, the rest of `graphview/`,
`_qt_editor.py` and `_usdNoodles.py` are gone; the native extensions are imported through
`UsdNoodles.native.core` and `UsdNoodles.native.render`.

## Target layers

The editor is moving into sealed packages under `plugin/usdNoodles/`:
`model/`, `viewmodel/`, `view/`, `api/` and `host/`, beside the C++ in `native/`. Each package's `__init__.py` re-exports exactly `api.__all__`, and
everything else lives under its `internal/`. `tools/check_graphview_layers.py`
enforces the layout: every existing file has a target layer in
`tools/usdNoodlesLayers.json`, other code imports only a package's public
names, and each package's `__all__` matches `tools/usdNoodlesApi.json`. Inside
the new packages, imports follow the allowed direction, Qt, OpenGL and usdview
stay in the layers that may use them, and only `view/` and `host/` take a
parameter named `view`. Usd and Sdf writes are spelled only in
`model/internal/edit/` (rule R13), and a use of the model's `authoring`
export outside the model counts as a write; there are none left, and no
file is allowlisted to reach into `model/internal/`. Counts are ratcheted
against the baseline recorded in `tools/usdNoodlesLayers.json`: `view.*`
attributes used outside the view layer, function-scope imports, import
cycles, surface allowlist entries, Usd/Sdf writes outside the edit
package (now 0), `pxr.Usd`/`Sdf`/`Gf` imports under `viewmodel/` (R14; 6,
all `Gf` vector math), node attribute assignments under `viewmodel/` (R14;
0), private session names the view spells (R15; 0), the session's
`CANVAS_PORT` (41) and `VIEW_MODEL_FORWARDS` (64) entries (R16), and the
handler functions that take the whole session first (R17; 235) and the
private session names under `viewmodel/internal/handlers/` (R17; 956). Any count
that rises fails the check; after a count falls,
`--write-baseline` records the lower number.

The model's first sealed surface is its ports, the calls the editor makes on
the application that hosts it: `SettingsPort` (`NoodlesConfig` delegates to
the injected one), `HistoryPort` (an external undo backend),
`EditTargetPort` (edit-target warnings), `SelectionSink` (the host's own
selection, which the graph mirrors) and `StagePort` (the stage the host shows
and its current time; the view answers it from the usdview api it holds). `host/usdview/` holds the usdview
adapters, and tests inject fakes from `testenv/_fakePorts.py`. Files that
have not moved yet and are not headed for `host/` may import usdview only
through the Qt shim `pxr.Usdviewq.qt`.
`plugin/usdNoodles/FORK.md` records the upstream bases and what has diverged.

The model layer already holds the graph's state and its read side:

| Module under `model/internal/` | Responsibility |
| --- | --- |
| `state.py` | Owns graph deltas, revisions, and subscriptions through `GraphModelState`, over the existing graph collections and spatial index. |
| `document.py` | Defines the `GraphDocument`, a plain snapshot of node, pin, link and group records that `GraphModelState.document` answers per revision. |
| `keys.py` | Defines `LinkKey`, the one link identity the model, selection, intents and editing share, with the graph-state (`link_key_for`) and selection/edit (`LinkKey.from_link`) derivations. |
| `usd/populate/` | Reads a stage and returns `GraphDelta` lists: `populate_stage` for a load, `stale_nodes_delta` for prims that are gone or inactive. The caller applies them. |
| `edit/intents.py` | Defines the frozen intents and dispatches them by exact type through `CommandRegistry`. |
| `edit/editor.py` | The `Editor`: turns each editing intent (create, activate, rename, delete, positions, expansion state, values and value previews, connections, API schemas, backdrops) into one journaled USD edit and a recorded replay. It takes the stage, its ports (`record`, `library_for`, `warn`) and the registry, and reaches the canvas only through the `EditObserver` port. |
| `edit/journal.py` | `EditSite`, the rollback `Journal`, the `transaction` every edit runs in, and the layer patches replays apply. |
| `edit/authoring/` | The writes themselves: activation, positions, expansion state, values and the value-drag preview, prims and backdrops, rename, API schemas and connection list ops. Only the edit package calls them; `authoring` is exported for tests, and R13 fails any use of it outside the model. |

All of these are imported from `UsdNoodles.model`, which imports no Qt,
OpenGL or renderer code.

Every write goes through an `Editor`. Each view has one (`editor_for_view`
composes it, and `viewmodel/internal/handlers/editing.py` makes one on demand for a view that
was built without), so there is no second, view-side write path. The canvas
only displays: setting a `NodeModel`'s position, type or title fold moves or
redraws the node and authors nothing, and the gesture that changed it sends
an intent (`SetPositions`, `SetExpansion`, `PreviewValue` and
`EndValuePreview` for a value drag, `SavePositions` at save). Node libraries
describe and resolve; they do not author. `node_spec` returns the
`intents.NodeSpec` that `Create` authors, and a library resolves connection
endpoints (`prepare_connection_removal`, `_resolve_attr`,
`_resolve_endpoint_path`) for `Connect`, `Disconnect` and `Reconnect`. A
library whose node a `NodeSpec` cannot describe may author it in
`create_node`, which the `Editor` calls inside its journaled transaction.

The view model holds the interaction state the widget used to keep on itself:

| Module under `viewmodel/internal/` | Responsibility |
| --- | --- |
| `editor.py` | `GraphEditorViewModel`: the viewport, selection, marquee, gesture, display, edit and navigation state and the keymap. `handle(InputEvent)` applies an event and returns the intents it produced; model writes go to the injected editor's `execute`. |
| `viewport.py` | `ViewportState`: zoom, pan and its animation, coordinate transforms, zoom limits and framing. |
| `selection.py` | `Selection` by node ID and `LinkKey`, and the marquee state. Internal: callers use the view model's `selection`. |
| `input.py` | `InputEvent`, its enums, and the `Keymap` built from the shortcut settings. |
| `settings.py`, `metrics.py` | `ViewSettings`, the per-frame settings cache (internal: callers read the view model's `settings`, keyed by `GraphEditorViewModel.SETTING_KEYS`); the `TextMetrics` port and `Region`. |
| `gestures/` | The headless gesture machines (pan, zoom, node drag, marquee) and the state records of the others. Internal. |
| `frame/` | `FrameBuilder`, the frame records, `Frame` and picking. |

`UsdNoodles.viewmodel` exports the view model, its input, frame and metrics
types; it imports no Qt, OpenGL or usdview code and takes no `view`.
`testenv/viewmodel/` drives it headless.

## From a USD notice to one change set

`StageSync` checks the receiver's epoch before reconciling: a queued callback
from a replaced stage must not change the new graph. A notice arriving off the
widget's owner thread is posted to that thread. The reconciliation pass reads
USD there, following namespace moves before checking for removed or newly
in-scope prims. For example, remapping, removing, and adopting nodes submit
ordered `GraphDelta` operations through `GraphModelState.apply`.

The pass runs in one model transaction. Synchronous reconciliation within an
open transaction joins that transaction instead of publishing separately.
`GraphModelState` journals graph changes and refreshes the spatial index before
publishing one immutable `ChangeSet` at the outer commit.
The record identifies changed and removed nodes and links, remaps, and the
current revisions. The topology revision tracks membership and endpoint
identity, not ordinary value refreshes. A failed transaction rolls back its
journaled changes; neither failure nor a no-op publishes a change. On graph
replacement the old state publishes a final replacement record and retires its
subscriptions; the new graph gets its own state.

## Replay targets the original authoring site

An authored command records an `EditSite`: a reference to the stage instance,
the authoring layer identifier, and the edit-target mapping from scene paths to
spec paths. Undo and redo callbacks receive the invoking view from history,
wrapped as an `EditObserver`, and resolve the recorded sites against that
view's stage. A second view of the same
stage can replay the command even if its current edit target is different. A
new stage opened from the same file is not the same stage. A missing, muted,
replaced, or non-editable layer, or a mapping that no longer resolves as recorded,
causes replay to fail rather than write to the current edit target.

The journal records local before-images and the command retains the actual
forward opinions. For example, replay restores a connection's local list op,
not a list reconstructed from the composed stage. Compound replay resolves its
sites before writing, applies steps forward for redo and in reverse for undo,
and rolls back partial writes on failure. Scoped edit contexts restore the
caller's target on exit. `HistoryBridge` uses the existing per-stage history
rather than maintaining a second undo stack.

## Frame capture, picking, and drawing

`FrameBuilder.build(viewport, interaction_state)` runs on the owner thread;
`GraphEditorViewModel.frame()` calls it with the view model's state, or, for
the widget, with what its `WidgetCanvas` detaches. It advances animations (or uses
state already advanced by the paint callback), then pins a model revision,
graph identity generation, viewport, animation offsets, node and port geometry,
value and glyph inputs, links, overlays, and hit candidates. Model change
notifications mark records for refresh; unaffected records can be shared across
captures. Panning changes the viewport, not the graph. Graph replacement changes
the identity generation, and retained frames remain readable without live USD
handles or mutable native model objects.

`Frame.hit(point)` and the frame-based draw primitives use the same captured
geometry and coordinate transforms. For example, the hotbox is tested in screen
space, while picking a port uses the frame viewport to convert the pointer to
world space. `GraphEditorViewModel.hit` builds a frame on demand if there is no frame yet.
The widget paint callback captures one frame and draws the links (in the
configured link colours, which the frame carries), node quads, title-bar
icons, node text, status, marquee and hotbox from it. Before the node quads it
runs the live layout pre-pass (`render_nodes.sync_live_layout`), which reads
only the live graph and the render resources: on a content change it lays the
live nodes out, and when geometry will be regenerated it copies them into the
renderer's mirror, which the node, icon and text bindings read through the
`LiveGraph`. The quads take the canvas's cached render config and
selected-stroke colour; a failed pass warns and the paint goes on. The group
stickers (`StickerRecord`) and port highlights (`PortHighlightRecord`: the
hovered port, the link drag's source, whether port geometry must be rebuilt,
and the port appearance) draw from the frame and the render resources. The
frame's draw toggles, minimap toggle and overlay records decide whether the
nodes, text, value cells, minimap, popups, text inputs and mung ladder draw.
The value-cell flash is the view model's (`start_flash`), and the value cells
take their targets, hover, flash, zoom, minimum height and font size from the
frame, pumping repaints while a flash runs. Some passes still read the session
(through `SessionView`) or the widget when they draw: the value cells' row
geometry, state colours and fitted texts and the minimap's body read the live
nodes after the layout pre-pass (the frame's node records are captured before
it, so they would lag one frame after a content change), the popups' and text
inputs' bodies are widget state, and the mung ladder reads the keyboard
modifiers. Some Qt event handlers still pick through the live helpers in
`viewmodel/internal/handlers/interaction.py`.

`Renderer.draw(frame)` builds or reuses a native `GraphModel` from the captured
records using render-owned `NodeData` and `LinkData`. The renderer populates
nodes before links, builds adjacency, and validates identities, ports, and edge
direction before swapping in the candidate. Explicit dangling links remain
visual records rather than complete edges. If validation fails, the previous
mirror is retained and the bad frame is not drawn with it. Unchanged records
can reuse render copies on idle draws and pans; drawing a retained older frame
uses a mirror for that frame rather than assuming the latest one matches.

The graph exists twice: the Python `NodeGraph`, whose nodes are `NodeModel`
facades over native `NodeData` records (`NodeModel.native`), and the
renderer's mirror. `NodeGraph` holds no native graph; node layout runs the
native producer through the free `layoutNode`, and adjacency
(`getConnectedNodeIds`) is computed from the Python links. The live node,
port-highlight, text and icon passes and the port hit-test pass the bindings
a `LiveGraph`, whose `native` is the mirror (the bindings take a native object
or any object holding one as `native`). When those passes lay nodes out they
copy them into the mirror in place (`Renderer.sync_layout`); from then on a
candidate rebuilt for new link records carries the laid-out nodes over, and one
rebuilt for a new model revision copies them afresh from the live nodes.

The mirror is a rendering cache, not a second editable graph. The frame-based
node and text passes share render transforms for placement; neither a transient
drag offset nor a glyph refresh writes back to the live model. The frame can
outlive a draw or GL context, while the resources and renderer caches belong to
the rendering side of the widget.
