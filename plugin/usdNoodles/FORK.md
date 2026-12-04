# usdNoodles fork record

usdNoodles started as two upstream codebases. Both are now forks: nothing is
synced from either upstream any more, and changes land here only. Terms and
attribution for both bases are recorded in `NOTICE`, `THIRD_PARTY_NOTICES.md`
and the text files next to this one; this file records only where the code
came from and how it has moved since.

## Bases

| Part | Upstream | Base revision | How it arrives |
| --- | --- | --- | --- |
| C++ node-graph core (`noodles`) | `facebookexperimental/noodles` | `ff5d473f10e8c37ceaf0da11ea7cb80805bc8314` | Fetched by `CMakeLists.txt` (`FetchContent_Declare(noodles ...)`, pinned by URL and SHA-256) unless `NOODLES_ROOT` already holds a build |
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

- One `LinkKey` (`graphview/keys.py`) replaces the two copies in
  `graphview/model.py` and `graphview/selection.py`.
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

## native/

Reserved for the C++ side (`native.core`, `native.render`) once it moves
under `native/`. Record here, when it lands:

- which `noodles` sources were copied in rather than fetched, and from which
  revision;
- what was changed or dropped relative to `ff5d473f10e8c37ceaf0da11ea7cb80805bc8314`;
- whether `CMakeLists.txt` still fetches `noodles` at all.
