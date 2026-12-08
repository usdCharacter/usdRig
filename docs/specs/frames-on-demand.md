# Frames on demand

A Hydra reader can ask a rig output for another frame by sampling it at a
time offset: `GetValue(k)` on a published prim's `primvars:points` (or its
normals, extent, driven transform, scalar or matrix primvars) answers the
frame at the displayed time + k. Onion skins, exports and pickers read rigged
geometry at other frames this way, through standard Hydra, without knowing
that a rig produced it.

## The rule

- **Never evaluates on the reader's thread.** A pull reads the context's
  frame table (`libs/rigExecImaging/frameTable.h`). Storm's sync threads may
  pull.
- **Answers, in order:**
  1. k == 0: the displayed value.
  2. An explicit motion sample at k.
  3. The frame table's entry for the displayed time + k.
- **"Not yet" is an empty value.** On a miss, `GetValue(k)` returns an empty
  `VtValue` and records the frame as demand. A typed read
  (`GetTypedValue(k)`) returns the displayed value, the only answer a typed
  reader can take.
- **Answered later.** On the owner (UI) thread,
  `RigExecImagingRegistry::ServiceFrameDemand` turns demand into entries:
  - A frame the frame cache holds becomes an entry.
  - Any other frame joins the rewarm lane, which the idle sweep enqueues
    first, so the background workers warm it.
  - A `.rigexec` playback plays its binary at the frame instead.
  - When entries are added, the results scene index sends PrimsDirtied for
    the rig's value leaves (primvars, extent) and its driven subtrees'
    transforms. Readers that got "not yet" read again.
- **Nothing waits forever.** On the idle path (`OnIdle`, never during
  playback), a frame still pending after `kFrameDemandFallbackAge` (40)
  services is evaluated on the owner thread, at most one per call (about 2 s
  at the plugin's tick). That frame is either outside the warm window or
  belongs to a rig that cannot warm in the background.
- **Previews hold.** While an interactive preview stands, demand waits and
  entries made before the drag keep answering. A host that knows what the
  drag will commit at other frames passes those values to
  `UpdatePreviewFrames` (`RigExecImaging_UpdatePreviewFramesForStage`):
  each frame is evaluated on the owner thread with them and replaces its
  entry, and `EndPreview` retires those entries. The usdview onion skin
  does this from its tick with the drag's predicted values.
- **Edits drop the table.** Any of these makes every entry stale (a reader
  asking through `RigExecResultsSceneIndex::GetPrimWithStaleFrames`, as the
  onion skin does, keeps reading the superseded entry until the fresh one
  answers):
  - a new stage;
  - a recompiled rig;
  - an advanced stage edit serial;
  - moved upstream values.

  The next SetTime or service call drops the entries and sends the same
  dirties.
- **Motion blur is unchanged.** `GetContributingSampleTimesForInterval`
  reports explicit motion samples only, now limited to the interval plus one
  bracketing sample on each side. Frames on demand are never reported as
  motion samples.

## Driving it

- The usdview plugin ticks every 50 ms while a rig is active
  (`_TickFrameDemand` in `plugin/rigExecUsdview/rigExecUsdview.py`). Each
  tick makes one `HasFrameDemand` check, then calls `OnIdle` (which services
  first and then sweeps), or only `ServiceFrameDemand` during playback.
- C surface (stage-scoped: the stage's `UsdUtilsStageCache` id comes first,
  see [multi-stage imaging](../multistage-imaging.md)):
  - `RigExecImaging_ServiceFrameDemandForStage` (the playback path, no
    fallback) returns the entries added, or -1 when inactive.
  - `RigExecImaging_HasFrameDemandForStage` returns 1, 0, or -1 when
    inactive.
  - `RigExecImaging_GetControlFramesForStage` reads control and final
    joint frames for several paths and times at once: the displayed frame
    from the published generation, others from the table (fresh, else
    superseded and demanded). `RigExecImaging_GetControlFrameAssetSpace`
    answers a time that is not displayed from a fresh entry only, and
    demands it when there is none. Table entries carry these frames and
    no guide geometry.

- Without a Hydra chain (tools, headless tests): set the context's time,
  then read what it published with `RigExecImaging_GetPublished*ForStage`
  (points, scalar primvar, transform revision) or `python/rigexec/imaging.py`.
  These read the displayed generation only and never evaluate.

## Limits

- A rig that cannot warm in the background answers other frames only
  through the idle fallback above, one frame per idle tick:
  - a rig with no baked program;
  - `RIGEXEC_FRAME_CACHE=off`, or background warming off.
- GPU-deformed points (`RIGEXEC_GPU_DEFORM=shader`) have no CPU points at any
  frame, so their offset reads stay empty.
- The table keeps 128 frames (farthest from the playhead dropped first) and
  256 outstanding demands.

Tests: `tests/testRigExecFrameDemand.cpp`. The [onion skin](../tools/onion-skin.md)
ghosts are the first reader in this repository (`tests/testRigExecOnionSkin.cpp`).
