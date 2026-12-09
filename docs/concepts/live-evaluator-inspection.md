---
title: Live evaluator inspection
summary: Read an imaging session's operation graph and per-operation thread timings, optionally through the rigExec_viz tool.
order: 60
---

The optional sibling `rigExec_viz` tool attaches to usdview's active imaging
session. After sourcing `bin/_env.sh` (or running `bin\_env.bat`), add its
package root to `PYTHONPATH` and its `usdview` folder to
`PXR_PLUGINPATH_NAME`. Set `RIGEXEC_VIZ_AUTOOPEN=1` to open its graph and
thread trace panel on startup.

`RigExecImaging_LiveDebugJsonForStage` in `profilerApi.h` returns a versioned JSON
snapshot of an already-active session identified by a USD stage-cache ID and
rig path. Call it only on the stage owner thread, between evaluations. It does
not create a context, compile, evaluate, author, or change the current frame.
An empty rig path lists available roots. Playback-only sessions are not exposed
as live evaluators.

Pass the last `graph_key` and `generation` to omit unchanged data. Graph keys
identify the session's compiled program and compiled rig; a changed key requires
replacing the graph and discarding old trace history. Graph rows contain canonical
operation IDs, declared predecessor/successor edges, read/write ranges, and
cluster IDs. Range endpoints are inclusive, matching `Rig.op_graph()`.
Trace rows contain `[step, start_us, duration_us, thread, completion_sequence]`.
Timestamps use the engine's monotonic clock. Zero start and empty thread mean
that timing was disabled. `trace_phases` holds one `[memo_us, publish_us]` row
per trace row: the operation's memo before its body and its value publication
after it, so the operation occupied its thread from `start_us - memo_us` to
`start_us + duration_us + publish_us`. Both are zero when timing was disabled.
Do not infer scheduling overlap from completion order.
`concurrency_limit` reports OpenUSD Work's current limit, not observed occupancy.

The C API uses a size query followed by a copy with capacity greater than the
returned size (for NUL). A too-small buffer is untouched. A thread-local pending
reply keeps both calls on the same snapshot; consume it on the same owner thread.
An unknown context returns -1. Reads use the registry's existing coordination
boundary and introduce no new mutex or worker synchronization primitive.

`RigExecImaging_SetLiveOpTimingForStage` enables bounded, last-run stamps in the
existing operation storage. The unified scheduler and kernels remain unchanged.
It does not enable the accumulating profiler. Reading a trace formats thread IDs
and serializes records after execution, outside operation bodies. Disable timing
when the tool closes. Frozen snapshots do not inherit the timing opt-in.

The snapshot is the last live evaluator run, which can differ from the displayed
frame; compare `time` with `viewport_time`. Cache hits do not run operations.
Detached frame warming is not captured. A polling UI may skip intermediate runs
and must describe its trace as the last observed generation, not a complete
record of every frame or of end-to-end UI latency.

A vertex-group range step in the trace ran its body, which is not the same as
deforming points. A range chain versions its points per vertex group, a
contiguous index range, so every mover that writes a group republishes it when
any point of it moved upstream, including points the mover does not weight. A
sparse matrix mover then copies the entering group and keeps each weighted
point's previous result while that point, its weight and the mover's transform
hold the same bits. It starts keeping results once its transform has held for
one run, so a mover that moves on every frame pays nothing for it. Each group's
`walk` in `pointBlocks.h` records how many weighted entries the last run
computed and how many it reused; read it on the owner thread after a run. `testRigExecGroupForwarding` checks this on a gated
chain through the evaluator, a frame-cache worker and the runtime, and on the
biped, where an arm edit reaches the face clusters this way.

Range movers in an op chain pass each group directly to the next member. The
chain's tail step collects status and content versions from group metadata; it
does not merge geometry or feed downstream groups. An explicit whole-version
consumer still waits for the corresponding summary. A dual-quaternion skin's
chain head checks its blend once per run from the weights and joint transforms,
without reading entering points. A conservative weight certificate handles
ordinary normalized weights; other weights use the kernel's exact blend
predicates. A degenerate blend passes the skin through in every group. Native,
frozen, and binary runtime evaluation share this behavior.

Verification: `testRigExecLiveDebug_serial` and `_parallel` exercise active-session
routing, incremental snapshots, timestamps and phases, recording shutdown,
unchanged source layers, and evaluation/profiler counters.
`testRigExecOpTracePython` and `_serial` cover Python trace timing, and
`testRigExecOpTrace_*` checks the memo and publication stamps against each
body, with op timing alone and with the profiler. The sibling's
`tests/test_usdview.py` checks the real Qt panel against the host's imaging
evaluator through `testusdview`.
