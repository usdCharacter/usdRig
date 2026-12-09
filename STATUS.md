# Layer readiness

usdRig is work in progress. Every layer below is usable but unfinished and could be volatile:
APIs, behavior, and file formats may change without notice.

Readiness levels used here:

- **Prototype.** Works end to end for the covered cases; expect gaps,
  churn, and breaking changes.
- **Beta.** More mature and broader in coverage, but still pre-stable;
  details may change.
- **Stable.** Not claimed by any layer yet.

| Layer | Covers | Readiness | Notes |
|---|---|---|---|
| Math kernels | `libs/rigExecMath`: solvers, deformation, interpolation, weight math | Prototype | Conventions are pinned by regression suites; coverage keeps growing. |
| Schema and authoring | `libs/rigExecSchema`, `libs/rigExecAuthoring`, `python`: scene description and authoring APIs | Prototype | Schema and authoring surface may change. |
| Dynamic evaluator | `libs/rigExec`: evaluator, mover graph, scheduling, invalidation, frame cache | Prototype | Being revisited; expect active revision and churn here first. |
| Baked program | `libs/rigExec`: baked program and parity with the dynamic path | Prototype | Must keep matching dynamic results; see [evaluation modes](docs/concepts/baked-vs-dynamic.md). |
| Display | `libs/rigExecImaging`: Hydra scene indices and viewport publication | Prototype | Display state stays separate from authoring state. |
| Touch Pose | `libs/rigExecImaging` pick surface and [touch regions](docs/nodes/touch_regions.md) | Beta | The usdview TouchPose panel was retired; its UI is being rebuilt in ovRig (`ovrig/`). The regions and the C pick surface are unchanged. |
| Picker | [picker panels](docs/nodes/picker.md) as scene data | Beta | The usdview picker UI was retired; it is being rebuilt in ovRig (`ovrig/`). The picker schema is unchanged. |
| Export and runtime | `libs/rigExecBake`, `libs/rigExecBinary`, `libs/rigExecRuntime`: experimental `.rigexec` export and playback | Prototype | Playback is a front-end adapter over the shared `rigExecEvalCore` step executor, not a parallel implementation; format changes require explicit compatibility testing. |

The [architecture guide](docs/specs/spec.md) explains how these layers relate.
Current behavior is defined by source and tests rather than by this page;
treat any mismatch as a prompt to update the page.
