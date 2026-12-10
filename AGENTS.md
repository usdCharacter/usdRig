# Working in usdRig

usdRig is the project; RigExec is its evaluation engine ([glossary](CONTEXT.md)).
Keep identifiers such as `rigExec*`, `RigExec*` and `.rigexec` as they are.
RigExec evaluates USD character rigs without changing their source stages:
controls and solvers produce transforms, and movers revise transforms,
properties or geometry in dependency order. Hydra scene indices publish the
results. The root README is the build entry point.

Run `bin/lint` (about ten seconds, no build tree) before testing and again
before committing. It enforces the mechanical rules (USD-free includes,
allocations, hidden locks, internal includes, schema-name literals, stage
writes, links, licenses, generated docs) and prints how to fix each failure.
This file holds only what it cannot check. Commits are atomic, with short
messages that say what changed.

Skill: read [compose-character](skills/compose-character/SKILL.md) before
composing, fitting or adapting a character from `asset_lib/components`.

## Architecture

- One evaluation loop. Native, frozen and `.rigexec` evaluation share the op
  graph, dependency compiler, readiness rules and kernels. Add behavior as
  declared inputs, outputs and producers in that graph; never a second
  evaluator, fallback walk, private-stage path or separate pre/post pass.
  Reference checks are judges, never production fallbacks. Reuse compiled
  edges and cluster closures for invalidation; do not rebuild a parallel
  dependency model.
- Every operation runs in all three evaluators. When one lacks support, add it
  there; refusing the bake so another path runs is not a fix. Refuse only
  genuine cycles, in every evaluator. Preserve dynamic/baked parity.
- `rigExecGraph` alone owns edges, readiness, invalidation and invocation.
  Keep scene binding in a mover's USD adapter and computation in its op and
  kernel; schema names, types and defaults stay authoritative in
  `schema.usda`. A new or changed mover module: read
  [external movers](docs/concepts/external-movers.md). Core code never names
  an external mover.
- Point movers run per vertex group (Range) when each point's result depends
  only on entering positions in a fixed neighborhood and on data shared by all
  points, and every failure is decided at Build or from inputs. A wider
  neighborhood becomes halo groups cut at Build. Choose Whole only when the
  math reads the whole mesh (a centroid, a solve). Build shared per-frame
  state once before the groups, run independent per-point loops through the
  host's `RigExecRangeRunner`, and keep order-dependent sums outside it.
  Range and Whole results must be bitwise identical.
- Precision: results, ports and state use `RigExecReal` and the `Rr*r` types
  (`libs/rigExecMath/real.h`, `realMath.h`); host and stage boundary values,
  time and cost stay `double`. Keep USD row-vector conventions explicit at math
  boundaries. Gf callers convert at the call through `rigExec/api/gf*.h`.
- Records: `.rigexec` holds a static graph, its static data and inputs with
  defaults, never per-time records. Check version compatibility when changing
  a record, and keep existing binary opcodes and range contracts.
- `-DRIGEXEC_WITH_USD=OFF` builds only the engine; keep a new test outside the
  `if (RIGEXEC_WITH_USD)` blocks of `CMakeLists.txt` when its links are
  USD-free. A test that compiles a stage through `rigExec` alone joins the
  `rigExecScene` list near the end of `CMakeLists.txt`; one that captures
  cpu-reference, golden or exec-row data joins the `rigExecOracle` list.
  Windows-only links go in `cmake/WindowsArchiveLinks.cmake`; the test
  selector ignores `if()`. Check the source lists in `CMakeLists.txt` to see
  which library an edit changes.

## Rig semantics

- A prim's role comes from its schema and wiring, wherever it sits under
  `RigExecRoot`. Compilation, evaluation, playback and imaging never require a
  path, parent name, depth or sibling layout; authoring tools may create
  conventional layouts.
- Dependencies decide order; evaluator structure never chooses an order or
  which version a consumer reads. An undeclared connection reads `base`. When
  authoring, express order through the hierarchy first (sibling order and
  nesting decide every stack); declare `rigExecReadPhase` only on an input
  whose `base` and `final` differ and that the hierarchy cannot reorder.
- Topology is fixed per compiled rig: point counts, indices, skin layouts and
  vertex groups compile once, and reconnecting a mover recompiles. Never
  sample, hash or validate topology per frame.
- A value derived from the scene is resolved at compile into the compiled rig
  as a declared input; display-only results go to Hydra as primvars.

## Threads and sharing

- Op bodies, numerical kernels and the frozen worker's arena take no mutex,
  lock-taking helper, shared mutable cache or blocking call, including locks
  hidden in profiling and logging. Sample live USD inputs on the owning
  thread before dispatch; workers never touch the live stage, evaluator or
  imaging registry. Share through immutable snapshots and explicit ownership.
- Keep the scheduler's, cache-publication and registry locks inside their
  boundaries and lock order. Keep authoring and UI callbacks on their owner
  thread; when fixing a stall, measure both dispatch and completion latency.
- `bin/lint` cannot see locks inside library calls. `SdfPath` locks when it
  parses text, creates a node or drops the last reference, and
  `GetString()`/`GetText()`/`GetAsToken()` intern under a lock: on parallel
  lanes and per-frame paths spell paths with `RigExecPathText` or
  `RigExecSpellPathText` (`libs/rigExec/internal/pathText.h`). A
  single-threaded Build pass is faster with `GetString()`; measure first.
- Copy-on-write: share immutable compiled data and completed buffers;
  detach only the storage a revision writes, and keep retained snapshots,
  history packets and cache entries unchanged. Read shared arrays through
  const interfaces. Recycle a buffer only with exclusive write access and no
  outstanding readers; a reference count alone does not prove ownership.
  Never deep-copy a whole rig for a local edit or cast away constness.

## Build and test

Use an unchanged OpenUSD 26.08 install. Make the whole set of related changes,
then build once. Run `ctest` and anything that imports `pxr` or `rigexec` from
a shell that sourced `bin/_env.sh` (`bin\_env.bat`).

```sh
bin/build_rigexec.sh                                 # fresh checkout: configure, build, test
bin/test_changed.sh <changed paths>                  # direct and transitive test sets
bin/test_changed.sh --run --quick <changed paths>    # inner loop
bin/test_changed.sh --run <changed paths>            # before pushing
ctest --test-dir build -E 'Cones_|ExampleParity' -j 4   # pre-push tier
```

For a header edit, read `--explain` and also pass the `.cpp` files that
include it. The pre-push tier is required before pushing a change that
touches scheduling, environment switches, serial/parallel evaluation or the
Python bindings; a change only the biped reaches needs at least the quick
tier. CI does not run the Python model tests or the usdview helpers
(`bin/test/`): run them when a change touches them. Report the checks you ran
and any you could not. Never loosen a tolerance to make a failure disappear;
re-bake `tests/fixtures` when the format changes.

On Windows, build from Git Bash with
`cmd //c 'call bin\_vcvars.bat && cmake --build build --target <targets>'`.
Git Bash rewrites a leading `/` into a Windows path, so pass prim paths without
it (and do not set `MSYS_NO_PATHCONV=1` with `_env.sh`); write
`PXR_PLUGINPATH_NAME` entries as `/c/...`. Compare layer diagnostics against
`SdfLayer::GetIdentifier()`, which uses forward slashes.

## Writing

Comments: only what a reader would otherwise misread or break (a contract, a
numerical or coordinate convention, ownership or threading, a cited source),
in a line or two. No narration, change diaries or restated names. Cite public
algorithm sources in `docs/references.md` and link them from the kernel; never
claim originality for missing provenance. Node pages are generated from
`docs/operator_notes.py`. Keep one-off investigation scripts, archived plans
and performance diaries out of the checkout.
