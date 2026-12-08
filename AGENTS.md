# Working in usdRig

## Git

Commits should be atomic: include only one coherent change or fix, and do not mix unrelated work.
Commit messages should be succinct and describe the change being made.

## Project

The project is **usdRig**; its evaluation engine is **RigExec**. Read and follow
the [domain glossary](CONTEXT.md) when writing documentation, UI text, or code
descriptions. Use usdRig for the overall project and RigExec for the engine.
Preserve established technical identifiers such as `rigExec*`, `RigExec*`,
`rigexec`, and `.rigexec`; terminology alignment is not a symbol rename.

RigExec evaluates USD character rigs without changing their source stages.
`RigExecRoot` marks a rig. Controls and solvers produce transforms; movers
revise transforms, properties, or geometry in a defined dependency order.
Hydra scene indices publish evaluated data to `usdview` and other consumers.
The root README is the build entry point; `docs/index.md` is the node catalog.

## Repository skills

Skills live in `skills/<skill-name>/SKILL.md`. Read the relevant skill before
starting its workflow, and keep this list current when adding or changing skills.

- [compose-character](skills/compose-character/SKILL.md): Use when composing,
  fitting, or rebuilding a character from `asset_lib/components`, or adapting
  an existing rig to that library. Covers component selection, character fit
  layers, bindings, deformation attachments, assembly, validation, telling a
  rig delivery from a guidance request, reference-driven gait review with
  labeled solved chains and per-paw contact records, a character-independent
  component reproducer before a shared component changes, a worked
  control-handoff
  [walkthrough](skills/compose-character/worked-control-handoff.md), a
  worked trunk-and-head binding
  [walkthrough](skills/compose-character/worked-trunk-head.md), and the
  headless package check that runs the shipped verifier and animation checks
  from the extracted archive.

## Code map

- `libs/rigExecMath`: numerical kernels. Keep math independent of stage access.
  The `rigExecMath` target is header-only and links no OpenUSD library. The
  compiled kernels build the USD-free `rigExecMathKernels` archive, which
  links only the `rigExecMath` headers; `rigExec`, the scene library,
  authoring, and the oracle library link it privately. Gf callers convert
  at the call through `rigExec/api/gfMath.h` and the per-family
  `rigExec/api/gf*.h` headers. The header-only `*Kernel.h` files here
  (pose, provider, and blend-layout arithmetic among them) also compile into
  the USD-free runtime; keep them free of `pxr/` and `rigExecGraph` includes.
  `runtimeMath.h`, `dualQuatMath.h` and `affineMath.h` are the engine's own
  vector, matrix, quaternion and rotation templates on the scalar (`RrVec3T`,
  `RrMat4T`, ...; `RrVec3d`/`RrVec3f` and friends are the double and float
  instantiations), a `pxr`-free mirror of Gf in both precisions, checked bit
  for bit against `GfVec*d`/`GfVec*f`, `GfMatrix*d`/`GfMatrix*f` and
  `GfQuatd`/`GfQuatf` by `testRigExecRuntimeMath`; the runtime and the ops
  include them.
  `real.h` names the result scalar `RigExecReal` and `RigExecScratch`, a
  kernel's deliberate double scratch; `realMath.h` the `Rr*r` vector,
  matrix and quaternion aliases (`RrRealTypes<double>` and `<float>`) and
  the `RrAffine34T` storage with its affine product, inverse and transforms. Results,
  ports and state use these; host and stage boundary values, time and cost
  numbers stay `double`.
  `skeleton2dKernel.h` is the 2D skeleton solve; its rules without a public
  source are listed in `docs/references.md`.
- `libs/rigExecGraph`: the USD-free op scheduler. The archive is
  `opGraph.cpp` only; the other headers here (typed op values, provider op
  records and their interpreter, window history) are header-only and also
  compile into the runtime. Runtime links the archive publicly. `rigExec`
  and the scene library link it privately, so an edit here does not select
  every evaluator test. Do not add a stage or `pxr/` include here.
- `libs/rigExecEvalCore`: the shared step executor both front ends run.
  The `rigExecEvalCore` target links only `rigExecGraph`; its contract
  headers are `step.h` and `kinds.h` (step identity and wire ordinals),
  `host.h` (the compile-time `Math`/`Inputs`/`State` binding), the
  header-only geometry, pose, weight and space arithmetic the op kernels
  call (`envelope.h`, `skin.h`, `gate.h`, `closure.h`, `pose.h`,
  `weights.h`, `spaces.h`), and `opSteps.h` with `propertyLookups.h`,
  which run every step as an op step: an op node, or the head, a vertex
  group's range step or the tail of an op chain. An op's inputs are bound
  slots or lookups the host resolves per frame. The baked
  program and `rigExecRuntime` each bind inputs and publish outputs through
  their own host; neither keeps a second CPU step switch. Keep the headers
  free of `pxr/` includes and of new `.cpp` files so the installed source
  and include manifests stay byte-stable; `rigExecGraph` alone owns edges,
  readiness, invalidation and invocation.
- `rigExecOpCore`: the op core, built from `libs/rigExec/internal/`
  `registry`, `compile`, `program` and `exec` behind `libs/rigExec/api/`
  headers. A shared library, so a process has one registry; it links `rigExecGraph` and no OpenUSD library. `rigExec`,
  `rigExecRuntime`, `rigExecBuiltins` and every type and op library link
  it. `bin/check_runtime_usd_free.sh` compiles it and the built-in type and
  op libraries with no `pxr` include path.
- `libs/rigExecScene`: USD scene translation, built as `librigExecScene.so`.
  It links `tf`, `gf`, `vt`, `sdf`, `ts`, `usd`, `usdGeom`, and `rigExec`
  publicly; graph, math and `rigExecBuiltins` are private. Its op bridges
  (`geometryOps`, `poseOps`, `propertyOps`, `externalOps`) turn translated
  records into op nodes. `librigExec.so` does not link it.
  Imaging and bake link it privately, so playback, runtime, and imaging
  tests load the library without being selected as scene tests. The evaluator calls it through the hooks in `sceneDispatch`.
  Installed headers live under `include/rigExecScene/`. Not every file in
  this directory is part of this library: `constraintProgram`,
  `geometryProgram`, `poseProgram`, `propertyProgram`, `providerProgram`,
  `solverProgram`, `weightProgram`, `providerContextBinding`,
  `sceneCompileInputs`, and `typedValues` compile into `librigExec`. Check
  the source lists in `CMakeLists.txt` to see which library an edit changes.
- `libs/rigExecOracle`: test oracles and golden capture, built as
  `librigExecOracle.so`. `librigExec.so` does not link it. The Python
  module links it, and so does each test that runs a cpu-reference,
  golden, or exec-row capture. Imaging, playback, and runtime tests do
  not. The install ships this library because the installed Python module
  loads it.
- `libs/rigExecGpu`: registers the process's Vulkan device runner as the
  evaluator's GPU deform and cloth runner (`gpuRunner.h`; nothing is
  registered in a build without `RIGEXEC_WITH_VULKAN`), and holds the Storm
  ExtComputation kernel built from the shared deform body. It links
  `rigExec` and `rigExecGpuDevice` privately;
  imaging and the Python module link it privately. Its tests run the CPU
  path alone when no GPU device is available.
- `libs/rigExecGpuDevice`: the USD-free `RigExecGpuDevice` backends and
  kernels: the Vulkan device (`RIGEXEC_WITH_VULKAN`, loader loaded at run
  time), the GLSL under `shaders/` compiled to SPIR-V by `glslc` at build
  time, and `RigExecGpuDeviceRunner`, the worker thread that owns a device.
  A static library that links no OpenUSD library.
- `libs/rigExecSampler`: copies stage values into host inputs
  (`rigExec/api/hostInputs.h`, the USD-free push interface the runtime
  reader and the native adapter `rigEvaluatorHostInputs.h` implement).
  This is the USD boundary in front of playback.
- `libs/rigExecPlayback`: the background scheduler that warms the frame
  cache: its worker threads, the warm-job queue, the generation and per-time
  fences, and the publish fence (`RigExecPublishFence`). Built as
  `librigExecPlayback.so`, linking `rigExec` publicly; imaging links it
  publicly. The engine does not link it: frozen evaluation polls a
  `RigExecCancellationToken` (`rigExec/api/cancellation.h`) that the
  scheduler hands out.
- `libs/rigExecSchema/schema.usda`: source schema. It sublayers
  `generatedOps.usda`, the classes of ops whose schema mode is Generated,
  written from the op registry by the `rigExecRegenerateOpsSchema` target
  (`testRigExecSchemaDrift` checks it). Resources under
  `plugin/rigExecSchema/resources` are generated and checked in; regenerate
  with `bin/gen_schema.sh` or `bin/gen_schema.bat` after schema edits and
  review the diff.
- `libs/rigExec`: evaluator, mover graph, baked program, scheduling,
  invalidation, and frame caching. Preserve dynamic/baked parity.
  `Evaluate` runs that baked program, or returns an invalid pose and the
  `IsBakeable` reasons. Its sources compile as the four
  OBJECT targets `rigExecCompile`, `rigExecEval`, `rigExecSchedule` and
  `rigExecVerify`, each declared with its own sources, includes and links
  in `cmake/rigExec<Layer>Sources.cmake` and composed into `librigExec`
  with `$<TARGET_OBJECTS:...>`. Those targets are build boundaries, not
  shipped libraries: none is installed, exported, aliased or linked, so
  callers still link `rigExec`, and an edit there is still attributed to
  `rigExec` by `bin/test_changed.sh`.
- `libs/rigExecAuthoring` and `python`: authoring APIs and Python bindings.
  `rigExecAuthoring` also hosts the skin-weight generator
  (`generateSkinWeights`, bound as `rigexec.binding.generate_skin_weights`);
  it links `rigExecScene` privately to compose rests and never evaluates a rig.
- When adding or changing a registered mover module, read
  [external movers](docs/concepts/external-movers.md#build-a-mover-repository).
  A built-in mover uses `rigexec_add_mover` in
  [rigExecMover.cmake](cmake/rigExecMover.cmake) with `BUILTIN`, its USD
  adapter, `FACTORY` and `schema.usda`. A plugin mover is an op plugin:
  `rigexec_add_op_plugin` in [rigExecOpPlugin.cmake](cmake/rigExecOpPlugin.cmake)
  with `USD_ADAPTER`, `FACTORY`, `SCHEMA` and `BINDERS`; its binder turns
  the mover's declared inputs into its op's
  ([op plugins](docs/concepts/external-movers.md#build-an-op-plugin)).
  Keep schema names, types, and defaults authoritative in the schema; consume
  the generated constants in the adapter. Keep scene binding in the adapter
  and computation in the op and its kernel. The helpers generate the adapter
  registration; do not manually register the same type. Do not add mover
  names to runtime dispatch or registry lookups to graph bodies. Preserve
  existing binary opcodes and specialized range or weighting contracts when
  migrating built-ins.
- Design a new or changed point mover to run per vertex group. A mesh's
  points are cut into groups once per compiled rig, and a Range mover
  passes each group straight to the next mover. A Whole mover waits for
  every group, merges them, and reruns over the whole mesh on any upstream
  edit. A mover qualifies for Range when each point's result depends only on
  entering positions within a fixed neighborhood of that point and data
  shared by all points, and what can fail is decided at Build or from its
  inputs before any group runs, never by a check on computed points
  (`ClassifyRevision` assigns the role). A neighborhood
  wider than the point, as in Smooth and DeltaMush, becomes halo groups cut
  at Build from pinned topology. Build shared per-frame state, such as a
  driver surface's search structure or normals, once before the groups.
  Choose Whole only when the math reads the whole mesh: a centroid or a
  solve. External movers always run Whole; keep their kernels to the same
  rules. In every kernel, run
  independent per-point loops through the host's `RigExecRangeRunner`
  (`RigExecGeometryRanges()`) and keep order-dependent sums outside it.
  Range and Whole results must be bitwise identical.
- `libs/rigExecImaging`: scene indices, activation, and display state.
  Frames on demand ([spec](docs/specs/frames-on-demand.md)): the results
  scene index answers a rig output sampled at a time offset from the
  context's frame table (`frameTable.h`), never evaluating on the reader's
  thread; `ServiceFrameDemand` fills it from the frame cache. This is how
  hosts read other frames (onion skins, exports); `onionSkinSceneIndex.h`
  adds the ghost meshes after the results index. Without a Hydra chain,
  `python/rigexec/imaging.py` reads what the displayed generation published
  (set the time first). 2D artwork binds through a `RigExecSkinMover` with
  authored `rigExec:jointIndices`/`rigExec:jointWeights`, like 3D skins;
  `skeleton2dTranslation` in `libs/rigExecScene` translates the 2D
  skeleton. The registry's coordination domains compile into private object
  libraries (`rigExecImagingContext`, `Frames`, `Interaction`, `Queries`,
  `Host`; sources listed in `CMakeLists.txt`) composed into the single
  installed `rigExecImaging` shared library: no new installed library and
  an unchanged public contract.
- `libs/rigExecBake`, `libs/rigExecBinary`, `libs/rigExecRuntime`: export,
  binary layout, and playback. Check version compatibility when changing records.
  `rigExecRuntime` links `rigExecBinary`, `rigExecGraph` and `rigExecOpCore`
  and no OpenUSD library; a file's op nodes run through the op registry the
  host registers or passes at `Open`. Do not include a `pxr/` header from a runtime translation unit or
  from a header-only kernel the runtime instantiates (the `rigExecGraph`
  headers and the `rigExecMath` kernel headers it includes).
- `plugin/rigExecUsdview`: editor UI plus Qt-free interaction models
  (`*Model.py`). `plugin/touchPose` and `plugin/shapeEditor` are further
  `usdview` tools with the same split. A host application can take over the
  editors' input, undo and edit target through `editorExtension.py`
  ([spec](docs/specs/editor-extensions.md)).
  `plugin/rigExecUsdview/usdRigAssistant` is the AI Assistant panel and its
  local MCP server ([guide](docs/tools/ai-assistant.md)).
- `plugin/usdNoodles`: our fork of a third-party node editor (no longer
  synced upstream; [fork record](plugin/usdNoodles/FORK.md)); preserve its
  license. Embedders use `UsdNoodles.api` (`open_editor`, `EditorSession`);
  the usdview plugin is `host/usdview/`, and the sealed layer packages and
  their import rules are in
  [the architecture notes](docs/concepts/graph-editor-architecture.md),
  enforced by `tools/check_graphview_layers.py`.
- `tools`: the `rigExecPose`, `rigExecBake`, and `rigExecReplayInputs`
  command-line programs, and the test selector behind `bin/test_changed.sh`.
- `examples`: sample stages and procedural generators. The biped's eye
  shader keeps its own EULA; see `THIRD_PARTY_NOTICES.md`.
- `tests`: C++ suites, Python model tests, and graphical viewer tests.

## Unified evaluation loop

Native, frozen, and binary runtime evaluation must use the shared operation
graph, dependency compiler, readiness rules, and kernels. Add behavior through
declared inputs, outputs, and producers in that graph. Do not introduce a
second evaluator, fallback walk, private-stage evaluation path, or separate
pre/post pass that computes rig results outside the unified loop. Independent
reference checks remain optional judges, never production fallbacks.

Reuse compiled dependency edges and cluster closures for invalidation and
cache queries; do not rebuild a parallel dependency model or expand all
transitive dependencies on each edit. Preserve exact producer/version binding,
cycle handling, and native/frozen/runtime parity. See
[evaluation and checks](docs/concepts/baked-vs-dynamic.md).

## Rig semantics

- A prim's role comes from its schema and wiring, wherever it sits under
  `RigExecRoot`; a mover is any prim with `rigExec:moves`. `Movers`,
  `Solvers`, `Controls`, `Joints`, and `Weights` scopes are authoring
  conventions. Never key discovery, validation, UI, or tooling on a scope
  name (`bin/lint` rejects those literals in engine libraries).
- Non-tool systems must not depend on a prescribed stage hierarchy beyond
  the hierarchy semantics explicitly defined by the graph-compilation rules.
  Do not expect prims at hard-coded paths, under particular named parents,
  at fixed nesting depths, or in a required sibling layout. Discover and bind
  prims through schemas, authored relationships and connections, and the
  rule-based graph compiler. Authoring tools may create conventional layouts;
  those layouts must not become requirements for compilation, evaluation,
  playback, or imaging.
- Dependencies decide order. Do not let evaluator structure choose an order
  or which version of a value a consumer reads; a consumer that needs another
  version declares it with `rigExecReadPhase`. An undeclared connection or
  relationship reads `base`.
- When authoring a rig, express order through the hierarchy first: sibling
  order and nesting decide every stack. Declare `rigExecReadPhase` only on an
  input whose `base` and `final` differ and that the hierarchy cannot
  reorder, such as a joint a constraint revises above its last solver, a
  cage other movers deform, or a property math movers revise. Do not add it
  by habit; where nothing revises the input, the marker changes nothing.
- Every operation runs in native, frozen, and `.rigexec` evaluation without
  per-evaluator special cases. When one evaluator lacks support, add it there;
  refusing the bake so another path runs is not a fix. Refuse only genuine
  cycles, and refuse them in every evaluator.
- Topology is fixed per compiled rig. Point counts, indices, skin layouts, and vertex
  groups are compiled once; reconnecting a mover to new geometry
  recompiles. Do not sample, hash, or validate topology per frame.
- A `.rigexec` holds a static graph, its static data, and inputs with
  defaults. Never add per-time records; the runtime computes results rather
  than replaying them.
- Core code never names an external mover. Plugin movers go through the
  generic contract in [external movers](docs/concepts/external-movers.md).
- Name schema types, prim-role names, attribute names, and repeated tokens
  through the schema libraries' codified constants (`UsdGeomTokens->guide`,
  `libs/rigExecSchema/schemaTokens.h` for the codeless RigExec schema,
  `TF_DEFINE_PRIVATE_TOKENS`), never through string literals at the use
  site. Declare each token once at namespace scope and reuse it.
  `libs/rigExecSchema/schemaNames.h` spells every RigExec type, attribute,
  value token and provider computation name once as plain text, so the
  binary runtime (no OpenUSD library) compares the same spelling;
  `schemaTokens.h` interns those constants for stage-side code. Keep both in
  step with `schema.usda`.
- Never write back to the stage. Compile, evaluation, activation, caching,
  playback and imaging author nothing: no session-layer or edit-target
  opinions, no derived relationship targets or defaults, no cached results.
  A value derived from the scene is resolved at compile into the compiled rig
  as a declared input, the same way in every evaluator; display-only results
  go to Hydra as primvars. Only the authoring APIs (`rigExecAuthoring`, the
  `usdview` editors, explicit tools on their own stages) write to a stage.

## No-mutex zones and thread ownership

Operation bodies, numerical kernels, and the frozen worker's private arena
are no-mutex zones. Do not add mutexes, lock-taking helpers, shared mutable
caches, or blocking synchronization there. This includes indirect locks from
profiling and logging: collect per-step data locally and publish it at the
existing boundary. Respect the contracts in
[bodyPurity.h](libs/rigExec/internal/bodyPurity.h),
[bakedSchedule.h](libs/rigExec/internal/bakedSchedule.h), and
[frozenContext.h](libs/rigExec/api/frozenContext.h).

Sample live USD inputs on the owning thread before dispatch. Computation
bodies consume captured facts and declared typed values; workers own their
mutable arenas and must not access the live stage, evaluator, or imaging
registry. Solve sharing through immutable snapshots and explicit ownership,
not by wrapping a live evaluator or stage in a new mutex.

The background scheduler's locks (`rigExecPlayback`), and the
cache-publication and registry locks, belong to their documented
coordination boundaries. Preserve their lock order and generation
fences; do not extend their scope into computation or add locks to hide an
ownership violation. Keep authoring and UI callbacks on their owner thread.
A queued UI callback still blocks that thread while it runs: offload only
detached work through the existing worker path, and measure both dispatch and
completion latency when fixing interaction stalls.

### Copy-on-write (CoW)

Share immutable compiled data and completed buffers across native, frozen,
runtime, cache, and imaging consumers. When a revision needs to change shared
data, detach only the affected storage before writing; keep unchanged storage
shared. Retained snapshots, history packets, and cache entries must keep their
original values. Do not deep-copy a whole rig or all geometry for a local edit,
or cast away constness to mutate a published result.

Read shared arrays through const interfaces; non-const access can trigger a
CoW allocation even when the caller only reads. Recycle a buffer only when its
owner has exclusive write access and no outstanding readers or views. A
reference-count check alone does not establish thread ownership. CoW must
preserve graph value versions, invalidation, and publication fences, and must
not introduce locks into computation. When changing sharing or buffer reuse,
verify that retained results stay unchanged and unaffected storage stays shared.

### Hidden locks

Compile, digest, baked and frozen steps, and runtime execution run on
parallel lanes. Many ordinary calls take a lock and serialize those lanes:

- Building a `TfToken` from text (`TfToken("name")`, `TfToken(str)`,
  `TfToken::Find`) locks the global token registry. Make tokens
  namespace-scope constants or `TF_DEFINE_PRIVATE_TOKENS`, or build them once
  before parallel work and pass them in. Copying, comparing, and hashing an
  existing token is free.
- `SdfPath` locks a node-table shard when it parses text, creates a node
  (`AppendChild`, `AppendProperty`, `ReplacePrefix`, and similar), or drops
  the last reference to one. `GetString()`, `GetText()`, and `GetAsToken()`
  intern the text under a lock; on parallel lanes and per-frame paths,
  spell paths with `RigExecPathText` or `RigExecSpellPathText` from
  [pathText.h](libs/rigExec/internal/pathText.h). A single-threaded Build pass that
  spells each path once is faster with `GetString()`: a fresh memo spells
  every ancestor again. Measure before converting one.
- A function-local `static` runs a thread-safe initialization guard. Library
  calls hide some: `TfToken::GetString()` on an empty token reads one, and
  `SdfPath::IsPrimPath()` may.
- `RIGEXEC_PROFILE_SCOPE` takes the profiler's event mutex for every
  interval it records while profiling is on. Steps never open one: they
  store their own clock reads and the epilogue replays them.
- Posting a Tf diagnostic (`TF_WARN`, `TF_CODING_ERROR`, a failing
  `TF_VERIFY`), `TF_DEBUG` output, and `printf` all lock. On MSVC,
  constructing any iostream, `std::ostringstream` included, takes the global
  locale lock. Collect messages per step and publish them at the boundary.
- `getenv` takes the C runtime's environment lock on Windows, and `TfType`
  lookups take the type registry lock. Read settings once at Build or Open.

Keep per-slot results rather than shared containers on parallel paths.
`tools/check_hidden_locks.py` (in `bin/lint`) fails on a new text-built
token, guarded static, environment read, or lock in the parallel-lane
sources; list a deliberate site in `tools/hidden_locks_allowlist.txt`. It
cannot see path text or locks inside library calls, so review those by hand.
Do not convert a `static` table into a local rebuilt per call on a hot path:
build it once at namespace scope instead.

## Build and verify

### Checks: run `bin/lint`

`bin/lint` (or `just lint`) runs every textual check CI runs, in about ten
seconds and with no build tree. Run it before testing and again before
committing; it replaces rereading this file's mechanical rules. It covers:

- USD-free includes, kernel includes, the header-only `rigExecEvalCore`,
  authoring-scope literals, tracked build/site/assistant files and local
  paths (`tools/check_agent_rules.py`);
- hidden locks, `rigExec/internal` includes, test links, bare `new`, dropped
  OpenUSD libraries, usdNoodles layers and the license manifest, including
  source headers that contradict their family (no Pixar header on owned
  code) (`tools/check_*.py`);
- generated node pages against their sources (`docs/build_pages.py --check`);
- C/C++ formatting of changed files with clang-format 18.1.8
  (`uv tool install clang-format==18.1.8`; `just format` fixes). Formatting
  does not enforce naming, header guards or braces; review those.

What the checks cannot see stays a review duty: the unified loop, rig
semantics, no-mutex zones, CoW, path text and locks inside library calls,
and the ownership shape a `make_shared` or `TfRefPtr` hides.

### Allocation and ownership

Owned objects go through `std::make_unique`, or `std::make_shared` only for
real shared ownership (never to reach a constructor); `new T[]` becomes
`make_unique<T[]>(n)`. A required non-null parameter takes a reference; a
raw pointer is only optional or borrowed access, null-checked, never owning.
`tools/check_allocations.py` rejects a new `new` expression; deliberate
sites live in `tools/allocations_allowlist.txt`. Accepted exceptions:

- Factory-only construction through a private passkey that is not an
  aggregate and not default-constructible
  (`struct _FactoryTag { explicit _FactoryTag(int) {} };`). An empty
  aggregate tag is no gate in C++17 (`T({}, args...)` reaches it); prove a
  gate with a compile-time probe at the constructor's real arity. Do not
  friend `std::make_unique`/`make_shared` or change a public factory's
  signature to get around it.
- OpenUSD intrusive objects stay `TfRefPtr`-owned: `make_unique`, then adopt
  once with `TfCreateRefPtr(candidate.release())`. Never wrap a `TfRefBase`
  in `shared_ptr` or build a `TfRefPtr` from a raw pointer.
- `.release()` only into a named receiving owner or a documented
  process-lifetime contract (mover-registry snapshot, structural-verify
  exit-hook counts, golden-suite node, `rigExecGpu`'s Vulkan runner, tests
  that keep an evaluator open). Do not swap such a lifetime for a
  destructing static: that brings a shutdown-order failure.
- The C allocator pairing in `libs/rigExecBinary/transport.cpp` is not a
  `new` expression; leave it alone.

### Build and test

Use an unchanged OpenUSD 26.08 install, CMake 3.26+, Ninja, C++17 and a
compatible Python. `USD` and `PY` configure the helper scripts; their
defaults look for a sibling dependency install. Make the whole set of
related changes, then build once; do not alternate edit, rebuild and test.

`bin/build_rigexec.sh` / `.bat` configure, build everything and run the
whole suite (`--no-test` skips it); use them for a fresh checkout only. They
write `build/compile_commands.json` (read by `.clangd`) and use ccache when
it is on `PATH`; `RIGEXEC_FAST_BUILD=1` shares one ccache across sibling
worktrees. Run ctest, and any script that imports `pxr` or `rigexec`, from a
shell that sourced `bin/_env.sh` (or called `bin\_env.bat`); a script that
builds its own subprocess environment sets `PXR_PLUGINPATH_NAME` itself.

The inner loop for one library, smallest first:

```sh
bin/test_changed.sh <changed paths>                     # print the direct and transitive sets
ctest --test-dir build -L <library> -LE variant -j 4    # the library's own suites (after building them)
bin/test_changed.sh --run --quick <changed paths>       # build the direct set, run it without reruns
bin/test_changed.sh --run <changed paths>               # the whole direct set, before pushing
```

`--run` runs `CTEST_PARALLEL_LEVEL` tests at a time (default: the core
count, at most 8). `--quick` leaves out the `variant`, `Cones_*` and
`ExampleParity*` reruns, which are most of a direct set's time.

The direct set comes from CMake link lines and misses tests: private links,
reruns of an executable under another name, and tests that drive a tool
through a script. A coverage map selects from what each test actually ran,
by changed function:

```sh
tools/coverage_tests.py record build-cov coverage-map.json --functions   # once, ~45 min on 4 cores
bin/test_changed.sh --run --quick --cov=coverage-map.json <changed paths>
```

`tools/coverage_tests.py --help` says how to configure `build-cov`. An edit
outside a function body, or in a file the map lacks, falls back to the file
or the library set, and tests added after the map was recorded always run.
Run the direct set without `--cov` before pushing.

Each test carries a label per project library on its own link line
(`rigExecGraph`, `rigExecRuntime`, `rigExecScene`, ...), `usd-free` when it
links no OpenUSD library, `fast` for usd-free or math-only tests, and
`variant` when it reruns a suite under another schedule, environment or
driver (`*Serial`, `*FineClusters`, `*Graph_*`, `*_serial`/`*_parallel`,
`*DigestGate`, `*ScopedClears`, `*Python`). The selector follows public and
interface links and one level of `#include`: for a header edit, read its
`--explain` output and pass the `.cpp` files that include it as well.
`RIGEXEC_BUILD_DIR` selects another configured tree.

Tiers, with wall times on a 4-core Linux machine (measured 2026-12-02;
the direct sets are for one `.cpp` edit, build included):

| Tier | Command | Time |
|---|---|---|
| lint | `bin/lint` | ~10 s |
| usd-free | `ctest --test-dir build -L usd-free -j 4` | 13 s |
| direct, quick | `bin/test_changed.sh --run --quick <paths>` | 2.5 min (rigExecMath) to 7.5 min (rigExecGraph) |
| direct | `bin/test_changed.sh --run <paths>` | 5 min (rigExecMath) |
| pull-request sample | `RIGEXEC_EXAMPLE_SAMPLE=1 ctest --test-dir build -LE variant -j 4` | 2.2 min |
| quick | `ctest --test-dir build -LE variant -E 'Cones_\|ExampleParity' -j 4` | 9.5 min |
| pre-push | `ctest --test-dir build -E 'Cones_\|ExampleParity' -j 4` | ~16 min |
| whole | `ctest --test-dir build -j 4` | 23 min |

The pull-request sample is what CI runs on a pull request: the variant
reruns are left out, and `RIGEXEC_EXAMPLE_SAMPLE=1` makes the slow suites skip
their biped cases (`tests/rigExecExampleSample.h`), keeping every small
example and one biped round trip (`verify_binary_biped_Biped_anim`). Main and
nightly runs sweep every example, so a change to the biped or to code only it
reaches needs the quick tier or more before you push. Measured 2026-12-04.

A rebuild from a warm ccache takes seconds where a cold one takes 20
minutes, so keep ccache on and share it (`RIGEXEC_FAST_BUILD=1`). The
pre-push tier is required before pushing and before a change that touches
scheduling, environment switches, serial/parallel evaluation or the Python
bindings.
CI on a pull request runs every test but the `variant` reruns on every
platform; pushes to main and a nightly run include them
(`.github/workflows/usdrig.yml`).

`tests/fixtures/minimal.rigexec` is the checked-in program
`testRigExecRuntimeFixture` opens; files of an older format are refused, not
upgraded, so re-bake the fixtures when the format changes. Fixed
floating-point captures have a reference configuration
([fixture checks](tests/fixtures/README.md)). Do not change tolerances just
to make failures disappear.

`-DRIGEXEC_WITH_USD=OFF` builds only the engine targets and the tests
outside the `if (RIGEXEC_WITH_USD)` blocks of `CMakeLists.txt`; keep a new
test outside those blocks when its links are USD-free. That package installs
no header that reaches `pxr/` (`tools/rigexec_usd_headers.txt`, kept current
by `tools/check_internal_includes.py`); check it with
`cmake -S . -B build-engine -G Ninja -DRIGEXEC_WITH_USD=OFF`,
`cmake --build build-engine` and `ctest --test-dir build-engine -L usd-free`.
`bin/check_runtime_usd_free.sh` compiles the runtime with no `pxr` include
path (gcc/g++ only).

Use `bin/test/run_python_tests.sh` or `.bat` only for Qt-free interaction
changes, and the relevant `bin/test/run_testusdview*` helper only for
viewport changes; CI runs only the usdNoodles drivers, so run the others
yourself when a change touches them. The `execstack` and `ikfk_opacity`
helpers need ignored `biped_*.usda` stages. Report the checks you ran and
any dependency or graphics test you could not run.

Linking rules the checks do not cover:

- No target links `usdSkel` or OpenExec (`bin/lint` fails on it): read and
  author a BlendShape prim by name (`BlendShapeText` in
  `libs/rigExecSchema/schemaNames.h`) through the generic Usd/Sdf API; the
  exec-row goldens (`tests/fixtures/README.md`) pin what OpenExec once judged.
- A new test, bench or probe that compiles a stage through `rigExec` alone
  joins the `rigExecScene` list near the end of `CMakeLists.txt`; without it,
  compile returns false with a missing-scene diagnostic. One that runs a
  cpu-reference, golden or exec-row capture joins the `rigExecOracle` list
  beside it. Manual linker users call `RigExecRegisterScene()` or
  `RigExecRegisterOracle()` and keep the library loaded.
- A Windows DLL exports only its own objects, so archives `rigExec` links
  privately are re-exposed in `cmake/WindowsArchiveLinks.cmake`. Keep
  Windows-only links there: the selector reads the root `CMakeLists.txt` as
  text and ignores `if()`. After changing link visibility or splitting a
  library, build every target on Windows (`cmake --build build -- -k 0`).

### Windows and Git Bash

- USD layer identifiers use forward slashes on Windows, while
  `std::filesystem::path::string()` can contain backslashes. When checking a
  diagnostic that names a layer, compare against `SdfLayer::GetIdentifier()`
  rather than the native filesystem spelling.
- Git Bash and PowerShell have no MSVC environment, so `cmake --build` fails
  as soon as anything compiles. `bin/test_changed.sh --run` stops at its
  build step, and the `usdview` helpers rebuild first and then report
  "build failed". Build with
  `cmd //c 'call bin\_vcvars.bat && cmake --build build --target <targets>'`
  from Git Bash (`cmd /c "..."` from PowerShell), then run the ctest line.
- Git Bash rewrites an argument or environment value that starts with `/`
  into a Windows path: `/Rig/Geo` reaches Python as
  `C:/Program Files/Git/Rig/Geo`, and the prim lookup silently fails. Pass
  prim paths without the leading slash, or put them in a script file. Do not
  set `MSYS_NO_PATHCONV=1` with `_env.sh`; it also stops the conversion of
  the paths `_env.sh` exports.
- Under Git Bash, write `PXR_PLUGINPATH_NAME` entries as `/c/...`, not
  `C:/...`: the drive colon splits the list and the plugin silently fails to
  load.

Keep USD row-vector conventions explicit at math boundaries and avoid stage
access inside pure computation callbacks.

## Documentation and release hygiene

Edit node prose in `docs/operator_notes.py` and schema docs, then regenerate
with `python docs/build_pages.py`. It rewrites `docs/nodes/*.md` and
`docs/index.md`; `bin/lint` fails when they drift from their sources. Handwritten guides live in
`docs/concepts` and `docs/specs`. `docs/build_html.py` produces ignored
`docs/site` output. MkDocs publishes `docs/` through `mkdocs.yml` and
`.github/workflows/docs.yml` with `--strict`; its `site/` output is ignored.
Keep Markdown links relative and verify their targets after moving files.

A new tracked file, legal text or vendored dependency goes into
`tools/license_manifest.json` (`bin/lint` audits it; `tools/check_licenses.py
--install <prefix>` or `--archive <path>` audits a package). The manifest is
the only exception source: never assign a license to a file it records as
unresolved.

Keep code comments to the critical minimum. Add one only when a reader would
otherwise misread or break the code: a contract or invariant, a numerical or
coordinate convention, ownership or threading rules, a non-obvious
constraint, or a pointer to a cited source. Keep it to a line or two. Do not
narrate what the code does, restate names or types, or explain routine
steps, and omit change diaries, issue transcripts, and product comparisons.
When a change makes an existing comment wrong or unnecessary, fix or delete
it. Before reporting a change, reread every comment it adds and remove any
that is not critical. Preserve copyright, license, source attribution, and
tooling directives.

Describe behavior in project terms. Cite public algorithm sources in
`docs/references.md` and link them from affected kernels or guides. Never
replace missing provenance with a claim of originality. Root MIT terms apply
to original project work; third-party material retains its existing terms.

Do not commit credentials or research-paper copies (`bin/lint` catches
tracked build trees, generated sites, assistant state, `docs/sizzle` and home
paths). Do not reintroduce archived plans or performance diaries as
specifications. Keep one-off investigation scripts, image prompts, capture
manifests and trial implementations outside this checkout; a new utility
belongs here only with a supported purpose, documented inputs and
dependencies a fresh checkout has.
