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
  `registry`, `compile`, `program` and `exec` behind the `api/` headers
  `registry.h`, `rigDesc.h`, `compile.h`, `evaluator.h`, `taps.h`,
  `taskSystem.h`, `addressWait.h`, `gpuDevice.h` and `opPorts.h`. A shared library, so a
  process has one registry; it links `rigExecGraph` and no OpenUSD library. `rigExec`,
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
  hosts read other frames (onion skins, exports). Without a Hydra chain,
  `python/rigexec/imaging.py` reads what the displayed generation published
  (set the time first). 2D artwork binds through a `RigExecSkinMover` with
  authored `rigExec:jointIndices`/`rigExec:jointWeights`, like 3D skins;
  `skeleton2dTranslation` in `libs/rigExecScene` translates the 2D
  skeleton. The registry's coordination domains compile into five private
  object libraries — `rigExecImagingContext` (`registryDirectory.cpp`,
  `registryLifecycle.cpp`, `registryPublication.cpp`,
  `registryInvalidation.cpp`, `registryUpstream.cpp`,
  `registryDiagnostics.cpp`), `rigExecImagingFrames` (`registryWarmWork.cpp`,
  `registryWarming.cpp`, `registryCache.cpp`, `registryFrameDemand.cpp`),
  `rigExecImagingInteraction` (`registryPreview.cpp`),
  `rigExecImagingQueries` (`guideBounds.cpp`, `guideExtent.cpp`) and
  `rigExecImagingHost` (`registryCapi.cpp`) — composed into the single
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
- `plugin/usdNoodles`: bundled third-party node editor; preserve its license.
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
  name.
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
- Avoid raw pointers. Owned objects go through `std::unique_ptr` /
  `std::shared_ptr`; a required non-null parameter takes a reference (or a
  const reference for a read-only borrow); a raw pointer appears only as
  optional or borrowed access, is null-checked before use, and never owns.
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
Before reporting a change, search every added line for these calls and for
`mutex`, `lock`, `call_once`, and `static`. Audit every commit of the task
and anything merged or ported into it, not only the last diff.
`tools/check_hidden_locks.py` runs in CI and fails on a new text-built
token, guarded static, environment read, or lock in the compile, graph,
math, runtime, sampler, and playback sources. It cannot see path text or
locks inside library calls. List a deliberate site in
`tools/hidden_locks_allowlist.txt`.
Do not convert a `static` table into a local rebuilt per call on a hot path:
build it once at namespace scope instead.

## Build and verify

### C++ formatting

Use clang-format 18.1.8 and the root `.clang-format`, adapted from OpenUSD's
80-column, K&R conventions. Install with `uv tool install clang-format==18.1.8`.
Run `python3 bin/format_cpp.py --base origin/main` to check the changed C/C++
files, or add `--fix` to format them. Explicit repository-relative files can
be supplied instead of `--base`; `--all` audits all owned C/C++ files. The
comparison includes staged, unstaged and untracked changes. Selected files
are formatted in full; unchanged files are not reformatted as part of adoption.

Generated FlatBuffers headers, `third_party/`, `thirdparty/`, `plugin/usdNoodles/`, and build
output are excluded. Preserve include order and documentation. Formatting
does not enforce naming, header guards, or mandatory control-flow braces;
those remain review responsibilities. Do not apply Pixar copyright headers
to usdRig-owned code. CI's `clang-format` check uses the same pinned version;
the formatter can be run locally before builds. A failing formatting CI check
blocks merging alongside the other checks.

### Allocation and ownership

Bare `new` allocation expressions are replaced by `make_unique` for unique
ownership or `make_shared` for actual shared ownership; `new T[]` becomes
`make_unique<T[]>(n)`, and the TU includes `<memory>`. Do not pick
`make_shared` to reach a constructor: keep unique ownership unique. Four
exceptions are accepted:

- Factory-only construction reaches a private constructor through a private,
  non-aggregate, non-default-constructible passkey such as
  `struct _FactoryTag { explicit _FactoryTag(int) {} };`, with a public
  tagged constructor delegating to the old one. An empty aggregate tag is not
  a gate in C++17: an outside caller writes `T({}, args...)` and
  value-initializes the tag. Prove a gate with a compile-time probe that
  rejects `T({}, args...)` at the constructor's real arity. A tag is still a
  gate where the constructor stays private. Do not friend `std::make_unique`
  or `std::make_shared`, and do not change a public factory signature or
  owning return type to get around the gate.
- OpenUSD intrusive objects stay `TfRefPtr`-owned: build with `make_unique`
  and adopt exactly once with `TfCreateRefPtr(candidate.release())`. Never
  wrap a `TfRefBase` object in `shared_ptr`, and never build a `TfRefPtr`
  from a raw pointer through its incrementing constructor.
- An explicit `.release()` is allowed only into a named receiving owner or a
  documented process-lifetime contract, with a brief comment where it is not
  obvious: the mover-registry snapshot, the structural-verify exit-hook
  counts, the golden-suite node adopted by the intrusive list, the Vulkan
  device runner of `rigExecGpu`, and test paths that deliberately keep an
  evaluator open. Do not
  replace such a lifetime with a destructing static: that brings in a
  shutdown-order failure.
- Generated FlatBuffers headers under `libs/rigExecBinary/generated`,
  `thirdparty/`, and `plugin/usdNoodles/` are excluded. The C allocator
  pairing in `libs/rigExecBinary/transport.cpp` (`std::malloc` and
  `std::free` behind `ISzAlloc` and `FreeBuffer`) is not a `new`
  expression; leave it alone.

The same rule covers raw pointers: an object that a local pointer owns goes
through `std::unique_ptr`, and a raw pointer is only borrowed or optional
access. `tools/check_allocations.py` runs in CI and fails on a new `new`
expression in the owned sources: bare `new T`, `new T{}`, `new T[n]`, one
split across lines, and placement `new (buffer) T`, which is reported as its
own kind. Comments, string literals and `operator new` definitions are not
hits. The deliberate exceptions sit in `tools/allocations_allowlist.txt`, one
`file | kind | line` entry each. The scan is textual, so review still judges
the ownership shape a `make_shared` hides, a `TfRefPtr` built from a raw
pointer, or a passkey gate that is really an aggregate.
`testRigExecAllocationChecker` runs the checker's `--self-test` over synthetic
sources of every form above; extend `_SELF_CASES` when the extractor changes.
Keep the exceptions above in sync with the code they describe.

### Build and test

Use an unchanged OpenUSD 26.08 install, CMake 3.26+, Ninja,
C++17, and a compatible Python interpreter. `USD` and `PY` configure helper
scripts; their defaults look for a sibling dependency install.

1. Read relevant code and current changes before editing. Preserve user work.
2. Make the whole set of related changes, then build once. Do not alternate
   one edit, a rebuild and a test run.
3. Before testing, and again before committing, review the whole change
   against this file's rules: unified loop, rig semantics, no-mutex zones,
   CoW, hidden locks, USD-free runtime, and documentation hygiene. Fix every
   violation first; do not test or commit code that breaks a rule here.
4. Rebuild only the targets you need, e.g.
   `cmake --build build --target testRigExecOpValues rigExecPose`.
   `bin/build_rigexec.sh` / `bin\build_rigexec.bat` configure, build
   everything, and run the whole ctest suite unless given `--no-test`; use
   them for a fresh checkout only.
5. Run the smallest set of tests that covers the change, capped at 4 minutes
   of wall clock. `bin/test_changed.sh <paths>` prints that set.
   `bin/test_changed.sh --run <paths>` builds the direct executables and
   runs them. `RIGEXEC_BUILD_DIR` selects another configured tree for the
   helpers and `bin/test_changed.sh --run`. The direct set is the inner
   loop; run the transitive set before pushing. Both follow public and
   interface links, so a private dependency stays inside the library that
   links it. The ctest line uses
   labels: `usd-free` when every selected executable links no OpenUSD
   library, otherwise the project libraries named on those executables'
   own link lines. `-R` keeps the run to the selected tests.
   For a header edit, read the `--explain` output: the selector follows one
   level of `#include`, so a header reached only through another header
   selects nothing. Pass the `.cpp` files that include it as well.
   `ctest --test-dir build -L fast` is the short tier.
   Tiers: tests that rerun a suite under another schedule, environment or
   driver (`*Serial`, `*FineClusters`, `*Graph_*`, `*_serial`/`*_parallel`,
   `*DigestGate`, `*ScopedClears`, the `*Python` tests) carry the `variant`
   label. The quick tier, for a prepare commit, is
   `ctest --test-dir build -LE variant -E 'Cones_|ExampleParity' -j 4`. The
   whole suite, `ctest --test-dir build -E 'Cones_|ExampleParity' -j 4`, is
   required before pushing and before a change that touches scheduling,
   environment switches, serial/parallel evaluation or the Python bindings. `ctest -L usd-free`
   runs without a stage. `tests/fixtures/minimal.rigexec` is the checked-in
   program `testRigExecRuntimeFixture` opens. Files of an older format are
   refused, not upgraded: re-bake the fixtures when the format changes.
   `bin/build_rigexec.sh` writes `build/compile_commands.json` and uses
   ccache when it is on `PATH`. `.clangd` reads that database.
   For local rebuilds, `RIGEXEC_FAST_BUILD=1` before the build script (or
   `-DRIGEXEC_FAST_BUILD=ON`) compiles through one ccache that sibling
   worktrees share, without precompiled headers; CI keeps the default.
   `bin/check_runtime_usd_free.sh` compiles the runtime with no `pxr`
   include path; it calls `gcc` and `g++`, so it does not run under MSVC.
   `-DRIGEXEC_WITH_USD=OFF` (default `ON`) configures with no OpenUSD or
   OpenGL and builds only the engine targets, the tests outside the
   `if (RIGEXEC_WITH_USD)` blocks of `CMakeLists.txt` and an engine-only
   package; keep a new test outside those blocks when its links are USD-free.
   That package installs no header that reaches `pxr/`:
   `tools/rigexec_usd_headers.txt` lists the ones it leaves out, and
   `tools/check_internal_includes.py` keeps the list current.
   Check it with `cmake -S . -B build-engine -G Ninja -DRIGEXEC_WITH_USD=OFF`,
   `cmake --build build-engine` and `ctest --test-dir build-engine -L usd-free`
   (CI's `engine-no-usd` job).
6. Use `bin/test/run_python_tests.sh` or `.bat` only for Qt-free interaction
   changes, and the relevant `bin/test/run_testusdview*` helper only for
   viewport changes. The `execstack` and `ikfk_opacity` helpers need ignored
   `biped_*.usda` stages and exit with "stage not found" in a fresh checkout.
7. Report checks actually run and any unavailable dependency or graphics test.

CI runs Release builds, `ctest -R '^testRigExec' -E 'Cones_|ExampleParity'`,
and installed-consumer checks on Linux, Windows and macOS. Linux also runs
the USD-free runtime compilation check. The usdNoodles job runs
`ctest --test-dir build -R '^testUsdNoodles$'` and the four editor drivers
`bin/test/run_testusdview_noodles_rename.sh`,
`bin/test/run_testusdview_noodles_values.sh`,
`bin/test/run_testusdview_noodles_icons.sh` and
`bin/test/run_testusdview_noodles_touch.sh` under xvfb with Mesa software
rendering. Every other `bin/test/run_testusdview*` helper and the rigExec
Python bindings are local-only; run those yourself when a change touches
them.
Fixed floating-point captures have an explicit reference configuration; see
[fixture checks](tests/fixtures/README.md). Every platform runs exact backend
parity in both scalar and SIMD modes, plus the numerical-reference suites.

Run ctest, and any script that imports `pxr` or `rigexec`, from a shell that
sourced `bin/_env.sh` (or called `bin\_env.bat`). It puts this build's USD
and Python first and points `PXR_PLUGINPATH_NAME` at the generated schema and
imaging resources; otherwise another `pxr` or an inherited plugin path can
load instead. A script that builds its own subprocess environment sets
`PXR_PLUGINPATH_NAME` explicitly rather than inheriting it.

Linking rules:

- No target links `usdSkel`. Read and author a BlendShape prim by name
  (`BlendShapeText` in `libs/rigExecSchema/schemaNames.h`) through the
  generic Usd/Sdf API. No target links OpenExec (`exec`, `execUsd`,
  `execGeom`, `ef`, `vdf`, `esf`, `esfUsd`): the exec-row goldens
  (`tests/fixtures/README.md`) pin what it once judged.
  `tools/check_pxr_libraries.py` runs in CI and fails on a link to either,
  an include under `pxr/usd/usdSkel` or `pxr/exec`, or an import of their
  Python modules.
- A target that includes a header reaching the vendored FlatBuffers headers
  (anything under `libs/rigExecEvalCore`, `rigExecRuntime` or
  `rigExecBinary`) links a library that carries that include path; one
  that includes a `rigExecMathKernels` kernel header links `rigExecMathKernels`.
  Windows gets both from `cmake/WindowsArchiveLinks.cmake`, so a miss builds
  there and fails on Linux and macOS. `tools/check_test_links.py` runs in CI
  and fails on it; add the target to the matching `foreach()` at the end of
  the root `CMakeLists.txt`.
- A new test, bench, or probe that compiles a stage through `rigExec` alone
  joins the `rigExecScene` list near the end of `CMakeLists.txt`. Without
  it, compile returns false with a missing-scene diagnostic. Core-only tests
  of that failure deliberately omit the scene library. A test that runs a
  cpu-reference, golden, or exec-row capture joins the `rigExecOracle` list
  beside it. Missing oracle support returns false with diagnostics; golden
  APIs without an error channel throw `std::runtime_error`. Both scene and
  oracle targets register automatically in build and installed consumers.
  Manual linker users call `RigExecRegisterScene()` or `RigExecRegisterOracle()`
  and keep the registered library loaded for the process lifetime.
- A Windows DLL exports only its own objects, so a caller of an archive that
  `rigExec` links privately has nothing to resolve against.
  `cmake/WindowsArchiveLinks.cmake` re-exposes those archives on Windows.
  Keep Windows-only links in that file: the selector reads the root
  `CMakeLists.txt` as text, ignores `if()`, and would apply them to every
  platform. After changing link visibility or splitting a library, build
  every target on Windows (`cmake --build build -- -k 0`); its CI job does too.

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

Do not change tolerances just to make failures disappear. Evaluation must
remain non-authoring; scene edits belong in the authoring layer, and
display-only results go to Hydra as primvars, never back to the stage. Keep
USD row-vector conventions explicit at math boundaries and avoid stage access
inside pure computation callbacks.

## Documentation and release hygiene

Edit node prose in `docs/operator_notes.py` and schema docs, then regenerate
with `python docs/build_pages.py`. It rewrites `docs/nodes/*.md` and
`docs/index.md`; do not edit those by hand. Handwritten guides live in
`docs/concepts` and `docs/specs`. `docs/build_html.py` produces ignored
`docs/site` output. MkDocs publishes `docs/` through `mkdocs.yml` and
`.github/workflows/docs.yml` with `--strict`; its `site/` output is ignored.
Keep Markdown links relative and verify their targets after moving files.

When a legal text, a vendored dependency, or the manifest itself changes, add
it to `tools/license_manifest.json` and run `python3 tools/check_licenses.py`,
with `--install <prefix>` for an installed tree and `--archive <path>` for a
tutorial archive. The manifest is the only exception source: never assign a
license to a file it records as unresolved.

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

Do not commit credentials, local paths, build trees, research-paper copies,
assistant state, generated HTML, or `docs/sizzle` content. Keep useful current
docs; do not reintroduce archived plans or performance diaries as specifications.

Keep one-off investigation scripts, image prompts, capture manifests, and trial
implementations outside this checkout. A new utility belongs here only if it
has a supported purpose, documented inputs, and dependencies available to a
fresh checkout. Retain real test fixtures and example generators. Check the
Git candidate file list and packaged archives, not only `.gitignore`: ignore
rules do not remove already tracked files or archive members.
