# Fixture checks

`cmake/FixtureChecks.cmake` registers the skeleton2d, layerBind and volumeSkin
fixture checks. Every platform runs each fixture with `RIGEXEC_ENABLE_SIMD=0`
and `1`. A native run first checks the independent CPU point reference and
writes a build-local capture. Fresh native, frozen and binary-runtime runs
then compare every encoded bit against it over first, held, forward, reverse
and cold visits. These are backend-parity checks, not independent goldens.
CTest fixtures order capture and bake before their consumers and use separate
files for each fixture and arithmetic mode, including parallel CTest runs.

The checked-in `.golden` files are fixed scalar regression captures for Linux
x86-64, GCC 13 and the Ubuntu 24.04 math library, with unchanged OpenUSD 26.08.
CTest checks them on Linux x86-64 GCC 13 builds.
Other hosts run the same numerical-reference suites and backend-parity checks;
they do not compare their math library's last bits against a foreign capture.
Scalar and SIMD skinning accumulate floats in the same order, so one capture
serves both modes; `testRigExecDeterminism` plays every stage in both.

The nested-chain capture was aligned to that reference configuration when the
cross-platform checks were added. All float points, keys, validity, diagnostics
and visit metadata stayed unchanged; the largest double-value change was
1.45e-15. The other four captures were already bit-identical with scalar
skinning. No comparison tolerance was changed.

To review a new reference capture in the reference configuration, source
`bin/_env.sh` and run:

```sh
build/rigExecPose tests/fixtures/skeleton2d/nested_chain.usda \
  --rig /Char/Rig --frames 0,1,2,3,4 --cpu-reference \
  --golden-out /tmp/nested_chain.golden
```

Review the full diff and run the numerical-reference and backend-parity tests
before replacing a checked-in capture. A new native capture alone does not
establish semantic correctness. The independent numerical expectations live in
`testRigExecSkeleton2dKernel`, `testRigExecSkeleton2d`, `testRigExecLayerBind`
and `testRigExecVolumeWeights`; CPU/SIMD comparisons also run in
`testRigExecParallelKernels`.

## Exec-row goldens

`execRows/<reference>/<fixture>.golden` hold, per frame, the rows the baked
program's step bodies store: the row key, a digest of the inputs the step
body read, and the exact value it stored. The sets were first recorded while
OpenExec judged every row bit for bit; OpenExec has since left the engine, and
these goldens stand in for that judge. `testRigExecExecGoldens` captures the
same rows from the production evaluator and compares them. `<reference>`
names the platform, architecture and compiler that recorded the file
(`RigExecExecRowsReference`).

The format (`rigexec-golden 3`, read and written by
`tests/execRowsGolden.h`) has four header lines: the fixture and rig, the
recording reference, and `tolerance extent=<L> history=<0|1>`. `L` is the
diagonal of the rig's rest extent: the landmarks of every rest frame the
first visit composes, united with the stage's geometry bounds under the
asset root. `history=1` marks a rig with windowed (history-dependent) ops.
Each `v` row carries `k=`, the kind of every number in its value, in
order and run-length coded:

| Kind | Meaning | Foreign tolerance |
|---|---|---|
| `X` | integer, key, flag, validity, count | exact |
| `L` | length: frame landmarks, translation rows, points | `2^-17 max(1, L)` |
| `U` | unitless: 3x3 linear parts, quaternions | `2^-17` |
| `W` | weight in [0, 1] | `2^-20` |
| `S` | scalar: moved properties, avars | `2^-17 max(1, abs(ref))` |

Keys, value types, array lengths and every other non-numeric token compare
exactly everywhere. In a `history=1` file every non-exact kind is bounded by
`2^-8` of its scale instead, and non-finite values must match.

A frame with more than 512 rows (the biped stages) keeps one `g` line per
step kind: the kind, its row count and an exact digest over the rows' keys,
input digests and full-precision values. The published kinds
(`ComposeSubtree`, `ProviderMatrix`, `Solve`) add an `n` line, a digest
of their keys, and one `p` line per row holding the row's ordinal, kinds and
value with every double narrowed to float bits. A `p` row identical to the
previous visit's (same keys digest, same narrowed value) is left out and
carried forward when the file is read. Intermediate kinds (`RestCompose`,
`LadderCompose`, `OriginalConstraint`) and weight packets are digest only.

The configuration that recorded a set compares its file as text, every bit.
Any other configuration compares against the authoritative
`linux-x86_64-gcc13` set (or, for a rig that set lacks, the first set that
has it) with the tolerances above: the same visits, rows, keys, kinds and
`g` counts, `n` digests exactly, `in=` and `g` digests ignored.
`testRigExecGoldenComparator` is the comparator's self-test.

CI records every set on nightly and manual runs: each Linux ctest shard
uploads `exec-rows-linux-shard<n>` (merged into `exec-rows-linux`), the macOS
and Windows jobs of `platform-cpp` upload `exec-rows-macos` and
`exec-rows-windows`, and the first shard uploads `fixture-goldens-linux`;
`tools/regenerate_goldens.py --from-ci` places them. Pull request and push
runs have no macOS job, so re-record from a manual run on the branch
(`gh workflow run usdrig.yml --ref <branch>`). The sets hold the same
rows and keys; only the last bits of floating-point values differ, from the
math library. The checked-in sets are `linux-x86_64-gcc13`,
`macos-arm64-clang17` and `windows-x86_64-msvc1944`, all from one CI run. A
configuration whose compiler version names no checked-in set, such as a
development machine with another MSVC, compares in tolerance mode.
`testRigExecGoldenSetsAgree` checks that every set holds exactly the Linux
set's rigs, names its own reference, and agrees with the Linux set within
the foreign tolerances.

Every rig the `example_graph_*` tests run, plus `computed_ik_space` and the
six `independentConstraints` stages, has a golden: `rigexec_add_exec_rows_test`
in `CMakeLists.txt` registers `testRigExecExecGoldens_<name>` with the first,
middle and last of the rig's frames.

A change that alters rows on purpose re-records them from the production
evaluator on each reference configuration, and the commit carries the
reviewed diff. From a shell that sourced `bin/_env.sh`:

```sh
RIGEXEC_RECORD_EXEC_ROWS=1 ctest --test-dir build -R '^testRigExecExecGoldens_<name>$'
git diff tests/fixtures/execRows
```

The test writes `tests/fixtures/execRows/<reference>/<name>.golden` for the
configuration it runs on (omit `<name>` to record every rig). A new rig is
recorded the same way after adding its `rigexec_add_exec_rows_test` entry.
Nothing but the change under review judges the new values, so read the diff
row by row.

## Regenerating goldens

`tools/regenerate_goldens.py` re-records the checked-in captures and writes a
review report. Run it from a shell that sourced `bin/_env.sh`, against a
configured and built tree: `--build-dir` (default `RIGEXEC_BUILD_DIR`, then
`build/`) must hold `rigExecPose`, `testRigExecExecGoldens`,
`testRigExecGoldenSets` and `testRigExecRuntimeFixture`.

Recorded locally, `--only` selects a comma-separated subset (all three by
default):

- `rows`: every `testRigExecExecGoldens_*` with `RIGEXEC_RECORD_EXEC_ROWS=1`,
  into this configuration's set.
- `fixtures`: each `rigexec_add_fixture_checks` capture in `CMakeLists.txt`,
  through `rigExecPose --cpu-reference --golden-out`. Skipped off Linux
  x86-64 GCC 13 unless `--fixtures-anywhere` is given; `--fixtures-out <dir>` writes them under
  another directory instead of `tests/fixtures`.
- `program`: `minimal.rigexec`, through `testRigExecRuntimeFixture` with
  `RIGEXEC_UPDATE_FIXTURES=1`.

`--from-ci <run-id>` places what a GitHub Actions run of
`.github/workflows/usdrig.yml` recorded instead (`--repo OWNER/REPO` outside
a clone; it needs an authenticated `gh`). It downloads the `exec-rows-*` and
`fixture-goldens-*` artifacts, checks that each exec-row file is a
`rigexec-golden 3` file, writes it to the set its protocol line names
(replacing that set, and removing other compiler versions of the same
platform and architecture unless `--keep-stale` is given), and copies the
fixture goldens into `tests/fixtures`.

Either way the tool then runs `testRigExecGoldenSets --report` between the
sets as they were and as they are and writes the result, with
`git diff --stat -- tests/fixtures`, to `--report <path>` (default
`<build>/golden-review.txt`; `--no-report` skips it). Per set, rig and row
kind it lists the rows, the largest absolute and relative change (relative
to `max(1, L)` for lengths and to the value for scalars), the values above
the review threshold `2^-14` and above the foreign tolerance, and the branch
flips: a changed key, validity, exact token, row or group. Read every flip
and every value above the review threshold row by row before committing.

## Rendered-image baselines

`render/twistRibbon_1001.png` and `render/twistRibbon_1024.png` are 128x128
Storm color captures of `examples/05_TwistRibbonSpine.usda` (guides shown,
lighting off) at frames 1001 and 1024. `testRigExecImagingRender` renders the
stage headlessly through `UsdImagingGLEngine` on a hidden OpenGL context and
compares each frame with its baseline. A pixel differs when any channel moves
by more than 8; the test fails when more than 40 pixels differ and writes
`actual_<name>.png` to its working directory. It exits with ctest's skip code
where no context or Storm is available (a context is only created on macOS).

`render/reference.txt` records the GPU renderer, graphics API, OS release and
architecture of the capture. On any other configuration the test still renders
and checks that both frames are non-blank and differ from each other, but skips
the pixel comparison with a note and passes. After a deliberate rendering change, review the new
images and rewrite them:

```sh
source bin/_env.sh
RIGEXEC_RENDER_UPDATE_BASELINES=1 build/testRigExecImagingRender \
  examples tests/fixtures/render
```

## Baked programs

`minimal.rigexec` is the smallest valid program at the current format
version; `testRigExecRuntimeFixture` rebuilds it and compares bytes. After a
format bump, run that test with `RIGEXEC_UPDATE_FIXTURES=1` to rewrite it.
Open reads the current format only: an older file is refused and is baked
again from its stage.
