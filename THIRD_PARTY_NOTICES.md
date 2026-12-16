# Third-party notices and provenance

The root [MIT license](LICENSE) covers usdRig's original code, documentation
and project-owned assets. It does not replace licenses or grant rights in
material owned by others.

## Bundled code

`thirdparty/lzma` contains the public-domain LZMA SDK 26.04 by Igor Pavlov.
The [SDK notice](thirdparty/lzma/NOTICE.md) records the official source,
archive hash and local scalar-dispatch patch; its original
[license text](thirdparty/lzma/DOC/lzma-sdk.txt) accompanies installed binaries.
The runtime codec uses the single-threaded scalar implementation without USD.

OpenUSD is an external dependency with its own
[license](https://github.com/PixarAnimationStudios/OpenUSD/blob/v26.08/LICENSE.txt).
Generated schema resources contain inherited upstream schema documentation.
Python, Qt/PySide, and other dependencies retain their respective terms;
the root license does not relicense a dependency installation.

The OpenUSD Gf-derived math in `libs/rigExecMath/runtimeMath.h` retains
the [Tomorrow Open Source Technology License 1.0](thirdparty/openusd/LICENSE.txt)
and its Pixar notice.

`thirdparty/flatbuffers` holds unmodified C++ runtime headers of
[Google FlatBuffers](https://github.com/google/flatbuffers) 25.12.19 (tag
`v25.12.19`, commit `7e163021e59cca4f8e1e35a7c828b5c6b7915953`) under the
Apache License 2.0 ([license](thirdparty/flatbuffers/LICENSE)). The headers
the build generates into `rigExecBinary/generated` are `flatc` output from
RigExec schemas. FlatBuffers is not relicensed under MIT, and its license accompanies
source and binary distributions that contain it, including builds that
compile it in.

`ovrig/libs/ovrigGraph/thirdparty/noodles` is this project's fork of the
[noodles](https://github.com/facebookexperimental/noodles) node-graph core,
pinned at `ff5d473f10e8c37ceaf0da11ea7cb80805bc8314`: its layout, spatial
index and link geometry, without the OpenGL renderer. It keeps Meta's MIT
license, whose text is `LICENSE.txt` beside the sources, and is not
relicensed under the root MIT. The distribution [NOTICE](NOTICE) records
these component boundaries.

ovRig draws its text in [Poppins](https://github.com/itfoundry/Poppins)
Medium, Copyright 2020 The Poppins Project Authors, under the SIL Open Font
License 1.1. `ovrig/crates/ovrig-render/assets/fonts/poppins_medium_msdf.rgb`
is a distance-field atlas of its printable ASCII glyphs, cut down from the
atlas noodles distributes, and `ovrig/crates/ovrig-render/src/font_data.rs`
and `ovrig/crates/ovrig-types/src/font_advances.rs` are that atlas's glyph
boxes and advances. They keep the Open Font License, whose text is `OFL.txt`
beside the atlas, and are not relicensed under MIT.

ovRig's view cube labels its faces with outlines of
[Roboto](https://github.com/googlefonts/roboto) Bold, Copyright 2011
Google Inc., under the Apache License 2.0: the font usdview bundles and
draws the same labels in. `ovrig/crates/ovrig-viewport/src/view_cube/labels.rs`
holds the outlines of the six face names; they keep the Apache License,
whose text is `ROBOTO_LICENSE.txt` beside them, and are not relicensed under
MIT.

The Squarebit Eye shader, `examples/biped/shaders/sbe_eye.glslfx`, and
`examples/biped/shaders/sbe_eye.mdl`, a port of it to MDL, are
licensed under the
[Squarebit Eye End User License Agreement](https://www.squarebitstudios.com/squarebit-eye/eula),
as their headers state. They are not relicensed under MIT.

`libs/rigExecMath/rbfMethodKernel.h`, `libs/rigExecMath/mlpKernel.h` and
`libs/rigExecMath/conditionalTableKernel.h` port algorithms from Epic Games
[OpenRigLogic](https://github.com/EpicGames/OpenRigLogic): its radial-basis
solvers, its machine-learned behavior's dense layers and activations, and its
animated maps' conditional table, following RigLogic 13.5.0 at commit
`9ca65ac08b64a1ea5f0d79466e64706b3ac524ba`. `tests/fixtures/rigLogicReference.inc`
holds values OpenRigLogic's own solver and table produced at that commit. No
OpenRigLogic source file, DNA file or MetaHuman asset is included. The
RigLogic example stages in `docs/examples` are original project work; see
[RigLogic behaviours](docs/concepts/riglogic.md#provenance). OpenRigLogic is
distributed under the MIT License:

> MIT License
>
> Copyright (c) 2026 Epic Games, Inc.
>
> Permission is hereby granted, free of charge, to any person obtaining a copy
> of this software and associated documentation files (the "Software"), to deal
> in the Software without restriction, including without limitation the rights
> to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
> copies of the Software, and to permit persons to whom the Software is
> furnished to do so, subject to the following conditions:
>
> The above copyright notice and this permission notice shall be included in
> all copies or substantial portions of the Software.
>
> THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
> IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
> FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
> AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
> LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
> OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
> SOFTWARE.

## Assets and generated material

[tools/license_manifest.json](tools/license_manifest.json) is the
machine-readable provenance record for this distribution. It partitions every
tracked file into a license family, pins the upstream commits the derived files
came from, and maps how each legal text travels through the install prefix and
the tutorial archives. Non-text assets are inventoried there rather than
described file by file.

The icon atlas (`icons/`), the `asset_lib` component library, the example artwork, the documentation
assets and the test fixtures are recorded there as project-authored art under
the root MIT license, on the owner's statement that this art is unique to the
project (2026-11-14). The one asset in `examples/` that is not ours is the
Squarebit Eye shader above: it keeps its own EULA and nothing here relicenses
it.

Generated output — the `flatc` headers the build writes into
`rigExecBinary/generated`, the schema resources under `plugin/rigExecSchema/resources` and the node pages in
`docs/nodes` — is machine output. Its origin class is the fact the manifest
records; the grant comes from the generator and its inputs.

The install prefix ships that record at
`share/rigExec/tools/license_manifest.json` next to the canonical texts and the
copies of every third-party license it installs. [tools/check_licenses.py](tools/check_licenses.py)
re-derives the partition from the checkout and checks the mapping against the
install map and the shipped archives member by member; it runs in the test
suite as `testRigExecLicenseManifest`, and `testRigExecLegalPackaging` covers
the packaging helpers in docs/legal_members.py. Run it against the checkout, an
install prefix with `--install <prefix>`, or one archive with `--archive
<path>`; `--self-test` exercises its synthetic fixtures. Three link
targets in this file resolve only in a checkout or an install prefix: the two
prose references [docs/references.md](docs/references.md) and
[docs/concepts/riglogic.md](docs/concepts/riglogic.md), and the checker itself,
which is a tool rather than a legal text and is not packed into the tutorial
archive.

## Published methods

Dual-quaternion skinning and Delta Mush have public research references listed in
[Method references](docs/references.md). Those references identify techniques,
not a claim that RigExec invented them or an endorsement by their authors.
A citation alone does not establish rights to source code or assets.

`docs/references.md` and `docs/concepts/riglogic.md` are source-only prose
references: they cite and explain upstream work, they are not license texts, and
they are not installed or archived as legal material. Every other relative link
in this file names a legal text that travels with the distribution at the same
source-relative path, under `share/rigExec` in the install prefix and in the
tutorial archives.

