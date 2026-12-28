# Release bundles and C++ SDKs

Every `v<major>.<minor>.0` tag (and the rolling `nightly` prerelease from
`main`) builds four precompiled archives for Windows (x64), macOS (Apple
Silicon), and Linux (Ubuntu x86-64) and attaches them to a GitHub Release
alongside a combined `SHA256SUMS.txt` (`.zip` on Windows, `.tar.gz`
elsewhere):

| Archive | Contents | Target audience |
|---|---|---|
| `usdRig-<ver>-<platform>` | Self-contained `usdview` GUI (`usdRigView`), OpenUSD 26.08, CPython 3.11, PySide6/Qt, TouchPose, Shape Editor, UsdNoodles, `rigexec`, CLI tools | Interactive viewing and rigging |
| `usdRig-headless-<ver>-<platform>` | Self-contained headless CLI/Python bundle (`usdRig`), OpenUSD 26.08, CPython 3.11, `numpy`, `rigexec`, CLI tools — **no Qt/PySide6/`usdview`** | AI agents, CI pipelines, headless Python automation |
| `usdRig-runtime-sdk-<ver>-<platform>` | USD-free C++17 runtime SDK (`RIGEXEC_WITH_USD=OFF`): libs, headers, CMake config, relocated source/include manifests, legal texts | Game engines (Godot, Unreal, Unity), Maya playback, embedded C++ |
| `usdRig-sdk-<ver>-<platform>` | Full C++ developer SDK (`RIGEXEC_WITH_USD=ON`): headers, shared/import libs, CMake config, `rigExecOpPlugin.cmake`, USD plugins, Python bindings, CLI tools | C++ apps, DCC plugins (`usdRig_blender`, `usdRig_maya`), external op plugins |

- Workflow: `.github/workflows/release.yml`
- Launcher: `packaging/launcher/usdRigView.cpp` (installed as `usdRigView` in GUI bundles and `usdRig` in headless bundles)
- Bundle assembly: `packaging/assemble_bundle.py` (`--mode gui|headless`, stdlib only)
- SDK assembly: `packaging/assemble_sdk.py` (`--kind runtime|sdk`, stdlib only)
- Tests: `packaging/test_assemble_bundle.py` (ctest: `testRigExecBundlePackaging`, needs `-DRIGEXEC_BUILD_VIEWER_LAUNCHER=ON`), `packaging/test_assemble_sdk.py` (ctest: `testRigExecSdkPackaging`), and `packaging/test_sign_macos.py` (ctest: `testRigExecMacSigning`)

## Bundle layout and launcher modes

GUI bundles ship `usdRigView[.exe]` beside an `app/` tree on Windows/Linux,
or `usdRigView.app` with `Contents/MacOS/usdRigView` and
`Contents/Resources/app` on macOS (so the GUI app signs and notarizes as one
unit). Headless bundles ship `usdRig[.exe]` beside an `app/` tree on all
platforms (including macOS). Inside `app/`:

| Entry | Contents |
|---|---|
| `usd/` | OpenUSD install (`bin/usdview` omitted in headless bundles) |
| `python/` | CPython home OpenUSD was compiled against (`PySide6`/Qt/`PyOpenGL`/build tools stripped in headless bundles) |
| `rig/` | RigExec `cmake --install` prefix, plus CLI tools in `rig/bin` |
| `plugins/` | `touchPose`, `shapeEditor` usdview plug-ins (GUI bundles only) |
| `examples/` | `rigexec_flat.usda`, `ArmShotAnim.usda`, and its referenced `ArmRig.usda` |
| `icons/` | node icons referenced by the example rig (GUI bundles only) |

The launcher derives all of these paths from its own location, sets
`PYTHONPATH`, `PXR_PLUGINPATH_NAME`, `PATH`, `PYTHONHOME`, and the
platform loader path, then runs the target command. The computed values
replace the caller's environment rather than appending to it (only `PATH`
keeps the caller's tail, for child tools), so another USD or Python install
on the user's machine cannot leak its modules, plug-ins, or DLLs into the
bundle. On Windows the launcher also sets `PXR_USD_WINDOWS_DLL_PATH` to the
bundle's library directories (including `app/rig/bin`, where the node
editor's `noodles.dll` is installed), and the assembler copies the MSVC
runtime (`msvcp140*.dll`, `vcruntime140*.dll`, from the bundled Python's
PySide6 packages) into `app/usd/lib` and `app/rig/lib`, so the bundle does
not depend on the host's Visual C++ runtime version.

Supported launcher modes (both `usdRigView` and `usdRig`):

- `--usdRig-check` — verifies the bundle without launching it.
- `--usdRig-print-env` — prints the computed isolated environment.
- `--usdRig-python [args...]` — runs the bundled Python interpreter directly
  with `pxr`, `rigexec`, and `numpy` ready to import.
- `--usdRig-tool <name> [args...]` — runs a CLI tool from `app/rig/bin`
  (`rigExecBake`, `rigExecPose`, `rigExecReplayInputs`) or `app/usd/bin`
  (`usdcat`, `usdtree`, ...).
- Default (no `--usdRig-*` flag): `usdRigView` launches `usdview`; headless
  `usdRig` runs `python -m rigexec <args...>` (or prints usage with no args).

The installed `rigExecUsdview` directory is also on `PYTHONPATH` in GUI
bundles, so TouchPose and Shape Editor can import the shared editor modules,
and on `PXR_PLUGINPATH_NAME`, so usdview loads its plug-in container (the
RigExec menu, viewport tools and pickers).

On macOS, assembly rewrites every Mach-O install name that points at a
build-machine location (a copied CPython framework prefix records
`/Library/Frameworks/Python.framework/...` in the interpreter, libpython,
and every pxr module built against it) to a bundle-relative
`@loader_path` name, and fails if a non-system absolute dependency
remains — such a bundle aborts in dyld on any machine without the build
machine's Python, yet passes a file-existence check on the build machine
itself. `--usdRig-check` parses the same load commands, so a broken
bundle is named before launch instead of dying silently. The only
exceptions are Qt's ODBC/PostgreSQL/Mimer SQL-driver plug-ins, which
usdview never loads. A setup-python `pythonLocation` on macOS is a
symlink shim into a python.org framework install, so assembly bundles
the resolved framework prefix (`Python.framework/Versions/<x.y>`)
instead of the shim tree; copying the shim alone loses
`Resources/Python.app`, which the framework interpreter stub spawns at
run time, and assembly fails if that spawn target is not bundled.
`--trim-dev` removes both `include` and the framework
`Headers` alias; retaining the alias after removing its target breaks
macOS signature verification.

## Cutting a release and nightly prereleases

**Stable minor release (`vX.Y.0`):**

1. Bump `project(rigExec VERSION ...)` in `CMakeLists.txt` to match.
   The workflow's gate job refuses a `vX.Y.0` tag that disagrees.
2. Tag and push: `git tag v0.3.0 && git push origin v0.3.0`.
3. The release appears when all three platform jobs finish. Patch tags
   (`v0.3.1`) do not trigger bundles.

**Rolling `nightly` prerelease:**

- Runs on a daily schedule (05:00 UTC) from `main` whenever new commits have
  landed since the current `nightly` tag, updating the `nightly` tag and
  prerelease (`make_latest: false`, so `releases/latest` remains on the
  latest stable `vX.Y.0` release).
- `workflow_dispatch` builds any `vX.Y.0` version or `nightly` without
  publishing unless `publish` is set to `true`.

## Signing

Signing happens on the platform runner, after assembly, before
archiving. On macOS every published stable release (tag push, or a dispatch
with `publish` set for a `vX.Y.0` version) must sign and notarize: the
workflow sets `RIGEXEC_REQUIRE_NOTARIZATION=1`, so missing credentials fail
the job instead of shipping an unsigned bundle. Nightly and unpublished test
dispatches still sign and notarize whenever credentials are configured.

| Platform | Mechanism | Secrets |
|---|---|---|
| Windows | Authenticode (`packaging/sign-windows.ps1`) on every `.exe`/`.dll`/`.pyd` across all four packages, then listed in signed checksums | `WINDOWS_SIGNING_CERT_BASE64`, `WINDOWS_SIGNING_CERT_PASSWORD`, optional `WINDOWS_SIGNING_THUMBPRINT` |
| macOS | `codesign` (hardened runtime) on every Mach-O, then notarization + stapling for `usdRigView.app` (`packaging/sign-macos.sh`) and notarization for headless `usdRig` (`packaging/sign-macos.sh --dir`) | `MACOS_SIGNING_IDENTITY`, `MACOS_CERTIFICATE_BASE64`, `MACOS_CERTIFICATE_PASSWORD`, `AC_API_KEY_ID`, `AC_API_ISSUER_ID`, `AC_API_KEY_BASE64` |
| Linux | No per-`.so` OS signing exists; the publish job GPG-detach-signs `SHA256SUMS.txt` when a key is configured | `LINUX_GPG_PRIVATE_KEY`, `LINUX_GPG_PASSPHRASE` |

Signing orders canonical paths from nested code outward so signing
`Python.app` cannot invalidate the containing framework's resource seal.
The launcher disables Python bytecode writes to preserve that seal during
use. CI verifies the Python library directly as well as the outer app,
including after archive extraction and startup.

A rejected notarization prints Apple's detailed report and stops before
stapling or publishing. To retrieve an older report with the repository's
existing signing credentials, dispatch `notarization-log.yml` with its
`submission_id` input.

## Building bundles and SDKs by hand

Given an OpenUSD install built with usdview + Python, a RigExec build,
and that build's Python home:

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DUSD_INSTALL_DIR=$USD -DCMAKE_PREFIX_PATH=$USD \
  -DRIGEXEC_BUILD_VIEWER_LAUNCHER=ON
cmake --build build --target usdRigView rigExecPose rigExecBakeTool rigExecReplayInputs
cmake --install build --prefix rig-install

# GUI bundle
python3 packaging/assemble_bundle.py --mode gui \
  --usd-install $USD --rig-install rig-install \
  --python-home /path/to/python-home \
  --launcher build/usdRigView --output dist/usdRig-0.3.0-linux-x64 \
  --version v0.3.0 --platform linux --platform-slug linux-x64 \
  --source-root . --rig-build-dir build --trim-dev \
  --archive dist/usdRig-0.3.0-linux-x64.tar.gz
dist/usdRig-0.3.0-linux-x64/usdRigView --usdRig-check

# Headless Python + CLI bundle (no Qt/PySide6/usdview)
python3 packaging/assemble_bundle.py --mode headless \
  --usd-install $USD --rig-install rig-install \
  --python-home /path/to/python-home \
  --launcher build/usdRigView --output dist/usdRig-headless-0.3.0-linux-x64 \
  --version v0.3.0 --platform linux --platform-slug linux-x64 \
  --source-root . --rig-build-dir build --trim-dev \
  --archive dist/usdRig-headless-0.3.0-linux-x64.tar.gz
dist/usdRig-headless-0.3.0-linux-x64/usdRig --usdRig-check

# Full C++ Dev SDK (RIGEXEC_WITH_USD=ON)
python3 packaging/assemble_sdk.py --kind sdk \
  --install-dir rig-install --output dist/usdRig-sdk-0.3.0-linux-x64 \
  --version v0.3.0 --platform linux --platform-slug linux-x64 \
  --source-root . --rig-build-dir build \
  --openusd-version 26.08 --python-version 3.11 \
  --archive dist/usdRig-sdk-0.3.0-linux-x64.tar.gz

# USD-free Runtime SDK (RIGEXEC_WITH_USD=OFF, needs no OpenUSD)
cmake -S . -B build-runtime -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DRIGEXEC_WITH_USD=OFF -DRIGEXEC_BUILD_TESTS=OFF
cmake --build build-runtime
cmake --install build-runtime --prefix rig-runtime-install
python3 packaging/assemble_sdk.py --kind runtime \
  --install-dir rig-runtime-install \
  --output dist/usdRig-runtime-sdk-0.3.0-linux-x64 \
  --version v0.3.0 --platform linux --platform-slug linux-x64 \
  --source-root . \
  --archive dist/usdRig-runtime-sdk-0.3.0-linux-x64.tar.gz
```

`--trim-dev` drops headers, import/static libraries, and CMake package
files from the runnable bundles (GitHub caps each release asset at 2 GiB);
use `assemble_sdk.py` when packaging headers and CMake targets for C++
consumers.
