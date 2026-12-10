# Building ovRig with ovrtx

ovRig renders on Windows and Linux with NVIDIA's ovrtx. The SDK is optional at
build time and is never part of this repository: it ships under NVIDIA's own
software license, which each developer accepts when they download it. Without
it, `ovrigRender` builds with the null backend only and `ovrig_render_create`
with `OVRIG_RENDER_OVRTX` answers `OVRIG_UNAVAILABLE`.

## What to download

ovrtx pins the ovstage release it was built with, and its CMake package refuses
any other. The backend was written against:

| Package | Version | CMake target |
|---|---|---|
| ovrtx | 0.7.0 | `ovrtx::ovrtx_static` |
| ovstage | 0.4.0 | `ovstage::ovstage_static` |

Unpack each archive whole into its own folder. The packages' CMake configs
check for `bin/` as well as `include/` and `lib/`, because the static
libraries load the runtime plugins from `bin/` when the process starts.

## Configure

```sh
cmake -S . -B build -DOVRIG_WITH_OVRTX=ON \
    -DOVRTX_ROOT=/path/to/ovrtx -DOVSTAGE_ROOT=/path/to/ovstage
```

The build bakes each package's `bin/` path into `ovrigRender`. For an install
that moves, set `OVRIG_OVRTX_BIN` and `OVRIG_OVSTAGE_BIN` to the new `bin/`
folders before starting ovRig.

## Running

ovrtx needs an RTX-capable GPU and NVIDIA's driver, including its EGL library
on Linux. When the runtime cannot start, `ovrig_render_create` answers
`OVRIG_UNAVAILABLE` with ovrtx's own reason in `ovrig_render_last_error`, and
the app falls back to the null renderer and shows that reason in the status
HUD.

The backend renders offscreen. Each frame it copies the `LdrColor` output back
to the CPU, and the shell composites the scene dim and the overlay over it, the
same way it does for the null renderer. Presenting straight to the window's
swapchain comes later.

## GPU smoke test

`smokeOvrigRenderOvrtx` checks the backend on a real GPU through the render
library's C header only. It writes a small stage (a red cube, a grey wall, a
distant light and a dome light), renders it, and checks that frames complete,
that `read_color` returns a non-blank frame of the right size with the cube
red at its centre, that picks at the centre and a corner hit the cube and the
wall, and that selection outlines, a resize and path tracing do not fail. It
saves the frames as PPM images. It is built only with `OVRIG_WITH_OVRTX`, and
it needs no OpenUSD build of ours, so it is quick to build:

```bat
cmake -S . -B build-ovrtx -G Ninja -DCMAKE_BUILD_TYPE=Release ^
    -DRIGEXEC_WITH_USD=OFF -DOVRIG_WITH_OVRTX=ON ^
    -DOVRTX_ROOT=C:\path\to\ovrtx -DOVSTAGE_ROOT=C:\path\to\ovstage
cmake --build build-ovrtx --target smokeOvrigRenderOvrtx
build-ovrtx\ovrig\lib\smokeOvrigRenderOvrtx.exe build-ovrtx
```

On Windows, run these from a Visual Studio developer prompt. The test prints
one line per check and ends with `PASSED` or `FAILED`. It also moves a mesh
by mapping its points on the CPU, and round-trips them through a CUDA
mapping, and saves that frame too.

On a machine with more than one MSVC toolset on `PATH` (Build Tools 2019 next
to Visual Studio 2022, say), CMake can pick the older compiler while the
prompt's headers are the newer ones, and every file fails with `STL1001`.
Name the prompt's compiler when configuring:
`-DCMAKE_C_COMPILER="%VCToolsInstallDir%bin\Hostx64\x64\cl.exe"` and the
same for `CMAKE_CXX_COMPILER`.

ovrtx warns `CUDA headers not found` when `CUDA_PATH` names a toolkit that is
not installed; it then uses the headers it ships. Point `CUDA_PATH` at an
installed toolkit to quiet it. The first start compiles ovrtx's shaders and
takes about two minutes; later starts take a few seconds.

## Running the app

With `RIGEXEC_WITH_USD` on as well, the app renders a stage end to end:

```bat
cmake --build build --target ovrigScene ovrigRender ovrigGraph ovrigDeform
set OVRIG_NATIVE_LIB_DIR=%CD%\build\ovrig\lib
set PATH=%OVRIG_NATIVE_LIB_DIR%;%PATH%
cargo run --manifest-path ovrig\Cargo.toml -p ovrig-app --features native-scene -- ^
    --layer examples\ArmShotAnim.usda --workspace animate
```

Call `bin\_env.bat` first so OpenUSD and the RigExec plugins are found.
`--frames N --save frame.ppm` plays N frames headless and saves the window.
A stage with no lights of its own gets a default dome and distant light, and
the camera frames the posed rig once its first pose is in.

## What is checked, and what is not

- The backend compiles with GCC and Clang against the ovrtx 0.7.0 and
  ovstage 0.4.0 headers, and `ovrigRender` links against both static
  libraries with no undefined symbols.
- On a machine without a GPU, creation fails cleanly at ovrtx's loader with a
  readable error, in the library and in the smoke test.
- CI builds without the SDK (`OVRIG_WITH_OVRTX` is off), so none of the above
  runs there.
- On an RTX 4090 (Windows 11, driver 621.14) the smoke test passes:
  rendering, picking, selection outlines, resize, path tracing, and CPU and
  CUDA point mappings. The CUDA step copies moved points into the device
  buffer through the CUDA driver and checks the mesh follows them.
- On the same machine the app plays `examples/ArmShotAnim.usda` through
  RigExec into ovrtx, with our OpenUSD 26.08 and ovrtx's own in one process,
  and the rig's deformation shows frame to frame.

## Known risk

ovrtx and ovstage carry their own OpenUSD build, and ovRig's scene library
links ours (26.08). Two OpenUSD builds in one process can clash on shared
symbols and plugin registration. ovRig keeps them apart by talking to ovstage
only through its C API and by giving it the root layer's path, not our stage.
That has held on Windows for the arm example; a larger rig, Linux, and a long
session have not been tried.
