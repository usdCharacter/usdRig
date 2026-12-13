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

The backend renders offscreen; ovrtx 0.7 has no window or swapchain API. In
the app, ovRig's own presenter shows each frame without a trip through CPU
memory (see "Presenting to the window" below). Without a presenter, as in
headless runs, `--save` and `--present cpu`, the backend copies `LdrColor`
back to the CPU each frame and the shell composites the scene dim and the
overlay over it, the same way it does for the null renderer.

## Presenting to the window

`ovrig_presenter_create` (in `ovrig/render.h`) takes a native window and
attaches to the renderer. From then on `ovrig_render_frame` maps `LdrColor`
as a CUDA array (`OVRTX_MAP_DEVICE_TYPE_CUDA_ARRAY`) on the presenter's own
stream, and `ovrig_presenter_present` does the following:

1. Copies the array into an image the window API shares with CUDA:
   - D3D12: a committed texture in a shared heap.
   - Vulkan: a dedicated, exportable allocation.
   CUDA imports the image with `cuImportExternalMemory`.
2. Signals a timeline that CUDA imports with `cuImportExternalSemaphore`:
   - D3D12: a shared `ID3D12Fence`.
   - Vulkan: a timeline semaphore.
3. Has the queue wait on that timeline, then draws one triangle whose shader
   computes `layer.rgb + (1 - layer.a) * base`, where `base` is the scene
   darkened by the dim.
4. Unmaps the colour, ordered after the copy on the presenter's stream.

The overlay and the timeline strip are the only things still rasterised on
the CPU. The app draws them once over black and once over white, which gives
a premultiplied RGBA layer, and uploads it only when it changes.

The CUDA driver is opened at run time (`nvcuda.dll`, `libcuda.so.1`) and so is
the Vulkan loader, so neither needs a toolkit to build. D3D12 is the default
on Windows. The Vulkan presenter is behind `-DOVRIG_WITH_VULKAN_PRESENTER=ON`
and needs the Vulkan headers and `glslc`. It is off by default until it has
run on a Linux GPU; on Linux it speaks Xlib, XCB and Wayland surfaces with
opaque file-descriptor handles.

The app picks the path with `--present gpu|d3d12|vulkan|cpu`. `gpu`, the
default, means D3D12 on Windows and Vulkan elsewhere, and falls back to the
CPU with a note when the renderer has no presenter. `--no-vsync` presents
without waiting for vertical blank.

`--window-frames N` times N frames after a 30-frame warm-up, then exits. It
prints the time for the whole frame and splits it into render and present.
`--check-present` keeps the CPU copy as well. After the warm-up it presents
one frame with a read-back and compares it with `App::present`'s CPU
composite of the same frame. It fails if any channel differs by more than 2
(the CPU blends in 8-bit steps, the shader in float).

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

On Windows the test also opens a window and runs the presenter on it: first
D3D12, then Vulkan when `OVRIG_WITH_VULKAN_PRESENTER` is on (it reports a
skip otherwise). Each run checks the following:

- a present with a read-back matches the CPU composite of the same frame
  within one 8-bit step;
- the swap chain follows a resize;
- `read_color` answers `OVRIG_UNAVAILABLE` once a presenter is made without
  the CPU copy.

It prints frame times with the presenter and with the CPU copy, and saves
each presented frame as `ovrigSmokePresented<API>.ppm`.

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
The window presents on the GPU; `--present cpu` uses the CPU copy and
softbuffer instead (see "Presenting to the window").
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
- On the same machine both presenters pass the smoke test and the app's
  `--check-present` on the arm example at 1600x900, with a largest channel
  difference of 1. The Vulkan presenter ran there on Win32 handles.
- Frame times for the arm example: 1600x900, a release build, no vsync, 300
  frames after the warm-up:

  | Path | Per frame | Render (`App::frame`) | Present |
  |---|---|---|---|
  | D3D12 presenter | 4.98 ms | 2.54 ms | 2.44 ms |
  | Vulkan presenter | 5.20 ms | 2.92 ms | 2.29 ms |
  | CPU copy and softbuffer | 12.33 ms | 6.95 ms | 5.38 ms |

  The CPU path's render time includes the copy of `LdrColor` to the CPU. The
  GPU present time includes rebuilding the overlay layer on the CPU, which
  happens whenever the overlay or the timeline changes.
- The Vulkan presenter has not run on Linux, and no presenter has run on a
  multi-GPU machine. Both pick the adapter that is CUDA device 0, by LUID
  (D3D12) or UUID (Vulkan).

## Known risk

ovrtx and ovstage carry their own OpenUSD build, and ovRig's scene library
links ours (26.08). Two OpenUSD builds in one process can clash on shared
symbols and plugin registration. ovRig keeps them apart by talking to ovstage
only through its C API and by giving it the root layer's path, not our stage.
That has held on Windows for the arm example; a larger rig, Linux, and a long
session have not been tried.
