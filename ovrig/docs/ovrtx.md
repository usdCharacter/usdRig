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

## What is checked, and what is not

- The backend compiles with GCC and Clang against the ovrtx 0.7.0 and
  ovstage 0.4.0 headers, and `ovrigRender` links against both static
  libraries with no undefined symbols.
- On a machine without a GPU, creation fails cleanly at ovrtx's loader with a
  readable error.
- CI builds without the SDK (`OVRIG_WITH_OVRTX` is off), so none of the above
  runs there.
- Rendering, picking and selection outlines have not yet run on a GPU. Expect
  fixes the first time they do.

## Known risk

ovrtx and ovstage carry their own OpenUSD build, and ovRig's scene library
links ours (26.08). Two OpenUSD builds in one process can clash on shared
symbols and plugin registration. ovRig keeps them apart by talking to ovstage
only through its C API and by giving it the root layer's path, not our stage.
Whether that is enough is only known once both run together on a GPU machine.
