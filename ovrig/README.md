# ovRig

ovRig is usdRig's standalone animation and rigging app. It renders with NVIDIA
ovrtx on Windows and Linux and with its own Metal backend on macOS, evaluates
rigs with RigExec, and keeps every tool inside the viewport and the timeline:
marking menus, HUDs and full-viewport editor overlays, with pen and touch as
first-class input.

The base holds the architecture, the folders, the C ABIs and Rust traits
with null implementations and the boundary checks. The app opens a window on
the viewport and timeline, drawn on the CPU until the ovrtx backend lands.
ovrtx end to end and the tools themselves land in the milestones listed in
the architecture document.

- [Architecture](docs/architecture.md): the libraries, their boundaries, the
  render decision (no Hydra), workspaces, input, build and milestones.
- [Parity map](docs/parity.md): every retired usdview tool and where it lives
  in ovRig.
- [Rigging with the menu](docs/rigging-tutorial.md): a first walk-through for
  a rigger, from opening a file to a saved rig change, by the marking menu,
  its panels and the viewport alone.

## Try it

```
cargo test --manifest-path ovrig/Cargo.toml
cargo run --manifest-path ovrig/Cargo.toml -p ovrig-app -- --workspace animate
cargo run --manifest-path ovrig/Cargo.toml -p ovrig-app -- --workspace rig.graph --frames 24
python3 ovrig/tools/check_layers.py
```

The architecture document's Building section shows the native build.
