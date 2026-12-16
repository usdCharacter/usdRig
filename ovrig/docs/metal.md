# Building ovRig with the Metal backend

ovRig renders on macOS with its own Metal backend, behind the
`ovrig/render.h` contract: the renderer loads the stage itself from the root
layer, takes poses as pose packets, answers picks a frame later, draws
selection outlines and maps points for GPU writers. The app above
`ovrigRender` does not know which backend it has.

## What it needs

- macOS 26 or later with a Metal GPU that traces rays (Apple silicon):
  both modes are path traced, and the interactive one is denoised by
  MetalFX's temporal denoiser. On a GPU without ray tracing the interactive
  mode falls back to a rasteriser with a shadow-mapped key light, and
  `ovrig_render_set_mode` refuses the path-traced mode with
  `OVRIG_UNAVAILABLE`.
- OpenUSD, the build the rest of the tree uses (`RIGEXEC_WITH_USD`). The
  backend reads the stage with it. Without OpenUSD the library builds a
  stub, and `ovrig_render_create` with `OVRIG_RENDER_METAL` answers
  `OVRIG_UNAVAILABLE` and says why.

No SDK is downloaded and nothing is vendored: Metal, MetalFX, QuartzCore,
AppKit, ImageIO and CoreGraphics ship with macOS. The shaders are Metal Shading
Language source compiled when the renderer starts, so the build needs no
Metal toolchain step.

## Building and running

The ordinary build has it on a Mac:

```sh
bin/build_rigexec.sh --no-test
. bin/_env.sh
export OVRIG_NATIVE_LIB_DIR=$PWD/build/ovrig/lib
export DYLD_LIBRARY_PATH=$OVRIG_NATIVE_LIB_DIR:$DYLD_LIBRARY_PATH
cargo run --release --manifest-path ovrig/Cargo.toml -p ovrig-app \
    --features native-scene -- --layer examples/ArmShotAnim.usda --workspace animate
```

`--backend metal` is the default on macOS. The window presents on the GPU
through the Metal presenter (`--present gpu` or `--present metal`);
`--present cpu` copies each frame back and presents through softbuffer
instead. Environment variables tune the look:

| Variable | Default | Effect |
|---|---|---|
| `OVRIG_METAL_EXPOSURE` | 1 | scales the exposure |
| `OVRIG_METAL_DEFAULT_ROUGHNESS` | 0.45 | the default material's base roughness |
| `OVRIG_METAL_DEFAULT_COAT` | 0.25,0.05 | the default material's clear coat, weight and roughness |
| `OVRIG_METAL_SUBDIV_LEVEL` | 0 | refines subdivision meshes uniformly to this level |

## How it works

| ovRig call | Metal backend |
|---|---|
| `ovrig_render_create` | opens the root layer with OpenUSD (layers already open in the process are shared, so it sees the scene library's unsaved edits) and reads every drawable prim into a scene store (`backends/metal/sceneData.cpp`): meshes, and Cube, Sphere, Cylinder, Cone, Capsule and Plane tessellated, as triangles grouped by material (a `GeomSubset` bound to a material of its own is a group); BasisCurves as tubes; Points as spheres; a PointInstancer's prototypes at its instances; `displayColor`, `displayOpacity`, `normals` and texture coordinates with their interpolation; `doubleSided`, orientation and `primvars:doNotCastShadows`; UsdPreviewSurface materials with a `UsdUVTexture` behind any of their inputs; UsdLux distant, dome (with its lat-long texture), sphere, rect, disk and cylinder lights, shaping and mesh lights; and every prim's local transform. Guide and proxy purposes and invisible prims are not drawn. Each drawable's points, triangles and corner attributes go to shared `MTLBuffer`s. A stage with no lights gets a default dome (300) and distant light (1000) |
| `ovrig_render_publish_pose` | a world matrix replaces a prim's transform, and what is under it follows through the hierarchy; points are written into the mesh's buffer. A mesh with authored normals keeps them under a pose, since a pose writes `points` alone; one without has smooth normals made from its points again. Rig shader primvars are kept, but the preview surface reads none (see below) |
| `ovrig_render_set_ghosts` / `set_heat` | the layer is read into a store of its own at `/OvRig/Ghosts` or `/OvRig/Heat`, posed by `write_points`, `write_xforms` and `write_colors` |
| `ovrig_render_notify_edits` | the edited prims are read again (a material's edit reads every material); a structural edit, an edit to a PointInstancer or its prototypes, or one that names a prim the store lacks, reads the whole stage again, keeping the poses written so far |
| `ovrig_render_frame` | both modes path trace on Metal's ray-tracing acceleration structures, one a drawable built once and refit when its points move, with every light's shadows, the dome's light gathered at each bounce, bounced light, reflections and see-through surfaces. Interactive: one path a pixel a frame, jittered, denoised by MetalFX's temporal denoiser with the first hit's depth, motion (from last frame's matrices and points), normal, albedos and roughness; a geom whose colours or material changed in place is marked reactive for a few frames so no stale history shows. Path traced: samples accumulate until something the frame shows changes. Both are exposed and tone mapped with ACES into the 8-bit RGBA frame read_color and the presenter show |
| `ovrig_render_enqueue_pick` / `fetch_pick` | an id and normal target drawn in the next frame; a tap-sized rectangle answers the prim nearest its middle, a larger one every prim seen in it, nearest first, each with its world position (from depth) and normal. An instance picks as its PointInstancer |
| `ovrig_render_set_selection` / `set_selection_style` | groups 1 to 255; a prim's group is its own or its nearest selected ancestor's. The outline is drawn outside each group's silhouette, from the id target, in the tone-mapping pass; until a style is set a group has a two-pixel outline of sRGB (214, 141, 38) and no fill |
| `ovrig_render_map_points` / `unmap_points` | CPU memory, or `OVRIG_MEMORY_METAL`: a shared `MTLBuffer` whose contents the caller writes. There is no CUDA on macOS, so `OVRIG_MEMORY_CUDA` answers `OVRIG_UNAVAILABLE` |
| `ovrig_presenter_create` (`OVRIG_PRESENT_METAL`, `OVRIG_WINDOW_APPKIT`) | a `CAMetalLayer` on the window's `NSView`. The backend renders on the presenter's own command queue, so a present is ordered after the frame it shows with no fence, and the frame never leaves the GPU. One pass draws the window: `layer.rgb + (1 - layer.a) * base`, with the scene under the glass map (`ovrig_presenter_set_glass`) read through its lens, as the D3D12 and Vulkan presenters do |

## The look

- **Exposure and tone curve.** Scene radiance is multiplied by 1/1141 and
  put through the ACES curve: the default dome (300) seen directly shows as
  sRGB grey 168, and a wall lit by it alone as 119. A physical camera at
  ISO 100, 1/50 s and f/5 gives nearly the same, 1/1250.
- **Lights.** A surface square to a distant light receives pi times its
  intensity. Sphere, disk and rect lights are physically normalised; a
  cylinder light lights with its outline (two radii by its length) rather
  than its surface. `colorTemperature` (with `enableColorTemperature`)
  tints a light by OpenUSD's blackbody colour; `diffuse` and `specular`
  scale its share of each lobe; ShapingAPI's cone, softness, focus and
  focus tint shape local lights. ShadowAPI is not read.
- **Light shapes** show to the camera at 1/27 of their radiance, and only in
  front of a surface: not against the sky, nor outside a shaped light's
  cone.
- **Emission.** An `emissiveColor` of 1 emits the radiance the camera
  exposes to 1 (1141). A gprim with MeshLightAPI emits its light's
  intensity * 2^exposure * colour as radiance (per unit area when it
  normalizes) and lights others where bounced light finds it.
- **Bounces.** The interactive mode follows 3 bounces and 24 more specular
  and transmissive ones; the path-traced mode 4 and 2, its samples spread
  by a one-pixel triangle filter. The firefly clamp (64 times white once
  exposed) holds bounced light only.
- **Geometry.** Implicit gprims are tessellated as Hydra does it, ten
  segments around (GeomUtil). A subdivision mesh is drawn as its cage with
  smooth normals, unrefined; a mesh that does not subdivide and has no
  normals is drawn flat. Authored normals stay when a pose moves the points.
  `Points` are spheres as wide as their widths; a `PointInstancer` draws its
  prototypes once a visible instance (`invisibleIds` and `inactiveIds` hide
  one).
- **Materials.** Every UsdPreviewSurface input a UsdUVTexture can drive is
  textured (diffuse, emissive and specular colours, roughness, metallic,
  opacity, clearcoat and its roughness, and a tangent-space normal map),
  through `UsdTransform2d` and the four wrap modes; `sourceColorSpace` auto
  decodes an 8-bit image as sRGB on every input. Diffuse light passes the
  specular lobe's Fresnel at the light's angle; clearcoat is a second GGX
  lobe of ior 1.5 over the rest. Glass (`opacity` below 1 with an `ior`)
  refracts and reflects by Fresnel.
- **The default material**, for a prim with no material of its own: a base
  roughness of 0.45 under a clear coat of 0.25 with a roughness of 0.05,
  for a small sharp highlight of the sun and faint reflections.

## What is checked, and what is not

- `smokeOvrigRenderMetal` (`libs/tests/smokeOvrigRenderMetal.mm`) drives the
  backend through the C header only and runs under ctest on a Mac: frames
  complete; `read_color` is the right size and not blank with the cube red
  at its centre; picks at the centre and a corner hit the cube and the wall;
  CPU and Metal point mappings move a mesh and a CUDA mapping is refused; a
  pose on a parent moves its child; ghosts and the heat mesh draw beside the
  stage; selection outlines, a resize and path tracing work; reading the
  stage again keeps the prims; and the presenter's image matches the CPU
  composite of the same frame within one 8-bit step and follows a resize.
  CI's runners are Linux, so it does not run there.
- On an M4 Max (macOS 27.3): the app plays `examples/ArmShotAnim.usda`,
  `examples/biped/Biped_walk_anim.usda` and
  `docs/examples/tutorial_rolling_ball.usda` through RigExec into the Metal
  backend, headless and in a window. At 1600x900, a release build, no
  vsync, 300 frames after the warm-up, in the real-time path-traced mode:
  the biped 17.95 ms a frame (17.48 ms `App::frame`, 0.46 ms present), the
  rolling ball 6.77 ms.
- `--check-present` on the arm example at 1600x900 holds the presented
  window to the CPU composite of the same frame: a largest channel
  difference of 2, within the check's tolerance.

## Not drawn yet

- Materials other than UsdPreviewSurface (a glslfx or MDL material, the
  biped's Squarebit Eye among them) draw with their `diffuseColor` input if
  they have one, else the default material; the rig primvars that drive the
  eye are kept but nothing reads them.
- NURBS, volumes and volume lights, light linking, light filters, IES
  profiles, `displacement` and subdivision refinement by default (a
  subdivision mesh draws as its cage with smooth normals). A
  UsdPreviewSurface's textures share the one primvar the first of them reads.
- In the interactive mode, MetalFX's denoiser softens hard sun shadows.
- ovrigDeform's Warp previews, which need CUDA.
