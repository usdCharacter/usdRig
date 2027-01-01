# RigExec examples

Each stage listed here holds one `RigExecRoot`, and most animate over frames
1001-1048. View any of them live with:

```
bin\launch_usdview.bat examples\<file>.usda
bin/usdview.sh examples/<file>.usda
```

The rigExecUsdview plugin activates automatically for stages carrying a
`RigExecRoot` prim and republishes evaluated results on every timeline
change.

Joints and aggregate solvers draw as **guide geometry**: each joint draws a
sphere at its posed origin and a cone to every nested child joint, while
solvers draw from their aggregate frame aim axes. Enable *Display → Display
Purposes → Guide* in usdview to see them. Joints style via `guide:radius` /
`guide:displayColor` / `guide:displayOpacity`; solvers draw one guide per
aggregate frame element with their own radius, color, and opacity.

## Articulated 2D character

[Shion](2d/bust_dd_b/README.md) is the latest stomach-up anime example:
limited head/body turns, subtle speech and expressions, separate teeth and
tongue, articulated sleeves, hands and fingers, a character picker and
whole-character TouchPose. Open `2d/bust_dd_b/bust_dd_b_anim.usda` for the
performance or `2d/bust_dd_b/bust_dd_b_rig.usda` for the neutral rig.

## The original arm

- **ArmRig.usda** — the arm asset: FK + IK + blend, twist
  distribution, ribbon, layered weighted-matrix skinning, blend shape,
  volume correction, guide emission, and a `rigComplexity` variant set
  (`film` / `animation` / `preview`; preview disables the volume-correct,
  ribbon-wrap, and guide-emission movers).
- **ArmShotAnim.usda** — the shot: references the arm asset,
  selects the `animation` variant, and layers IK animation, an IK/FK
  switch spline, and a driven-weight spline on top.

## Numbered series (one focus area per file)

- **01_FkChainTail.usda** — `RigExecFkChain` in action: four tail controls
  author local rotations through `avars:rz`; the chain composes them down
  the hierarchy while animated `avars:rspin` on the base control rolls the
  whole tail. Joints index the aggregate result and dense/sparse
  weighted `RigExecMatrixMover`s skin a strip mesh; normals and extent
  are maintained automatically by the compiler.
- **02_TwoBoneIkLeg.usda** — `RigExecTwoBoneIk`: a planted/reaching foot
  effector with a knee pole; an `inputs:stretch` spline ramps 0→1 so the
  out-of-reach pose visibly stretches the chain under
  `clampWithSoftness`. A `RigExecDynamicWeight` modulates painted knee
  weights with an animated driver before skinning. Its bone lengths are
  measured from the bound joints' rests (`rigExec:upperLengthOffset` and
  `rigExec:lowerLengthOffset` only adjust them): move a joint's rest and
  the limb re-proportions itself.
- **03_IkFkBlendClamp.usda** — `RigExecBlendPointFrames` blending an FK
  chain against a two-bone IK, plus a pose-phase `RigExecFloatMathMover`
  that clamps the deliberately overdriven blend weight (-0.25→1.3) to
  [0, 1] — a mover targeting an exact float property instead of geometry.
- **04_BlendShapeFace.usda** — `RigExecBlendShapeMover` with two
  independently composed `RigExecBlendInput` channels: Smile carries an
  in-between `RigExecBlendSample` at activation 0.5 plus a full target;
  BrowRaise a single target. A constant-representation weight object
  scales the summed delta.
- **05_TwistRibbonSpine.usda** — `RigExecRibbon` sampling an animated
  native BasisCurves driver with rotation-minimizing frames; a
  `RigExecCurveMover` in ribbon mode transports the spine strip via its
  `primvars:st` bind coordinates and a second one emits the frame origins
  as guide points. A `RigExecTwistDistribution` between the FK root and
  chest joints drives a mid-spine joint that skins a fin card, making the
  interpolated twist visible.
- **06_LatticeBulge.usda** — `RigExecLatticeMover` with a 2x2x3 Bernstein
  cage (default-time points are the bind cage, timeSamples the posed
  cage; ordering is x-fastest, then y, then z) bulging a slab, then a
  `RigExecSmoothMover` and a `RigExecVolumeCorrectMover` reacting to the
  bulge.
- **07_SurfaceDrape.usda** — `RigExecSurfaceMover` in both `project` and
  `attach` modes: two sticker patches are pulled onto a ground mesh whose
  wave animates through native points timeSamples (read at the `base`
  phase), so the stickers ride the moving surface.
- **08_AimEyes.usda** — pose-phase `RigExecAimConstraint`s: two sibling
  constraints re-aim the eye joints' z-axes at an animated look-at
  control with ramped weights; geometry-phase matrix movers read the
  posed joints at the `final` phase to carry the eye cards.
- **09_PropertyMathMovers.usda** — the property output domain:
  `RigExecFloatMathMover`, `RigExecVec3fMathMover`, and
  `RigExecMatrixMathMover` each revise an exact scalar/vector/matrix
  attribute instead of a `point3f[]` array. The compiled graph orders a
  property chain before the operations that read the revised attribute,
  and they read the chain's result — which is how `03`'s clamped weight
  reaches `RigExecBlendPointFrames`. A witness card skinned by a matrix
  mover sits alongside, so one rig shows both domains.
- **10_AimXformTurret.usda** — a `RigExecAimConstraint` driving a plain
  `UsdGeomXform`, with the barrel mesh parented underneath: one matrix
  for a rigid object instead of point-deforming every vertex at constant
  weight 1 (the counterpart to `08`'s skinning model). The engine
  publishes world-space transforms and dirties the driven subtree itself,
  because RigExec installs downstream of the chain's flattening index.
- **11_VolumeWeights.usda** — volumetric weight objects: nothing is
  painted. A `RigExecSphereWeight` authored *inside* the shoulder joint
  rides it with nothing wired (a volume weight is a `RigExecXformable`,
  so it follows its namespace-parent's posed space); a
  `RigExecCombineWeight` multiplies a *bounded* `RigExecPlaneWeight`
  gradient by a second sphere to clip the mid joint's influence to one
  side; and a `RigExecCurveWeight` measures distance to a driver curve
  through a hand-drawn falloff spline. `inputs:falloffMax` is animated,
  so the shoulder's influence visibly widens over the shot. The plane
  shows the two axes apart: `inputs:falloffMin`/`falloffMax` run *along*
  `rigExec:planeAxis` and slide the drawn surfaces, while
  `inputs:extentU`/`extentV` size them *across* it and, under
  `rigExec:planeBounds = "bounded"`, stop the field at that rectangle. See
  [`docs/specs/volume-weights.md`](../docs/specs/volume-weights.md).
- **12_PatchCurve.usda** — a lone `RigExecPatchMover` sticking an
  8-point `BasisCurves` to a sculpted 4x4 bicubic `NurbsPatch`: the
  invisible UV carrier row animates through native points timeSamples
  (read at the `base` phase), so the curve roams over the bump with no
  other operator in the rig.
- **13_ReadPhases.usda** — read phases as property metadata. A Slab is
  deformed through a cage that is itself deformed by two movers, and the
  lattice declares which cage it wants. `base` leaves the slab alone,
  `/…/Movers/Cage/CageLift` gives the lifted-but-not-twisted cage, and
  `final` gives both — three different results from one rig with no other
  edit. Cyclic phase reads are rejected at compile.
- **14_VolumeConstrainedSweep.usda** — a volume weight on a constraint.
  The `RigExecPositionConstraint`'s `rigExec:moves` names a strip's
  `.points`, so it revises geometry, and the `RigExecSphereWeight` on its
  `rigExec:weightObject` applies per point: points inside the ball follow
  the animated target and points outside stay put. The sphere sits inside
  the `Band` control and rides it with nothing wired.
- **15_TransformMatrixMover.usda** — a matrix mover in the transform
  domain: `rigExec:moves` names a joint rather than `.points`, and the
  joint's frame is carried by the driver's motion in its space. One
  mover blends radially (`rigExec:weightBlend = "radial"`), one linearly,
  at half weight.
- **16_ConnectionReadPhases.usda** — read phases on attribute
  connections. One dial is doubled and then clamped by two math movers,
  and three readers connect to it: undeclared (`base`, the authored
  value), at a checkpoint after the doubling, and at a declared `final`.
  Float math movers show the three values as channels; three cards whose
  matrix-mover envelope is the connection rise by them.
- **17_PatchCurveShapes.usda** — example 12's curve and patch, mixed
  between four UV shapes by four float avars. The `RigExecPatchMover`'s
  `rigExec:uvShapes` lists the shapes, and `inputs:uvWeights` connects to
  the avars in the same order; shapes add to the neutral UVs in UV space,
  so the curve slides along the surface and two sliders mix.
- **18_PatchMouth.usda** — two curves on one patch: an upper and a lower
  lip in one `BasisCurves`, parted a little at rest, stuck to a flat
  `NurbsPatch` by one
  `RigExecPatchMover` and mixed by 27 float avars named after ARKit's jaw
  and mouth blend shapes. Each lip column shares one u in every shape,
  and the mover's contact pairs (`rigExec:uvContactLower`/`Upper`) stop
  the lower lip from rising above the upper one, so the lips touch but
  never cross at any mix: jawOpen with mouthClose seals them over the
  open jaw. The stage's doc string maps FACS action units onto the
  avars. Generated by `python/make_patch_mouth.py`.
- **19_HarmonicsChain.usda** — secondary motion on a chain, read as
  rotation. A four-segment stalk stands on a pad the `Base` control
  dashes right, then back and across. Each segment's joint carries a
  `RigExecAimConstraint` toward a target control one segment higher
  (`Aim1`..`Aim4`, riding `Base`), and a `RigExecHarmonicsConstraint` on
  each target rings it with the pad's motion over the frames before the
  current one, larger and slower up the stalk. The aims turn the swinging
  targets into joint rotation: the stalk leans behind each dash, whips
  past the stop and settles, its segment lengths unchanged. Order in
  `Movers/Pose` matters, bottom first: the jiggles ring the targets, a
  parent constraint carries `Seg0` with the pad, then the aims run from
  the base up so each segment aims from where the one below left it.
  Dragging `Base` in usdview bends the stalk back against the drag,
  further the further it goes; the whip plays when time moves. Generated
  by `python/make_harmonics_chain.py`.
- **20_MatrixSphere.usda** — the simplest matrix-mover rig at density:
  one `RigExecMatrixMover` at full envelope carries a 6,050-point UV
  sphere by a single control's rigid delta (a 3-unit slide plus a
  90-degree yaw and back). No joints, no weights, no solvers — the
  mover reads the control directly. The sphere sits off the control's
  pivot so the yaw orbits it instead of spinning it invisibly in
  place. Generated by `python/make_matrix_sphere.py`.
- **posed_shapes/PosedShapes.usda** — an arm to sculpt corrective shapes
  on. A blend-shape mover runs before the skinning, and two pose
  interpolators, on the elbow and the shoulder, drive its two empty
  shapes. `python/sculpt_posed_shapes.py` goes to each pose with
  `rigexec.shapes`, moves points of the deformed arm, adds an in-between
  and a combination of the two poses, prints how far the points are from
  where they were put, and saves a layer over the example to open in
  usdview. Generated by `python/make_posed_shapes.py`.
- **python/sculpt_mesh.py** — sculpts a ball, or a mesh you name, and
  paints a weight field and a skin on it with `rigexec.sculpt`, then writes
  plain points and primvars to a layer for usdview. See
  `docs/concepts/sculpt-brushes.md`.
- **rigexec_flat.usda** — the smallest rig that exists, and a flattened
  capture of the shape an interactive session produces: one aim
  constraint, no joints at all, and both ends plain `UsdGeomXformable`s.
  A rig's outputs are joint frames, driven transforms, and revised
  properties in any combination — a joint is one of them, not a
  precondition.

## RigLogic behaviours

The behaviours ported from Epic Games' OpenRigLogic each have a stage with
their node reference page (see [algorithm references](../docs/references.md)):

- [**ml_mover.usda**](../docs/examples/ml_mover.usda) —
  `RigExecMlMover`: a small network reads an elbow joint's rotation and a
  Flex slider and drives a bicep bulge and an elbow crease as sparse morphs
  on a skinned arm.
- [**animated_maps.usda**](../docs/examples/animated_maps.usda) —
  `RigExecAnimatedMaps`: two brow controls feed three conditional tables;
  each map drives a brow morph and is published as a mesh primvar that
  wrinkle-line materials read into opacity.
- [**pose_interpolator_riglogic.usda**](../docs/examples/pose_interpolator_riglogic.usda)
  — `RigExecPoseInterpolator` with `rigExec:solver` additive and
  interpolative: swing, quaternion and euclidean distances, two frame
  drivers, a pose scale, a weight threshold and an automatic radius, each
  pose weight shown as a bar.

## Authoring conventions the engine expects

- One `RigExecRoot` per rig; a stage may hold several, and the usdview
  plugin and imaging bridge activate every one. The rig declares no
  membership lists: controls, joints, and movers are discovered from the
  namespace beneath it.
- Solvers live under `<rig>/Solvers` and movers under `<rig>/Movers` by
  convention; discovery is by schema and wiring anywhere beneath the rig
  (a mover is any prim with `rigExec:moves`). Mover
  order is a reverse-sibling post-order walk: descendants apply before their
  mover parent and sibling rows apply bottom-to-top. For example,
  `reorder nameChildren = ["Geometry", "Pose"]` displays Pose below Geometry,
  so pose movers execute first and geometry movers can consume final pose.
- Two movers writing the same target may be siblings or nested; the final
  composed hierarchy always supplies their deterministic stack order.
- Joints and controls are `RigExecXformable`s, which follow the attribute
  layout of OpenExec's `IrXformable`: an orthonormal `matrix4d rest:space`
  relative to the namespace parent provider's rest (local-to-world for a
  provider with none), default and posed spaces, and avars for animation
  (rotations in degrees; `avars:rspin` is the twist channel). They differ
  from it: `RigExecXformable` is `Boundable`, adds `avars:rotationSign`,
  and defaults `avars:unitScaleFactor` to 1; its avars pose the xformable
  directly instead of feeding a separate controller; controls and joints
  add `avars:sx/sy/sz`; and a joint sizes its guides with `guide:radius`
  where `IrJointScope` has `guide:length`. Solver output is
  **view-free**: a solver owns an ordered `rel rigExec:joints` list and
  the compiler binds each listed joint to one element of that solver's
  aggregate result. The binding is internal — it exists only in the
  compiled program, is not a schema property, and is never authored on
  your stage. Authoring the
  solver's `rigExec:joints` list is the whole job. Joint hierarchy is prim
  nesting;
  an xformable with only a `rest:space` follows its rest (or its
  namespace parent) — see `08_AimEyes` for static joints posed
  downstream by movers. Joint guide cones derive their direction and length
  from evaluated parent/child origins; leaf joints draw only their sphere.
- Typed geometry movers write native `UsdGeomPointBased` `point3f[]`
  `points` attributes; matrix movers also accept a bare prim target,
  carried in the transform domain instead (see `15_TransformMatrixMover`).
  Smooth, volume-correct, lattice, matrix, skin, layered-skin, patch,
  surface-binding, delta-mush, wrinkle, and cloth movers take exactly one
  canonical target in v0.1; surface, curve, blendshape, and ML movers may
  move several targets.
- A mover's output is not restricted to a joint frame. Three domains
  exist and a rig may publish any combination of them, including a rig
  with no `RigExecJoint` at all: **geometry** (the point chains above),
  **transforms** (`RigExecAimConstraint` on any `UsdGeomXformable` — its
  revised matrix is published and the subtree rides along), and
  **properties** (the three math movers, over an exact `float`/`double`,
  `float3`/`vector3f`/`point3f`/`normal3f`/`color3f`, or `matrix4d`
  attribute — exactly one target each, and the target's value type must
  match the mover's static type). A rig with no controls, joints, placed
  volumes, or movers is still rejected: it publishes nothing.
- Property-chain results reach every consumer. Every operation that reads a
  revised attribute as its own input is bound to the chain's result in the
  compiled graph and runs after the chain. An input connected to that
  attribute reads its authored base unless it declares a read phase (see
  [connected inputs](../docs/concepts/how-operators-fire.md#connected-inputs)).
- **Read phases** decide *which revision* of an input a mover consumes, and
  are authored as metadata on the relationship (or attribute) that names it:

  ```
  rel rigExec:cage = </Asset/Geom/Cage> (
      rigExecReadPhase = "final"
  )
  ```

  `base` (the authored value, and the default), `preceding` (the value just
  before this mover, in its own chain), `final` (after every writer), or an
  absolute prim path — the value as of when the reverse-sibling post-order
  walk finished with that prim. A mover path means "right after it applied";
  a grouping `Scope` means "after everything beneath it", because post-order
  visits a parent last. The field is `rigExecReadPhase`, not
  `rigExec:readPhase`: USD metadata names take no namespace, and metadata
  follows the target assignment rather than preceding it. It is the only
  way to declare a phase; there is no role-named attribute. Editing a phase is structural. Chains are
  evaluated in dependency order and a cyclic phase read fails the compile.
  Bind-time (rest) reads always take the authored value — a phase has no
  meaning for the neutral pose a deformation is measured against.
- Normals and extent are never authored as movers: the compiler
  synthesizes derived-maintenance applications for every written points
  target whose gprim authors the property, reading the final
  same-generation points. Vertex-normal recomputation is mesh-only —
  authored normals on a moved `Points`/`BasisCurves` target fail compile
  rather than go silently stale. Synthesis is unconditional: a gprim that
  authors normals/extent always has them maintained, so shedding that work
  for a preview LOD means not authoring the properties on that gprim.
- Bind-time (rest) values — lattice cages, ribbon driver curves, blend
  target points — are captured at `UsdTimeCode::Default()`, so author a
  default opinion alongside any timeSamples.
- In v0.1-alpha the ribbon solver derives its frames from the driver
  curve only (posed vs bind-time rest); `startFrame`/`endFrame`/
  `twistFrames` relationships are authored contract but not yet folded
  into the transported frames.
