---
name: compose-character
description: Compose, fit, or rebuild a USD character rig using usdRig's reusable leg, spine, torso, arm, head, eye, and mouth components. Use for assembling a new character or adapting an existing rig to asset_lib/components, including fit layers, component bindings, deformation attachments, validation, and handoffs of controls, poses, and checkout-relative rebuild recipes.
---

# Compose a character with usdRig

Build a character whose rig references reusable component definitions while
keeping its proportions, geometry bindings, and deformation data in character
layers. Use the existing composition API; do not duplicate the component
definitions into a new monolithic rig.

## Read the local contracts

Resolve the repository root as two directories above this skill folder.
Read its [AGENTS.md](../../AGENTS.md), the
[component guide](../../asset_lib/components/README.md), and
[compose.py](../../asset_lib/components/compose.py). Read the `component.json`
files for the components being used; these are the authority for node roles,
external ports, provider parents, required fit fields, and attachment templates.

For small working authoring/evaluation examples, inspect
[test_components.py](../../asset_lib/components/test_components.py), which fits
a leg in an independent namespace at two sizes, and
[example_trunk_head.py](../../asset_lib/components/example_trunk_head.py),
which binds `torso`, `spine` and `head` instances in a fresh namespace and
checks the binder, the validator, compilation, weighted motion and a headless
reopen. The test's single-layer arrangement does not replace the fit/composition
separation for a delivered character.

Run scripts importing `pxr` or `rigexec` in the environment initialized by
`bin/_env.bat` on Windows or `bin/_env.sh` on POSIX. Use that environment's
Python and schema plugins. Resolve paths from the checkout and character
location; do not bake workstation-specific paths into the skill or library.

## Choose instances and namespaces

Inspect the input stage before authoring: its default prim, units, up axis,
geometry paths, topology, materials, existing controls, and layer stack. Use
the supplied character and output location. When converting an existing rig,
retain a baseline for comparison and preserve its public control paths where
possible.

A typical bilateral character has ten instances of seven component types:

| Component | Instances | Responsibility |
| --- | --- | --- |
| `torso` | One | World, COG, hips |
| `spine` | One | Two spine controls and chest |
| `head` | One | Neck/head, cheeks, nose, ears, brows, shared gaze/blink |
| `mouth` | One | Jaw, lower/upper lip, both mouth corners |
| `arm` | One per side | Clavicle, IK chain, wrist follow, hand and fingers |
| `leg` | One per side | Hip root, IK chain, foot goal and knee pole |
| `eye` | One per side | Aim, eye rotation, projector, lids and blink graph |

Choose instances for the requested anatomy. An arm, leg, or eye definition is
one side; the head and mouth already contain bilateral facial controls. Side
labels do not mirror transforms or weights automatically.

Place one `RigExecRoot` around the assembled rig. Map each manifest node role
to a unique absolute prim path in that character's namespace. Respect each
node's `parent` contract; ordinary grouping scopes may intervene, but the
nearest provider ancestor must match. Define enclosing scopes explicitly:
an undefined ancestor can hide referenced nodes from normal USD traversal.
Scope names are conventions, not how RigExec discovers a node's role.

## Author the character layers

Use the character's existing naming conventions. The following names illustrate
the division of responsibility:

```text
character.usda                    Final entry point / optional scene and groom
  references character_model.usda
    references geometry and defines materials
    sublayers character_rig.usda
      sublayers character_rig.fit.usda          Stronger
      sublayers character_rig.components.usda   Weaker
        references asset_lib/components/*/component.usda
```

Keep the rig and geometry paths compatible inside the model's referenced root.
The rig entry layer lists the fit before the composition in `subLayerPaths`.
The model/entry asset should have an appropriate default prim and consistent
units/up-axis metadata.

The **fit layer** owns the rig hierarchy scaffold, its child ordering, and
character-specific values. Define the character/rig roots and grouping scopes;
component nodes can be `over` specs whose definitions come from references.
Author the manifest's required fit attributes with their exact USD types:

- Fit control and joint frames to character landmarks. With USD row-vector
  matrices, local rest is `childWorld * inverse(parentWorld)`; top-level joints
  use rig space. Fit IK root, joint lengths/orientations, goal, and pole
  consistently. Do not fit only the visible controls.
- Fit each side's handedness/rotation signs, guide dimensions, colors, offsets,
  and custom guide curves. All listed guide fit fields are validated too.
- Generate sparse weight indices and values for the actual target topology.
  Matrix-mover stacks use influence masks; do not assume these are a conventional
  flat set of skin weights that must sum to one across the entire stack.
- Generate blink offsets for each lid's vertex ordering and sample activation.
  Fit eye projector origin, direction, and shader offset to the eyeball and its
  compatible shader primvars. Referencing an eye component does not create
  eyeballs, lid geometry, materials, or the shader.

Keep meshes, clothing, teeth, texture paths, vertex arrays, and character-specific
landmarks out of shared definitions. Do not copy reusable default attributes
into the stronger fit layer unless a deliberate character override is needed.
For a new character, derive fit data from its geometry; reusing a template's
weights or blink arrays requires verified matching topology and intended shape.

## Bind and compose

Write `character_rig.bindings.json` with these version-1 fields:

- `version`: `1`.
- `library`: component library directory, preferably relative to this JSON.
- `fit`: path to the character fit layer, relative to this JSON.
- `instances`: a dictionary of named instances. Each value contains
  `component`, `nodes`, `ports`, and optionally `attachments`.

Within each instance, `nodes` must map **every** manifest node role to its
destination prim path, and `ports` must map **every** external port to an
absolute prim path. Follow the selected manifest instead of inferring names
from a different character. Property suffixes in manifest connections are
resolved by the composer; port values themselves are prim paths.

Each attachment contains `template`, `path`, and `relationships`. The template
must exist in that component's `templates` dictionary. Supply exactly its
declared relationship names; each relationship has a `targets` list of absolute
prim/property paths and optionally `readPhase`. Use repeatable deformation and
weight templates to bind influences to as many meshes as required. A points
mover targets the mesh's `.points` property; inspect the template and existing
examples for other endpoint types.

Preserve intended mover sibling ordering in the fit scaffold; it determines
stack application order. Preserve explicit dependency/read-phase metadata,
especially the eye transform's `final` read. Do not alphabetically reorder a
working stack or substitute list order for a required dependency connection.

From the repository root, rebuild the composition:

```text
python asset_lib/components/compose.py character_rig.bindings.json character_rig.components.usda
```

The fit file must already exist. `compose_assembly` copies its hierarchy and
child ordering, removes property opinions from the composition copy, and
authors references and wiring. It does not fit geometry, calculate weights,
create the model/entry layers, or fully validate a character. Keep the fit
scaffold free of unrelated model/groom content and unnecessary sublayers.

For programmatic assembly, load `compose.py` from the repository and use
`bind_component(stage, component, nodes, ports, attachments, library=library)`.
Set the stage edit target to the file-backed composition layer first; keep
fitted values in the stronger fit layer. The composer references individual
node definitions under `/Component`, preserving the chosen character hierarchy.
Do not reference the whole definition library and expect a fitted rig.

Rebuilding a composition replaces that generated layer. Put durable value edits
in the fit and durable wiring edits in the bindings. USD layers are sufficient
at runtime; the JSON and Python composer are authoring inputs. Retain referenced
library files when moving or packaging an unflattened asset.

## Worked example: bind the requested trunk and head chain

An illustrative intake asks for trunk and head controls, walk and run, and
weighted deformation with no skincluster. This is an illustrative example, not
a delivered character.

| Requested control | Instance | Manifest node roles |
| --- | --- | --- |
| world, COG, hips | `torso` | `Control_World`, `Control_COG`, `Control_Hips` |
| spine, chest | `spine` | `Control_Spine1`, `Control_Spine2`, `Control_Chest` |
| neck, head, face | `head` | `Control_Neck`, `Control_Head`, plus cheek/ear/brow/nose/gaze roles |

The request names what the animator sees, the instance set comes from the
anatomy, and the role and port names come from the `component.json` of the
component being bound, never from a neighbouring instance or another character.
Each component declares the external prims it consumes:

| Component | Manifest ports |
| --- | --- |
| `torso` | `Rig` |
| `spine` | `COG` |
| `head` | `Chest` |
| `mouth` | `Head` |
| `leg` | `Hips`, `World`, `Rig` |
| `arm` | `Chest`, `World`, `Rig` |
| `eye` | `LookAt`, `Head`, `Eye`, `LidUpper`, `LidLower` |

`Hips` is `leg`'s port, so a `spine` or `head` instance bound through `Hips` is
refused by `bind_component` with `Ports must exactly match the spine manifest`
and `Ports must exactly match the head manifest`.

Trace one binding end to end. `head`'s `Control_Neck` declares manifest parent
`port:Chest`, so the `head` instance maps port `Chest` to a prim path — usually
another instance's node destination in the same bindings document: the `spine`
instance's `Control_Chest` at `/Demo/Rig/World/COG/Spine1/Spine2/Chest`. That
node's own parent is `node:Control_Spine2`, and the spine chain ends at port
`COG -> /Demo/Rig/World/COG`, the `torso` instance's `Control_COG`, whose root
port is `Rig -> /Demo/Rig`. The assembled chain is
`/Demo/Rig/World/COG/Spine1/Spine2/Chest/Neck/Head`. Grouping scopes may
intervene, but the nearest control, joint, or root ancestor must be the
declared provider. `validate_component` names the offending node and the
provider it wanted: hang `Spine1` under the `torso` instance's `Hips` control
while the `spine` `COG` port still points at `/Demo/Rig/World/COG` and it
rejects the instance with `Provider parent differs for
/Demo/Rig/World/COG/Hips/Spine1; expected /Demo/Rig/World/COG`, because the
port contract, not the incidental ancestor, is the provider. Define every
enclosing scope; an undefined ancestor hides the referenced nodes and fails
with `Missing or incompatible node: …`.

The fit layer carries the character-specific weight data: sparse
`rigExec:indices` and `rigExec:values` per `Weight` prim, written for the
actual bound mesh topology as a per-mover influence mask rather than one flat
skin-weight set summing to one; `rest:space` per control in the USD row-vector
convention `childWorld * inverse(parentWorld)`, rig space for a top-level joint;
and the guide fields. Keep reusable component defaults, meshes, texture paths,
and another character's weights out of the fit layer. Follow the layer
arrangement in *Author the character layers* and the attachment shape in *Bind
and compose*; this example only fixes where trunk and head data goes.

Before keying a gait, evaluate the poses the animator needs. The animator's
interface is control `avars:` channels plus IK goals and poles; there is no
skincluster to key. Minimum set: rest; a symmetric lift/check pose; the gait
extremes contact, down, passing and up at walk amplitude and again at run
amplitude with trunk flexion/extension, lateral bend and COG bob; and a trunk
twist with neck and head counter-rotation. For each pose require valid, finite
results, motion confined to the weighted index set, points outside that set
unchanged, and `reference_mismatches == 0` with `cpu_reference` enabled. Author
the poses through an animation or session layer so delivered rest values stay
unchanged.

Run the proof from the repository root in the `bin/_env` environment:

```text
python3 asset_lib/components/example_trunk_head.py
```

It replays this example in a fresh `/Demo` namespace and prints:

```text
PASS spine and head ports come from their manifests
PASS provider parents enforced
PASS trunk and head bind, validate and compile
PASS weighted motion without a skincluster
PASS entry reopens with no composition errors
```

## Validate and deliver

Open the complete character model, including geometry and material ports.
Check `stage.GetCompositionErrors()`, then call
`validate_component(stage, library=library, **instance)` for every instance.
This checks defined node types, required fit opinions/types, provider parents,
and target existence. It does not establish correct proportions, weight quality,
or deformation behavior.

Compile `rigexec.Rig(stage, rig_path)` and evaluate rest plus representative
poses for the components used: torso/spine/head, both IK limbs and fingers,
jaw/lips/corners, gaze, partial/full blink, and individual lids. Check valid
poses, finite results, intended motion, and unintended influence leakage. Use
session-layer pose edits so checks do not change delivered rest values. When
using `cpu_reference`, check for reference mismatches.

For a conversion, compare original and composed paths, types, values, targets,
connections, child order, and read phases. Compare evaluated control/joint
matrices, moved geometry/properties, and eye projector results in matching
poses. Preserve exact parity when the task is only a decomposition; intentional
refitting to another character needs different geometric expectations.

Open the final entry asset as well as the model to catch broken references or
namespace remapping. Review representative viewport poses when available, and
report separately if only numerical/composition checks were performed.

Deliver links to the final entry point, fit, bindings, and composition, plus the
rebuild command and checks actually run. Keep the component library reusable;
an existing character's legacy monolithic generator is not the new assembly's
rebuild path.

## Hand off controls, poses, and a rebuild

When the request asks for controls, poses, or a rebuild recipe — for example
"controls, walk, run" — deliver three artifacts: a control table derived
from the composed rig, one session-layer pose measured on the evaluated
mesh, and a rebuild sequence that runs from wherever the character sits.
[worked-control-handoff.md](worked-control-handoff.md) replays every step
against [example_control_handoff.py](../../asset_lib/components/example_control_handoff.py);
follow it instead of paraphrasing it.

Derive the table from the composed rig, never from the animation. Open the
composition once; take the controls from the evaluated pose's published set
cross-checked against the `RigExecControl` prims under the rig root, and the
channels from the `avars:` attributes authored on each composed control prim
minus the configuration set `avars:defaultSpace`, `avars:rotationOrder`,
`avars:rotationSign`, and `avars:unitScaleFactor`, cross-checked with
`avarEditorModel.PoseChannels`. A table listing only the animated channels is
incomplete. Spell the columns: prim and property, space, units, suggested
range, expected mesh response, omitted capability.

Fill each property's expected mesh response from an isolated pose — set that
channel alone to the end of its suggested range and record which points
move — never from the control's name. Where a channel moves nothing, the row
says so and names the reason in omitted capability.

Suggested ranges are not limits: RigExec puts no numeric bound on a control
avar, and an out-of-range value evaluates valid and finite; it can move
geometry, or a downstream rig constraint can cap the geometric response while
still accepting the value. Only authored rigging enforces — for example the
two-bone IK's `rigExec:unreachablePolicy = "clampWithSoftness"`, a weight's
`rigExec:rangePolicy` (`strict` or `clamp`), the signed 1e-4 floor on
`avars:sx/sy/sz`, `allowedTokens` on token attributes, or a
`RigExecFloatMathMover` with `rigExec:operation = "clamp"` the rig wires up.
Report `enforced_limit` as null unless such rigging exists, and never let a
row imply an out-of-range pose is prevented.

Pose through a session layer, never a delivered layer: add an anonymous
sublayer to the session layer, set the edit target to it, and set the avar.
Measure the pose on the documented weighted indices of the moved output —
they must move and a documented unweighted index must stay bit-identical —
and prove nothing was written by comparing SHA-256 digests of every
delivered layer before and after the pose step.

Record the rebuild as five checkout-relative stages run with `bin/_env.sh`
sourced: fit (the fit layer and bindings JSON are the truth; re-derive the
bindings' component-library path for wherever the character sits),
composition (run the guarded `rebuild()` helper —
`example_control_handoff.rebuild(destination)` — against the actual
destination copy: it refuses while the generated layer already exists,
before rewriting the bindings, then regenerates it from an absent start),
animation (segments such as walk and run are named frame sets of one
timeline; the rebuild never rewrites them), rendering (`bin/usdview.sh
<path>` is the host-side viewer; no automated step requires a window), and
verification (from a relocated copy, rest and a keyed frame must compare
bit-identical to the delivered build). A handoff fails its gates when an
isolated channel pose does not move exactly the points its row claims, when
removing a published control's rows, or its scaffold prim, does not fail the
table check while naming that control, when pruning only the fit prim is
mistaken for removal — the composition's references recreate the node, and
the removal path is the bindings entry — or when a "rebuild" merely reopens
the prebuilt generated layer instead of regenerating it.

Disclose omitted capabilities in the table and the delivery: unbound eye,
gaze, or blink instances, authored face-varying normals no mover moves,
unmodeled fingers. Report which checks actually ran and which did not; a
viewport look or host render that never ran is stated as not run, never as
a pass.
