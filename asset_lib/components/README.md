# Reusable rig components

These seven character-independent components contain RigExec node definitions,
control channels, solver settings, and symbolic connection recipes. They have
no character geometry, proportions, skin weights, blink offsets, textures, or
absolute asset paths. Arm, leg, and eye each describe **one side**; instantiate
them twice with separate fits and destinations for a bilateral character.

| Component | Contents | Main external inputs |
| --- | --- | --- |
| [leg](leg/component.json) | Hip root, foot IK, knee pole, three joints, two-bone solver, deformation and weight templates | Hips, world, rig root |
| [spine](spine/component.json) | Two spine controls and chest; deformation and weight templates | COG |
| [torso](torso/component.json) | World, COG, hips; deformation and weight templates | Rig root |
| [arm](arm/component.json) | Clavicle, shoulder root, hand IK, elbow pole, three joints, wrist follow, hand control with five three-control fingers; deformation and weight templates | Chest, world, rig root |
| [head](head/component.json) | Neck, head, nose, cheeks, ears, brows and their inner/outer controls; shared gaze/blink control | Chest |
| [eye](eye/component.json) | One eye aim, eye rotation and shader channels, projector, upper/lower lids, three samples per blink, summed/clamped blink channels | Head, shared gaze, eyeball and two lid meshes |
| [mouth](mouth/component.json) | Jaw, lower/upper lip, two corners; deformation and weight templates | Head |

Each folder has `component.usda` (node definitions under `/Component`) and
`component.json` (node roles, provider parents, ports, wiring, and required fit
fields). The USD is a definition library, not a fitted standalone character.
`nodes` are instantiated once per component. `templates` are repeatable
deformation/weight attachments, allowing any number of meshes to share an
influence. A mouth can bind lips, teeth, and an interior independently.

## Composition and fitting

Use [compose.py](compose.py) with the OpenUSD/RigExec environment configured by
the repository's `bin/_env.bat` or `bin/_env.sh`.

```python
from compose import bind_component, validate_component

# stage's edit target is the file-backed composition layer.
# nodes maps manifest roles to destination prim paths; ports maps external
# roles to existing prim paths. Fit values live in a stronger character layer.
bind_component(stage, "leg", nodes, ports, attachments)
# Validate after every component and the character geometry have been loaded.
validate_component(stage, "leg", nodes, ports, attachments)
```

`bind_component` authors USD references to the selected definitions and resolves
symbolic relationships/connections into the supplied namespace. References are
per node so control parenting and mover sibling order remain under the
assembly's control. All destinations must be unique across instances.
Define the enclosing scopes in the character scaffold before binding nodes;
an undefined ancestor hides its descendants from normal USD traversal.
Relationships retain explicit read phases, including the eye's final transform
read. Keep mover child ordering in the fit scaffold: it determines stack order.

Fit each component by authoring the fields listed under `fit` in its manifest:

- `rest:space` is a row-vector matrix relative to the nearest control/joint
  provider; top-level joints use rig space. Adjust both controls and IK joints.
- Guide dimensions, offsets, colors and rotation signs belong to each instance.
  Fit both sides explicitly; changing only a side label does not mirror a rig.
- Sparse weight indices/values belong to the bound mesh topology. Recompute
  them when topology or the intended influence region changes.
- Blink shape offsets and lid guide curves belong to the fitted lids. The eye
  projector's origin, direction and shader matrix belong to the fitted eyeball.

Fit layers should override these fields rather than copy fixed definition
defaults: changes to reusable control channels and solver settings then
propagate through the references. Supply matching guide fields as well as
deformation fields before calling `validate_component`.

## Rebuild an existing assembly

```text
python asset_lib/components/compose.py character.bindings.json character.components.usda
```

The version-1 bindings document has `library` (relative directory), `fit`
(relative layer filename), and `instances` (named objects). Each instance has
`component`, `nodes`, `ports`, and `attachments`. An attachment names a
`template`, destination `path`, and `relationships`; each relationship has
`targets` and optionally `readPhase`. Relative file paths resolve against the
bindings document. Prim paths are absolute within the character stage.

The character entry layer sublayers its fit first, then its composition. The
model provides mesh/material ports and includes that entry layer. Rebuilding
the composition keeps the fit scaffold and its authored child ordering, then
recreates references and wiring without reading a monolithic source rig.

## Verification

```text
python asset_lib/components/test_components.py
```

This builds independently fitted legs at two sizes in a fresh namespace,
evaluates their IK-driven geometry, and checks invalid fits are rejected.

```text
python asset_lib/components/example_control_handoff.py
```

This is the worked control handoff. It binds the `torso`, `spine` and one `leg`
instance into a fresh `/Demo` namespace with the fit/composition split above,
derives the public control table from the composed stage into
`demo_rig.controls.json`, and checks that the table names every published
control and every authored channel. It poses an unkeyed control
(`/Demo/Rig/World/KneePole`, `avars:tz`) through a session layer and measures
the weighted point indices the table claims move, indices 3 and 4, while the
unweighted index 6 stays exactly put; it then shows that none of the five
delivered `.usda` layers changed on disk. Before the pose it probes every
authored channel in isolation at the end of its suggested range and requires
each table row's expected mesh response to be exactly the points that move:
the `World` channels and the foot rotations move no stand-in point at all,
and those rows say so in `omitted_capability` instead of claiming a response.
Rebuilding regenerates
`demo_rig.components.usda` in a relocated copy of the character directory with
the bindings' `library` path recomputed, and compares rest and keyed frame 25,
both opened through `demo_animation.usda`, against the delivered build. The
gates are `coverage`, `responses`, `pose`, `no-write`, `rebuild`,
`missing-pole-control` and `prebuilt-only-recipe`; the last two are negative,
so a table that drops the knee pole, or a recipe that only re-opens the
prebuilt composition layer, fails.
The body is a `UsdGeom.Points` stand-in and the fit values are arbitrary test
numbers, so this proves wiring, coverage, per-property response and rebuild
reproducibility rather than
proportions or weight quality, and one `leg` instance is not a bilateral
character. [worked-control-handoff.md](../../skills/compose-character/worked-control-handoff.md)
walks through the table columns, the pose and the rebuild sequence.

```text
python asset_lib/components/example_trunk_head.py
```

This is the worked example for a multi-instance trunk and head chain: it binds
the `torso`, `spine` and `head` instances in a fresh `/Demo` namespace through
`compose_assembly` with a fit/composition split. It checks that the binder
refuses a port name taken from another component (`spine` takes `COG`, `head`
takes `Chest`, and `Hips` is `leg`'s port), that the validator refuses a node
whose nearest provider ancestor differs from the manifest `parent`, that the
corrected assembly compiles and moves only the weighted point indices without
any skin cluster, and that the written entry asset, opened on its own without
the model layer that carries its geometry, reopens headlessly with no
composition errors and every control under the provider its manifest declares.
Its body is a `UsdGeom.Points` stand-in and its fit values are arbitrary test
numbers, so it proves the wiring rather than proportions or weight quality.
The `eye`, `arm`, `leg` and `mouth` instances are not exercised by this
example, so it is not a substitute for the full character validation the
compose-character skill describes.
