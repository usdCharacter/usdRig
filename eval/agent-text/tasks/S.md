Add a new example character, Strider: a bilateral lower body (a left and a right leg on one hips control) composed from the reusable `leg` component in `asset_lib/components`.

Put everything in `examples/components/strider/`:

- `strider_fit.usda`: the character fit layer, holding the hierarchy, the World and Hips controls the legs plug into, every fit value the leg component requires for both legs, and a little foot geometry (one point per foot is enough) driven by each leg.
- `strider_bindings.json`: the bindings that `asset_lib/components/compose.py`'s `compose_assembly` reads, with one `leg` instance per side.
- `strider_rig.usda`: the assembly layer that `compose_assembly` writes from those bindings.
- `strider.usda`: the top-level stage a user opens, composing the rig and the fit.
- `build_strider.py`: a headless script that regenerates all four files from scratch and ends by validating both legs on the composed `strider.usda` with `validate_component`. It must run with only `pxr` available.

Proportions: hips 0.9 above the ground; the left hip at x = +0.1 and the right at x = -0.1; each foot-IK goal on the ground (y = 0) under its hip; knee poles in front of the knees (+z). Leave the repository in a state ready to commit.
