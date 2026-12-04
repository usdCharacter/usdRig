---
title: Animation layers
---

# Animation layers

**RigExec ▸ Animation Editors ▸ Animation Layers** stacks animation in
layers: a base pass, a correction over it, an exaggeration over that. Each
layer can be muted, soloed, locked, blended by replacing or combining, and
turned up or down with its influence. The viewport shows the layers mixed.

The goals follow Blender's layered actions
([issue 154504](https://projects.blender.org/blender/blender/issues/154504)),
built for usdview.

## Starting

Open the panel and press **Create Animation Layers**. The stage gets one
layer, **Base**, which is active. From then on, a key set with the
[viewport gizmos](../specs/viewport-gizmos.md) or the Avar Editor lands on a
layer instead of the edit target. Without a stack, keying works as it always
has.

A channel the shot already animates is copied into the bottom layer the
first time you key it, so one new key never flattens the rest of its curve.
**Adopt Selected Animation** does the same for every animated channel on the
selected controls, up front.

## The layer list

The list shows the top layer first. Selecting a row makes that layer
active.

| Column | What it does |
|---|---|
| Layer | The layer's name (double-click to rename) and colour (**Color...**). |
| Mute | Switch the layer off, as if it were not there. |
| Solo | Hear only the soloed layers. Several can be soloed; mute wins over solo. |
| Lock | Refuse keys on this layer. |
| Blend | **Replace** fades from what is below to this layer's value. **Combine** adds a translation, multiplies a scale and composes a rotation. |
| Influence | How much of the layer goes into the mix, from 0 to 1. |

Muting a layer is not the same as setting its influence to 0. Muted, a
channel only that layer animates goes back to the shot's own value. At
influence 0 the layer still animates it, toward the channel's rest value.

**Add** puts a new combine layer above the active one, **Duplicate** copies
the active layer above itself, **Up** and **Down** reorder, and **Delete**
removes the active layer. The stack always keeps one layer.

**Merge Down** bakes the active layer into the one below, frame by frame,
so the mix looks the same afterwards and the lower layer becomes a
full-influence replace layer.

Every edit in the panel, and every key, is one step on the shared undo stack.

## Where a key goes

With **Key the layer already animating a channel** unticked, every key goes
to the active layer.

Ticked, a key goes to the layer that already animates that channel. When no
layer does, it goes to the active layer. When several do, it goes to the
active layer if it is one of them, otherwise to the topmost unlocked one.

The value stored on the layer is solved so that the mix shows exactly what
you set, whatever is above and below. A key is refused, with a warning, when
the layer is locked or muted, or when a full-influence replace layer above it
animates the same channel, since nothing on a lower layer could show through.

## How it is stored

USD does not blend layers: the strongest one with an opinion wins. So the
mix is computed by the panel and written back as plain USD:

- Each animation layer is its own USD layer, outside the stage's layer
  stack.
- A **mix** layer is the strongest sublayer of the session layer. It holds
  the stack's settings in its `customLayerData` (`usdRigAnimLayers`) and the
  mixed value of every animated channel as time samples, one per frame of
  the stage's range plus every key time.

RigExec and every other reader see ordinary time samples on the channels
the rig already reads. Nothing in RigExec, its schemas or the `.rigexec`
format changes.

The session layer itself is stronger than the mix, so a value authored
straight into the session on a channel the stack animates hides the mix.
Keying that channel through the stack copies the session's keys into the
bottom layer and removes them from the session.

**Export...** writes each layer and the mix to `.usda` files beside each
other. Sublayer the mix file into a shot to bring the stack back.

## Not yet

- Influence is one number per layer, not animated.
- The graph editor shows the mixed curve, not a layer's. Editing a curve
  there writes to the edit target, which hides the mix on that channel.
- Non-keyframe layers (simulation, caches, constraints) and strips are not
  part of the stack.

The model is `plugin/rigExecUsdview/animLayerModel.py`, with the blend rules
in `animLayerMath.py`; both run headless in
`tests/python/test_anim_layer_model.py` and `test_anim_layer_math.py`.
