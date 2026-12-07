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

Open the panel and press **Create Animation Layers**. The rig the selection
belongs to gets one layer, **Base**, which is active. From then on, a key
set with the [viewport gizmos](../specs/viewport-gizmos.md) or the Avar
Editor lands on a layer instead of on the avar. Without a stack, keying
works as it always has.

The shot's own animation on an avar stays where it is and is what the
layers blend over. A replace layer's first key on an avar takes in what
the avar shows at every frame it is keyed below the layer, so one new key
never flattens the rest of its curve.

Each rig has its own stack. The panel shows the stack of the rig the
selection belongs to.

## The layer list

The list shows the top layer first. Selecting a row makes that layer
active.

| Column | What it does |
|---|---|
| Layer | The layer's name (double-click to rename) and colour (**Color...**). |
| Mute | Switch the layer off, as if it were not there. |
| Solo | Hear only the soloed layers. Several can be soloed; mute wins over solo. |
| Lock | Refuse keys on this layer. |
| Blend | **Replace** fades from what is below to this layer's value. **Combine** multiplies a scale and adds every other avar, rotation angles included. |
| Influence | How much of the layer goes into the mix, from 0 to 1. Drag in the field to change it. |

Influence can be keyed. With the influence animated, the spin box shows
◆ and editing it keys the influence at the current frame. **Key Influence**
keys the current value at the current frame, and **Clear Influence Keys**
goes back to one value, the one at the current frame.

At influence 0, or muted, a layer has no effect. Muting also stops keys
from landing on it.

The influence is munged like a number in the node graph: press in the
field and drag left or right. It uses the node graph's mung ladder: past a
3-pixel threshold one pixel is worth a step that follows the size of the
value (0.01 per pixel near 1, 0.001 per pixel between 0.1 and 1), Shift
makes it ten times faster and Ctrl ten times slower, and a readout next to
the cursor shows the step. A click without a drag edits the text; the
wheel and the up and down arrow keys move one step.

While you drag, the viewport previews the influence without touching the
stage: the layer's movers' weights are overridden in the evaluator, the
same way a gizmo drag previews. Releasing writes the last value to the
stage once, as one undo step; Escape during the drag puts the value back
and writes nothing. A typed value is written when you press Enter or leave
the field, and wheel or arrow-key changes once they stop for a quarter of
a second; anything else that needs the stage (another edit in the panel, a
drag in another editor, undo or redo) writes a pending change first. If
the write is refused, for example because the influence was keyed in the
meantime, nothing is written, the authored pose comes back and the panel
says why. Writes run on the main thread on a later event-loop turn, like
every deferred commit in the plugin. Every other panel edit (mute, solo,
lock, blend, rename, colour, add, delete, key influence) is a single edit
queued to the next event-loop turn; mute and solo have no preview, because
the preview channel carries numbers only.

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

The layers live on the rig, and RigExec blends them live:

- The stack is a `Scope` named `AnimLayers` under the rig root. Its
  children are `RigExecAnimLayer` prims, top layer first. A layer's blend,
  colour, influence, mute, solo and lock are attributes on that prim
  (`rigExec:blend`, `rigExec:color`, `rigExec:influence`, `rigExec:mute`,
  `rigExec:solo`, `rigExec:lock`). The influence can be animated like any
  other attribute.
- Under each layer, every avar the layer animates has a
  `RigExecFloatMathMover` whose `inputs:value` holds the layer's curve for
  that avar. Its operation is `blend` on a replace layer, and `add` (or
  `multiply` on a scale) on a combine layer. Its `inputs:defaultWeight` is
  connected to the layer's influence, and its `inputs:enabled` is off while
  the layer is muted or silenced by a solo.
- Movers run bottom layer first, so the evaluator computes the same blend
  the panel describes, every frame, with no baked result to go stale.

Which layer is active, and the **Key the layer already animating a
channel** setting, are kept in the scope's `customData`
(`usdRigAnimLayers`).

Nothing in the `.rigexec` format changes: the layers are ordinary movers,
so a compiled rig plays them back like any other.

**Export...** writes the stack, as authored in the edit target, to one
`.usda` file. Sublayer it into a shot to bring the layers back.

## In the graph editor

Tick **Active Layer** in the [graph editor](../specs/graph-editor.md) to
edit the active layer's own curves instead of the blended result.

## Not yet

- Rotation avars combine by adding angles, one avar at a time.
- Non-keyframe layers (simulation, caches, constraints) and strips are not
  part of the stack.

The model is `plugin/rigExecUsdview/animLayerModel.py`, with the blend rules
in `animLayerMath.py`; both run headless in
`tests/python/test_anim_layer_model.py` and `test_anim_layer_math.py`.
`tests/python/test_anim_layer_engine.py` and `testRigExecAnimLayers` check
that RigExec blends the same way.
