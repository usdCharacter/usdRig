---
title: Animator tools
---

# Animator tools

RigExec adds its tools to `usdview` under one **RigExec** menu. They all work
on usdview's own selection, so picking a control anywhere (the viewport, a
picker, TouchPose, the outliner) is picking it everywhere: the gizmo, the Avar
Editor and the marking menu all follow.

Interactive edits reach the viewport straight away and are written to the
stage when the gesture ends, as one undoable edit.

## Selecting

<div class="grid cards" markdown>

-   :material-gesture-tap-button:{ .lg .middle } **[Control picker](picker.md)**

    ---

    The character's own picker, docked in a panel or floating over the
    viewport as the **hover picker** (++p++).

-   :material-chart-donut:{ .lg .middle } **[Marking menu](marking-menu.md)**

    ---

    Right-click a control for a radial menu: key, reset, zero, frame,
    switch IK/FK, change space, select the mirrored control.

-   :material-hand-pointing-up:{ .lg .middle } **[TouchPose](touchpose.md)**

    ---

    Pull the character's skin to pose it, or click to select its control.

-   :material-arm-flex:{ .lg .middle } **[Limbs](limbs.md)**

    ---

    IK/FK switching that never moves the pose, pole-vector pinning,
    stretch and twist.

</div>

## Posing and editing

| Tool | Where | What it is for |
|---|---|---|
| [Viewport gizmos](../specs/viewport-gizmos.md) | **RigExec ▸ Viewport ▸ Viewport Tools** | Move, rotate and scale controls in the viewport (++q++ ++w++ ++e++ ++r++). |
| Reparent and reorder in the hierarchy | usdview's prim tree | Middle-drag a prim, or the selection, onto its new parent. Drop on the top or bottom edge of a row to place it before or after that prim, under the same parent; the order is written as `primOrder` in the edit target, and a warning says when a stronger layer's `primOrder` hides it. Drop on the root row or below the last row to move it to the root. ++esc++ cancels; one undo puts everything back. **Show ▸ Respect primOrder**, on by default, orders the tree by `primOrder`; off shows the order the prims were authored in. |
| Avar Editor | **RigExec ▸ General Editors ▸ Avar Editor** | Every animation channel on the selected control, as sliders and fields. |
| [Graph editor](../specs/graph-editor.md) | **RigExec ▸ Animation Editors ▸ Graph Editor** | Animation curves of the selected channels. |
| [Animation layers](anim-layers.md) | **RigExec ▸ Animation Editors ▸ Animation Layers** | Key on blended layers: mute, solo, lock, replace or combine, influence. |
| [View cube](../specs/view-cube.md) | **RigExec ▸ Viewport ▸ View Cube** | Orbit to a named view, and back home. |
| Volume weights | **RigExec ▸ Animation Editors ▸ Volume Weight Editor** | Shape procedural weight fields. See [volume weights](../specs/volume-weights.md). |

## Reviewing

| Tool | Where | What it is for |
|---|---|---|
| [Keys on the timeline](timeline.md#keys) | The time slider, with a keyed selection | See the selection's keys as red marks; middle-drag one to another frame, or Shift-drag a span and move or clone its keys. |
| [Onion skin](onion-skin.md) | **RigExec ▸ Viewport ▸ Onion Skin** | Ghosts of the rig's geometry at the frames before and after the current one, and motion trails of the selected controls. |
| [Frame range](timeline.md#frame-range) | The outer fields of the timeline | Set the stage's start and end frames; usdview's slider follows. |
| [Playblast](timeline.md#playblast) | **Playblast** beside **Play** | Render the viewport to an image sequence or a movie, with Maya's playblast options. |

## Inspecting

| Tool | Where | What it is for |
|---|---|---|
| Layer Stack and Layer Opinions | **RigExec ▸ General Editors** | Which layer an opinion comes from, and which one an edit lands in. |
| Execution Stack | **RigExec ▸ General Editors ▸ Execution Stack** | The evaluated movers on a prim, in order. |
| Deformer Toggles | **RigExec ▸ General Editors ▸ Deformer Toggles** | Switch deformers on and off to see what each contributes. |
| Profiler | **RigExec ▸ General Editors ▸ Profiler** | Where a frame's time goes, and how many threads it ran on. |
| Cache Strip | **RigExec ▸ General Editors ▸ Cache Strip** | Which frames are warm in the cache. See [frame cache warming](../concepts/frame-cache-warming.md). |
| [AI Assistant](ai-assistant.md) | **RigExec ▸ General Editors ▸ AI Assistant** | Ask about the stage and its rigs, or ask for a pose or a change. |
