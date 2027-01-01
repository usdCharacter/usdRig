---
title: Sculpt and weight brushes
summary: Sculpt points and paint weights from any host with the USD-free brushes in rigExecMath, then author the result yourself.
order: 75
---

`rigExecMathKernels` holds the brushes a host needs to sculpt a mesh, shape
offsets from it, or paint weight fields and skin weights. They know nothing
of USD: a host hands them arrays, draws what changes while the pointer
moves, and authors the outcome in its own way when the stroke ends.

## The pieces

| Header | What it holds |
| --- | --- |
| `sculptTopology.h` | A mesh's connectivity, built once and shared |
| `sculptSurface.h` | The mesh being edited: points, mask, and an index for rays, radii and distance along the surface |
| `sculptMirrorMap.h` | Which point answers which across a plane, from rest points |
| `sculptBrush.h` | The brush tip, pointer samples and the stroke report |
| `pointStroke.h` | Brushes that move points |
| `weightStroke.h` | Brushes that paint a field, or one or several influences of a skin |
| `skinTable.h` | Skin weights as UsdSkel lays them out, and the rules every edit keeps |
| `weightOps.h` | Flood, mirror, prune, normalise, limit, hammer and set, over a whole mesh; remove, copy, paste and more for a group of influences |
| `strokeRecord.h` | A stroke as text, to replay |

## A stroke

```cpp
auto topology = RigExecSculptTopology::Create(
    pointCount, faceCounts, faceCount, faceIndices, indexCount, &error);
RigExecSculptSurface surface(topology, points);   // keep one per mesh
RigExecPointStroke stroke;                        // keep one, reuse it

RigExecSculptHit hit = surface.Raycast(ray);
RigExecPointStrokeInputs inputs;
inputs.mirror = RigExecSculptMirrorMap::Build(restPoints, pointCount);
stroke.Begin(&surface, RigExecMakePointBrush(RigExecPointBrushKind::Draw, radius),
             inputs, &error);
RigExecSculptChange change = stroke.Dab(samples, count);  // draw these
RigExecSculptDeltas deltas = stroke.End();                // author these
```

`Dab` takes every sample that arrived since the last call. The brush lays
its own dabs along the path, `spacing` radii apart, or `dabsPerSecond` by
time, so a stroke comes out the same at 60 events a second and at 240.
`Cancel` puts every point back to the bit.

Spans in an answer point into the stroke and last until its next call. A
surface and its strokes belong to one thread at a time; the topology and
the mirror map never change and may be shared. Nothing outside them is
touched, so a stroke can run while another thread evaluates or authors.

## Point brushes

| Brushes | What they do |
| --- | --- |
| Grab, Elastic Grab, Thumb, Twist, Scale | Hold the points under the first sample and follow the pointer |
| Snake Hook, Nudge | Carry points along the path |
| Draw, Layer, Clay, Inflate, Blob | Build up; inverted, cut in |
| Crease, Pinch | Draw points together |
| Flatten, Fill, Scrape | Press toward the average plane |
| Smooth, Relax, Sharpen | Even out the shape, even out the points, heighten detail |
| Erase, Smooth and Amplify Delta | Work on the offset from `inputs.base` |
| Clone | Copy `inputs.source` |
| Mask, Unmask, Smooth Mask | Paint what every other brush leaves alone |

`RigExecGetPointBrushInfo` says which inputs a brush needs and whether later
samples carry the pointer on or follow the surface.

`distance` chooses what "within the radius" means. `Surface` measures along
the mesh, so a brush on one lip leaves the other alone. `Connected` is
straight distance over joined points, and cheaper. `Volume` takes everything
in the ball and is the cheapest.

A brush smaller than the faces under it still works: when no point is within
the radius, the dab takes the nearest corner of the face it is on, at full
influence. Flatten, fill and scrape (without `planeOffset`) and the weight
kind `Average` compare a point with the others under the dab, so on a single
point they change nothing.

## Weights

A `RigExecSkinTable` is UsdSkel's `jointIndices` and `jointWeights`. Every
edit keeps its rules: a locked influence keeps its weight to the bit, the
rest share what the locks leave of 1, and an influence that nothing else can
take over from keeps the point whole. A new influence in a full row takes the
place of the smallest unlocked weight; `RigExecSetSkinWeights` lengthens the
rows instead.

A stroke is one even coat however often it crosses itself, unless
`accumulate` is set. `End` also gives the old weights, for undo.

## Several influences

`Begin` takes a list of influences and paints them as one. Add, Subtract,
Replace, Scale and Gradient change the total they have on a point. The
members share it as they stood there when the stroke began, and evenly where
none had any; the influences outside the group give or take the rest. A locked
member counts toward the total and keeps its weight. In a row with too few
pairs for an even share, the first in the list get in. Smooth, Sharpen and
Average act on each member once `allInfluences` is off; by default they act on
every unlocked influence, whichever are painted.

`weightOps.h` has whole-mesh operations for such a group:

| Operation | What it does |
| --- | --- |
| `RigExecRemoveInfluences` | Gives their weight to the unlocked others on each point, or takes in what the points around it hold |
| `RigExecPruneInfluences` | Drops their weights below a threshold |
| `RigExecSmoothInfluences` | Evens out each |
| `RigExecMirrorInfluences` | Copies each to its partner, from the side it is on |
| `RigExecCopyInfluences`, `RigExecPasteInfluences` | Carry weights to the same or other influences; onto a different number, the total is shared |
| `RigExecInfluencesAt`, `RigExecInfluencesBeside` | Which influences hold some points, and which share points with the group |

Each does what it can. `RigExecGroupReport` says what became of every
influence (changed, unchanged, locked, or no other side), gives the changed
rows as they are and as they were, and lists the points that were stuck.

Removing takes the weights only. The joint stays in the mover's
`rigExec:influences` and holds nothing, so the edit is one change of values and
the rig is not built again; dropping the joint would renumber every index.
`RigExecReadSkinTable` and `RigExecWriteSkinTable` (`weightAuthoring.h`) carry
a table from and to the stage.

An operation keeps nothing between calls, so any thread may run one, one at a
time for a table. None changes `elementSize`.

## Symmetry

The mirror map pairs points by where they rest, so it holds in any pose or
shape. Points on the seam take the mean of the two sides. A skin stroke needs
`mirrorInfluence` too, the influence on the other side of each.
`RigExecPairInfluences` works it out from where the influences rest, and from
names that differ only in l and r or left and right where several rest in one
place. It marks an influence without a partner with -1. Both a skin stroke and
`RigExecMirrorWeights` refuse that: decide what such an influence mirrors to,
itself for example, before passing the list on. With several influences, one
without a partner paints its own side only, and `RigExecMirrorInfluences`
passes over it and says so.

## Threads, memory and time

Pass the surface a `RigExecRangeRunner` to spread the larger loops, or none
to stay on the calling thread; `RigExecMakeRangeRunner`
(`rigExec/api/taskRanges.h`) makes one from a `RigExecTaskSystem`. Results
are the same to the bit either way. A stroke allocates nothing once it has
run at its size. `Bytes()` on each piece says what it holds.

Give `Dab` all the samples of a frame at once: the dabs they lay then share
the work of bringing the surface's index up to date.

`benchSculptBrushes` times all of this on meshes of 10 thousand to a million
points.

## When something looks wrong

`Report()` says how many points a stroke reached and changed, how many a mask
or a lock held back, how many skin rows do not sum to 1, and the time spent.

Set `inputs.record` to keep a stroke. `RigExecWriteStrokeRecord` makes text of
it, `RigExecReplayStroke` plays it again to the same bits on the same mesh,
and `benchSculptBrushes stroke.txt` times it. The Shape Editor in usdview
[saves and replays](posed-shapes.md#a-stroke-as-a-file) strokes made on a rig.

## From Python

`rigexec.sculpt` is the same thing for scripts. Arrays may be numpy or Vt,
answers are numpy, and names are strings:

```python
from rigexec import sculpt

topology = sculpt.Topology(len(points), counts, indices)
surface = sculpt.Surface(topology, points, threads=4)
stroke = sculpt.PointStroke()
stroke.begin(surface, sculpt.PointBrush("smooth", 0.3, strength=0.8),
             mirror=sculpt.MirrorMap(points))
stroke.dab([sculpt.Sample(p, normal=n) for p, n in path])
changed, deltas = stroke.end()
```

A weight stroke paints a float32 numpy array or a `sculpt.SkinTable` in
place. `examples/python/sculpt_mesh.py` does all of it and writes a layer.
