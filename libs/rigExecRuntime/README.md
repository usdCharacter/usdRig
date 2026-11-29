# Runtime pose evaluation

The runtime reads binary program tables without linking USD. Pose evaluation
is divided by responsibility:

| File | Responsibility |
| --- | --- |
| `pose.cpp` | Scratch allocation, input prologue, ladder composition |
| `poseSteps.cpp` | Step dispatch, commit deltas, propagation |
| `poseSolvers.cpp` | FK, two-bone IK, spline IK, ribbon, twist solvers |
| `poseConstraints.cpp` | Constraint sources, constraint kernels, single-chain IK |
| `rbfSolver.h` | Radial-basis interpolation from solved wire tables |
| `poseMath.cpp` | Frame decomposition and blending shared by pose operations |

`poseInternal.h` contains private scratch types and phase interfaces. Keep
kernel implementations in their `.cpp` files, except `rbfSolver.h`, which the
op library shares, and retain the baked path's
floating-point operation order and precision. Interpolation consumes the
already-solved weights; regularization and matrix inversion belong to baking.

The runtime pose and binary round-trip tests compare these results against the
baked evaluator. Run the repository's build helper to build and run CTest.

Every step a file holds is an op step -- an op node, an op chain's head,
one of its range steps, or a point chain's tail -- or, for a point chain with
no revision (only derived targets), its ChainInputs and ChainStatus. `opNodes.cpp` runs them over
the op registry the host passes at `Open`. `geometry.cpp` is the point
chains' host side: the head's base prologue, the revision and derived
lookups its op members read (inputs, settings, Delta Mush, lattice, wire
and surface settings through their movers' path reads and leaf sites), the
group stores, and the tail's joins and published points. Every evaluation
starts from the incoming geometry; playback does not depend on frame
history.

Format 21 also adds affine frame expressions (copy, mapped, skin influence,
armature parent, bone and constraint frames) to the provider program. The
runtime runs them through `rigExecMath/affineFrameKernel.h`, the definition
native evaluation instantiates over Gf, over its own math mirror
(`rigExecMath/affineMath.h`).

Plugin movers use revision opcode 16 and run as op chain members like any
other op node: their op libraries come from the registry the host passes at
`Open` ([op plugins](../../docs/concepts/external-movers.md#build-an-op-plugin)).

Playback runs the steps in index order, source steps first, and never reads
their edges. `Open` therefore refuses a file whose step graph that order does
not satisfy: a predecessor at or after its step, predecessor and successor
lists that disagree, or a source step that depends on a step outside the
source pass. It also refuses a read of a slot that no step running before
the reader writes, except in the domains a run fills before any step (avars,
property-chain results, chain bases and solver points), and a cluster graph
that is not an acyclic quotient of the step graph. The retired `Snapshots`
domain is refused outright, ahead of every rule about what a step of a given
kind reads or writes, and a kind ordinal the schema does not name is refused. The rules live in
`rigExecBinary/stepGraph.h`, which the FlatBuffer validator shares.

Array inputs (`int[]`, `float[]`, `double[]`, `float2[]` and `float3[]`
attributes the file lists) are set with `SetInputArray` and read back with
`GetInputArrayAt`. The reader copies the elements; a set keeps the default's
element count. An authored set reaches every read of the attribute, the
Default-time ones included. `SetSampledInputArrayAt` takes a stage's own
value at a sampled time, of any count: only the reads at the evaluation time
take it, and each reader judges the count as the evaluators do. Topology is
the exception: a skin's joint indices, a mesh's face counts and indices, a
curve's order and knots and a sparse blend shape's offsets and point indices
are compiled rig state, which a reader never recompiles, so a sampled set of
another count is refused with the reason. A chain's base points and
admitted weight-oracle points read through such inputs. Structural painted arrays and excluded point reads
keep private storage slots, inaccessible to the public input APIs; `ResetInput` returns each to the
file's value. The input sampler samples the animated array inputs the file reads at
the evaluation time.
