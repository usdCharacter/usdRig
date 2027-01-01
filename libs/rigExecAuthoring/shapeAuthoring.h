// Edits to the blend shapes of a mesh: shapes, in-betweens and their offsets.
//
// A shape is one RigExecBlendInput of a RigExecBlendShapeMover, with one
// RigExecBlendSample per activation. A sample made here keeps its offsets in a
// UsdSkelBlendShape child, for the points that move only. A sample that names
// a dense target points property is edited in place too.
//
// Every edit authors at the stage's edit target and nowhere else. Each throws
// std::invalid_argument for a request it refuses and std::runtime_error when
// authoring fails, with the reason in what(); the stage is then as it was. An
// edit that a stronger layer would hide is refused. Offsets are read and
// written at the default time; animated or connected ones are refused. An
// offset edit is one change block. Nothing here compiles or evaluates a rig.
#ifndef RIGEXEC_AUTHORING_SHAPE_AUTHORING_H
#define RIGEXEC_AUTHORING_SHAPE_AUTHORING_H

#include "pxr/base/gf/vec3f.h"
#include "pxr/pxr.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/stage.h"

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

/// What an edit of several shapes or samples did with one of them.
struct RigExecShapeEdit {
    SdfPath path;
    /// Why it was left as it was; empty when it was done.
    std::string reason;
    /// How many points the sample moves after the edit.
    size_t points = 0;
    /// The one before it that names the same offsets, or empty. Their edit is
    /// this one's too, and was made once.
    SdfPath shared;
    /// The shape a duplicate made.
    SdfPath made;
    /// Mirroring: the points whose offset has nowhere to go.
    std::vector<int> unmatched;

    bool IsDone() const
    {
        return reason.empty();
    }
};

/// Offsets on some points of a mesh, parallel arrays. Points need no order
/// and must not repeat.
struct RigExecShapeDeltas {
    std::vector<int> indices;
    std::vector<GfVec3f> offsets;
};

/// One sample of a shape, as authored.
struct RigExecShapeSampleInfo {
    SdfPath path;
    float activation = 1.0f;
    /// Whether the sample names target points and not a UsdSkelBlendShape.
    bool dense = false;
    /// The UsdSkelBlendShape prim, or the target points property.
    SdfPath source;
};

/// One shape, as authored.
struct RigExecShapeInfo {
    SdfPath path;
    /// The weight's own value at the default time, before any connection or
    /// combination: the evaluated weight comes from the rig's pose.
    float weight = 0.0f;
    /// What inputs:weight connects to, or empty.
    SdfPath weightSource;
    /// The RigExecPoseInterpolator whose pose that is, or empty.
    SdfPath interpolator;
    /// False for a shape that RigExecSetShapesOn turned off.
    bool on = true;
    /// The shapes RigExecCombineShapes drives the weight from.
    SdfPathVector combinedShapes;
    /// In activation order.
    std::vector<RigExecShapeSampleInfo> samples;
};

/// The shapes of \p mover in rigExec:blendInputs order, then those that are
/// turned off in the order of the mover's children. Walks the rig once.
std::vector<RigExecShapeInfo> RigExecListShapes(const UsdStagePtr &stage,
                                                const SdfPath &mover);

/// The blend-shape mover that runs first on \p mesh under \p rig, or empty.
SdfPath RigExecFindBlendShapeMover(const UsdStagePtr &stage, const SdfPath &rig,
                                   const SdfPath &mesh);

/// The blend-shape mover of \p mesh, made when it has none. A new mover runs
/// before the mesh's other movers, skinning included, so its offsets are on
/// the undeformed mesh and later movers carry them. It becomes the last
/// sibling of the mover that ran first (siblings run last to first), a child
/// of that mover where a stronger layer orders the siblings, or the only
/// mover of a new chain. \p name is made unique.
SdfPath RigExecEnsureBlendShapeMover(const UsdStagePtr &stage,
                                     const SdfPath &rig, const SdfPath &mesh,
                                     const std::string &name = "Shapes");

/// Adds a shape with weight 0 and one empty sample at activation 1.
SdfPath RigExecCreateShape(const UsdStagePtr &stage, const SdfPath &mover,
                           const std::string &name);

/// Renames a shape and everything that points at it. Refused when a layer
/// other than the edit target's defines the shape or points at it.
SdfPath RigExecRenameShape(const UsdStagePtr &stage, const SdfPath &shape,
                           const std::string &name);

/// Copies the samples of a shape, sparse, into a new shape of the same mover
/// with weight 0 and nothing driving it.
SdfPath RigExecDuplicateShape(const UsdStagePtr &stage, const SdfPath &shape,
                              const std::string &name);

/// Removes a shape, or deactivates it where another layer defines it. Refused
/// while something else reads it.
void RigExecRemoveShape(const UsdStagePtr &stage, const SdfPath &shape);

/// Removes shapes and samples in one change of the stage, in whatever order
/// lets them go: a combination and the shapes it reads may both be named. The
/// ones that something left behind reads stay, with the reason.
std::vector<RigExecShapeEdit> RigExecRemoveShapes(const UsdStagePtr &stage,
                                                  const SdfPathVector &paths);

/// Duplicates each shape under the name beside it, in one change of the stage.
std::vector<RigExecShapeEdit> RigExecDuplicateShapes(
    const UsdStagePtr &stage,
    const std::vector<std::pair<SdfPath, std::string>> &shapes);

/// Turns shapes off, or on again, in one change of the stage: a shape that is
/// off stays where it is with its offsets and what drives its weight, and its
/// mover's rigExec:blendInputs no longer names it. Combinations that read its
/// weight go on. The rig compiles again; RigExecMuteShapes only looks.
std::vector<RigExecShapeEdit> RigExecSetShapesOn(const UsdStagePtr &stage,
                                                 const SdfPathVector &shapes,
                                                 bool on);

/// Adds a sample that holds what the shape already is at \p activation, so no
/// weight looks different until it is edited. An empty \p name gets one from
/// the activation.
SdfPath RigExecAddInBetween(const UsdStagePtr &stage, const SdfPath &shape,
                            float activation,
                            const std::string &name = std::string());

/// Removes one sample. Refused for the only sample of a shape.
void RigExecRemoveInBetween(const UsdStagePtr &stage, const SdfPath &sample);

/// The offsets of a sample in point order. A dense sample's are its target
/// points less the mesh's, where the two differ.
RigExecShapeDeltas RigExecReadShapeDeltas(const UsdStagePtr &stage,
                                          const SdfPath &sample);

/// Each edit below returns how many points the sample then moves. A
/// UsdSkelBlendShape or target points property that several samples name
/// changes for all of them.
///
/// The ones that take several samples edit all of them in one change of the
/// stage, and answer for each in the order given. One that cannot be edited is
/// left as it was, with the reason, and the rest are done; when none can,
/// nothing is authored. Offsets that several of the samples share are edited
/// once. Every sample is read before any is written, so the order does not
/// matter. They throw only for a request that is wrong for all of them.

/// Adds \p deltas to the sample's.
size_t RigExecAddShapeDeltas(const UsdStagePtr &stage, const SdfPath &sample,
                             const RigExecShapeDeltas &deltas);
/// Adds the same \p deltas to each sample's: a sculpt on several shapes.
std::vector<RigExecShapeEdit>
RigExecAddShapeDeltas(const UsdStagePtr &stage, const SdfPathVector &samples,
                      const RigExecShapeDeltas &deltas);
/// Adds to each sample its own, parallel to \p samples. Samples that share
/// their offsets have to be given the same.
std::vector<RigExecShapeEdit>
RigExecAddShapeDeltas(const UsdStagePtr &stage, const SdfPathVector &samples,
                      const std::vector<RigExecShapeDeltas> &deltas);

/// Sets the offsets of the points in \p deltas. With \p wholeShape every other
/// point loses its offset.
size_t RigExecReplaceShapeDeltas(const UsdStagePtr &stage,
                                 const SdfPath &sample,
                                 const RigExecShapeDeltas &deltas,
                                 bool wholeShape = false);
/// The same for each sample with its own \p deltas.
std::vector<RigExecShapeEdit> RigExecReplaceShapeDeltas(
    const UsdStagePtr &stage, const SdfPathVector &samples,
    const std::vector<RigExecShapeDeltas> &deltas, bool wholeShape = false);

/// Takes \p points back toward the mesh. \p amounts, parallel to \p points
/// when not empty, says how far: 1 removes the offset, 0 leaves it.
size_t RigExecEraseShapeDeltas(const UsdStagePtr &stage, const SdfPath &sample,
                               const std::vector<int> &points,
                               const std::vector<float> &amounts = {});
std::vector<RigExecShapeEdit>
RigExecEraseShapeDeltas(const UsdStagePtr &stage, const SdfPathVector &samples,
                        const std::vector<int> &points,
                        const std::vector<float> &amounts = {});

/// Multiplies the offsets of \p points, or of every point when empty. 0 clears
/// them.
size_t RigExecScaleShapeDeltas(const UsdStagePtr &stage, const SdfPath &sample,
                               float factor,
                               const std::vector<int> &points = {});
std::vector<RigExecShapeEdit>
RigExecScaleShapeDeltas(const UsdStagePtr &stage, const SdfPathVector &samples,
                        float factor, const std::vector<int> &points = {});

enum class RigExecShapeMirror {
    /// Each source point gives its opposite its reflected offset.
    Mirror,
    /// Opposite points swap reflected offsets, over the whole shape.
    Flip,
};

/// Reflects offsets across the plane normal to \p axis (0, 1 or 2).
/// \p pointMap holds each point's opposite: itself on the center line, -1 for
/// none, and paired both ways. \p sources is the side Mirror copies from.
/// A center line point loses its offset along the axis when a shape is
/// mirrored onto itself, whose two sides meet there.
/// The result goes to \p to, another sample such as the other side's shape,
/// when it is not empty; \p sample then stays as it is, and a center line
/// point keeps its offset, reflected. \p unmatched gets the
/// points whose offset has nowhere to go for want of an opposite.
size_t RigExecMirrorShapeDeltas(const UsdStagePtr &stage, const SdfPath &sample,
                                const std::vector<int> &pointMap, int axis,
                                RigExecShapeMirror mode,
                                const std::vector<int> &sources = {},
                                const SdfPath &to = SdfPath(),
                                std::vector<int> *unmatched = nullptr);
/// A sample to reflect, and the one the result goes to, or empty for itself.
struct RigExecShapeMirrorPair {
    SdfPath sample, to;
};
/// Mirrors each pair. A shape and its other side may both be there: each then
/// gets what the other had. The answer's path is the pair's sample.
std::vector<RigExecShapeEdit> RigExecMirrorShapeDeltas(
    const UsdStagePtr &stage, const std::vector<RigExecShapeMirrorPair> &pairs,
    const std::vector<int> &pointMap, int axis, RigExecShapeMirror mode,
    const std::vector<int> &sources = {});

/// Copies the offsets of \p points, or of every point when empty, from one
/// sample to another; \p add adds them to what stands there. Both meshes must
/// have the same number of points.
size_t RigExecCopyShapeDeltas(const UsdStagePtr &stage, const SdfPath &from,
                              const SdfPath &to, bool add = false,
                              const std::vector<int> &points = {});

/// Drops the offsets no longer than \p tolerance.
size_t RigExecPruneShapeDeltas(const UsdStagePtr &stage, const SdfPath &sample,
                               float tolerance);
std::vector<RigExecShapeEdit>
RigExecPruneShapeDeltas(const UsdStagePtr &stage, const SdfPathVector &samples,
                        float tolerance);

/// Gives a dense sample its offsets as a UsdSkelBlendShape, without those no
/// longer than \p tolerance. The target points it named stay as they are.
size_t RigExecMakeShapeSparse(const UsdStagePtr &stage, const SdfPath &sample,
                              float tolerance = 0.0f);

/// Connects a shape's weight to \p source, a RigExecPose's outputs:weight or
/// another float property, in place of any combination. An empty path leaves
/// the weight at its own value.
void RigExecDriveShape(const UsdStagePtr &stage, const SdfPath &shape,
                       const SdfPath &source);

enum class RigExecShapeCombine {
    /// The weights multiplied together.
    Product,
    /// The smallest of the weights.
    Minimum,
};

/// Drives a shape's weight from the weights of two or more other shapes, with
/// one RigExecFloatMathMover each on this shape's inputs:weight.
void RigExecCombineShapes(const UsdStagePtr &stage, const SdfPath &shape,
                          const SdfPathVector &shapes,
                          RigExecShapeCombine mode);

} // namespace rigExec

#endif // RIGEXEC_AUTHORING_SHAPE_AUTHORING_H
