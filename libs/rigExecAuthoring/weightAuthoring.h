// Edits to what a mover weights: the tree of weight objects its
// rigExec:weightObject binds, and a skin mover's joint weights.
//
// A mover binds one weight object, or a RigExecCombineWeight that folds an
// ordered list of others. Every object in the tree weights the mover's own
// target, the points property rigExec:moves names. Objects an edit makes go in
// a Scope named Weights under the rig root.
//
// Every edit authors at the stage's edit target. Each throws
// std::invalid_argument for a request it refuses and std::runtime_error when
// authoring fails, with the reason in what(); the stage is then as it was.
// Values are read and written at the default time. Nothing here compiles or
// evaluates a rig.
#ifndef RIGEXEC_AUTHORING_WEIGHT_AUTHORING_H
#define RIGEXEC_AUTHORING_WEIGHT_AUTHORING_H

#include "rigExecMath/skinTable.h"

#include "pxr/base/gf/vec3d.h"
#include "pxr/base/vt/array.h"
#include "pxr/pxr.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usd/timeCode.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

enum class RigExecWeightKind {
    Static,
    Sphere,
    Plane,
    Curve,
    Dynamic,
    Combine,
    Other
};

/// What can be edited on a weight object; bits of RigExecWeightNode::flags.
enum RigExecWeightFlag : uint32_t {
    /// Not inside an instance.
    RigExecWeightEditable = 1u << 0,
    /// A sphere, plane or curve.
    RigExecWeightVolume = 1u << 1,
    /// Has a strength and an invert that nothing animates or drives.
    RigExecWeightStrength = 1u << 2,
    /// Has a falloff that nothing animates or drives.
    RigExecWeightFalloff = 1u << 3,
    /// Holds one value per point.
    RigExecWeightField = 1u << 4
};

struct RigExecWeightNode {
    SdfPath path;
    /// The index of the object that reads this one, or -1 for the root.
    int parent = -1;
    int depth = 0;
    RigExecWeightKind kind = RigExecWeightKind::Other;
    uint32_t flags = 0;
    /// A combine's mode, a volume's falloff profile, or a static weight's
    /// representation.
    std::string mode;
    std::string display;
    double strength = 1.0;
    double invert = 0.0;
    double falloffMin = 0.0;
    double falloffMax = 1.0;
    /// A sphere's or curve's scale; a plane's extents and its axis, 0 to 2.
    GfVec3d shape = GfVec3d(1.0);
    size_t valueCount = 0;
};

/// The mover's weight objects, the root first and each combine's inputs after
/// it. An object bound twice is listed twice.
std::vector<RigExecWeightNode>
RigExecReadWeightTree(const UsdStagePtr &stage, const SdfPath &mover,
                      UsdTimeCode time = UsdTimeCode::Default());

/// The property the mover's weights are over, what rigExec:moves names first,
/// or empty.
SdfPath RigExecFindWeightTarget(const UsdStagePtr &stage, const SdfPath &mover);

/// A RigExecStaticWeight's value on each of \p pointCount points, whatever its
/// representation. Refused when its values do not fit that many points.
std::vector<float> RigExecReadStaticWeight(const UsdStagePtr &stage,
                                           const SdfPath &weight,
                                           size_t pointCount);

enum class RigExecWeightOp {
    /// A new object named by text, painted, sphere or plane, after the node:
    /// in the node's combine, or in a new one over the object that stood
    /// alone. It leaves the weight as it is until it is edited: it starts at
    /// 1 in a multiply or minimum, at 0.5 in an overlay and at 0 in the rest,
    /// a volume by its strength. Nothing leaves an average as it is, so there
    /// it goes in a new multiply over the average.
    Add = 0,
    /// Puts the node in a combine of its own.
    Wrap = 1,
    /// Puts a combine's inputs in its place.
    Unwrap = 2,
    /// Unbinds the node, and removes the objects nothing binds any more.
    Remove = 3,
    /// text: multiply, add, subtract, max, min, average or overlay.
    Mode = 4,
    /// values: one number.
    Strength = 5,
    Invert = 6,
    /// values: where a volume's falloff starts and ends.
    Falloff = 7,
    /// values: a static weight's value at each point. It becomes dense, but a
    /// wire's sparse weight stays one: see RigExecApplyWeightEdit.
    Values = 8,
    /// values: pairs of point and weight, then the weight of the rest.
    SparseValues = 9,
    /// Computes the bind coordinates of the mover, a wire, again, from its mesh
    /// and curve at rest: for a wire whose coordinates do not fit its weight.
    /// It needs no node.
    Bind = 10
};

struct RigExecWeightEdit {
    RigExecWeightOp op = RigExecWeightOp::Add;
    std::string text;
    std::vector<double> values;
    /// The points the mover weights, and where they are in the rig's asset
    /// space: a new volume starts around them.
    size_t pointCount = 0;
    GfVec3d center = GfVec3d(0.0);
    double radius = 1.0;
};

/// The prims RigExecApplyWeightEdit writes for this edit at most, none inside
/// another: what a caller that undoes it by itself has to keep.
SdfPathVector RigExecWeightEditPrims(const UsdStagePtr &stage,
                                     const SdfPath &rig, const SdfPath &mover,
                                     const SdfPath &node,
                                     const RigExecWeightEdit &edit);

/// Makes one edit to \p node, an object of \p mover's tree. An Add takes an
/// empty \p node, for the end of the tree's outermost combine.
///
/// New values at points a wire's sparse weight lists change its values alone.
/// The first at another point makes it list every point of the mesh, those the
/// edit leaves out with the weight they had. A wire that has a bind coordinate
/// for each listed point and for no other gets one for every point in the same
/// change, from the mesh and curve at rest, and so it does when its weight is
/// another object after the edit; the coordinates it has stay as they are.
void RigExecApplyWeightEdit(const UsdStagePtr &stage, const SdfPath &rig,
                            const SdfPath &mover, const SdfPath &node,
                            const RigExecWeightEdit &edit);

/// The joint weights of a RigExecSkinMover or RigExecLayeredSkinMover:
/// elementSize influences a point, each an index into rigExec:influences and
/// its weight.
struct RigExecSkinWeights {
    VtIntArray indices;
    VtFloatArray weights;
    int elementSize = 1;
};

/// The joint weights of \p mover, empty when it has none. Refused when the
/// arrays do not fit each other.
RigExecSkinWeights RigExecReadSkinWeights(const UsdStagePtr &stage,
                                          const SdfPath &mover);

/// Writes a whole table, such as a brush's, in one change block. An evaluator
/// takes that as a change of values: it does not build the rig again. Refused
/// for a weight or influence that cannot be, unless the point has it already:
/// a rig with one bad point can still be edited at the others.
void RigExecWriteSkinWeights(const UsdStagePtr &stage, const SdfPath &mover,
                             const RigExecSkinWeights &weights);

/// The same table as the brushes and rigExecMath/weightOps.h edit it, with
/// nothing locked: locks are not stored on the stage. Refused when a row names
/// an influence the mover does not have.
RigExecSkinTable RigExecReadSkinTable(const UsdStagePtr &stage,
                                      const SdfPath &mover);

/// RigExecWriteSkinWeights for such a table. However many influences an
/// operation changed, a listener hears of one change of values. Taking an
/// influence's weights away leaves it in rigExec:influences: dropping it would
/// renumber every index and build the rig again.
void RigExecWriteSkinTable(const UsdStagePtr &stage, const SdfPath &mover,
                           const RigExecSkinTable &table);

/// One joint's hold on a point.
struct RigExecPointInfluence {
    /// The index in rigExec:influences, and what it names.
    int influence = 0;
    SdfPath joint;
    float weight = 0.0f;
};

/// The joints that hold \p point of \p mover's mesh, heaviest first.
std::vector<RigExecPointInfluence>
RigExecFindPointInfluences(const UsdStagePtr &stage, const SdfPath &mover,
                           int point);

/// The weight one influence is to have on each of some points.
struct RigExecSkinEdit {
    int influence = 0;
    std::vector<int> points;
    std::vector<float> weights;
    /// Scales a point's other influences so its weights sum to one. Where it
    /// has no other, this one takes it whole.
    bool normalize = true;
    /// The mesh's points: a mover with no weights yet gets an empty row each.
    size_t pointCount = 0;
};

/// Edits \p mover's joint weights. An influence new to a point takes a slot
/// whose weight is zero; when some point has none left, every row grows by
/// one.
void RigExecApplySkinEdit(const UsdStagePtr &stage, const SdfPath &mover,
                          const RigExecSkinEdit &edit);

} // namespace rigExec

#endif // RIGEXEC_AUTHORING_WEIGHT_AUTHORING_H
