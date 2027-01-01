#ifndef RIGEXEC_INTERNAL_BAKED_REPINS_H
#define RIGEXEC_INTERNAL_BAKED_REPINS_H

/// Painted arrays a program captured at Build and a value edit replaces in
/// place: a skin's joint weights, indices and element size, a sparse blend
/// shape's offsets and point indices, a dense one's target points, a static
/// weight's values and, for wires, the points it lists. The steps stand and gain at
/// most the reads of influences new to a vertex group; an edit that would
/// need other steps is not taken and rebuilds.

#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/patchedArray.h"
#include "rigExecOps/deform/blendShapeOp.h"

#include "pxr/usd/usd/notice.h"

#include <set>
#include <vector>

namespace rigExec {

/// One decided replacement: whose arrays, and what they become.
struct RigExecBakedRepin {
    RigExecBakedPinnedValue owner;
    pxr::VtFloatArray weights;
    /// Whether some were below zero by rounding (RigExecRoundSkinWeights).
    bool rounded = false;
    pxr::VtIntArray indices;
    int elementSize = 1;
    /// The influences a skin's vertex groups read from now on, as (group,
    /// influence).
    std::vector<std::pair<int, int>> influences;
    /// With \a byRows, the points whose rows are not a skin's standing ones,
    /// ascending; without, nobody has looked.
    std::vector<int> rows;
    bool byRows = false;
    /// A sparse blend sample's, or a dense one's \a points.
    std::shared_ptr<const RigExecBlendSampleLayout> layout;
    pxr::VtVec3fArray points;
};

/// The arrays of the skins edited a few rows at a time, so that the next edit
/// writes its rows alone. A program's own: no clone has them.
struct RigExecBakedPatchedSkins {
    /// A mover's arrays as they are held (bakedHeldEdits.h).
    struct Skin {
        /// The stage's arrays at edit serial \a stageSerial.
        pxr::VtFloatArray stageWeights;
        pxr::VtIntArray stageIndices;
        uint64_t stageSerial = 0;
        int elementSize = 1;
        /// The points edits stand at, ascending: every other row of the
        /// arrays is the stage's.
        std::vector<int> rows;
        RigExecPatchedArray<float> weights;
        RigExecPatchedArray<int> indices;
    };
    std::map<pxr::SdfPath, Skin> skins;
    /// The indices the op reads (RigExecBakedSkinGroupIndices), by node.
    std::map<RigExecNodeId, RigExecPatchedArray<int>> local;
};

/// Files, once the steps are in canonical order, every property whose
/// captured value an edit can replace under its owners
/// (RigExecBakedProgramImpl::pinnedValues).
void RigExecBakedIndexPinnedValues(RigExecBakedProgramImpl *program);

/// The replacements \p notice asks for, writing nothing: the pinned
/// properties it names, all or none, in \p taken, and what they become in
/// \p repins when it is not null. False when it names none, or one whose new
/// value needs a rebuild: an array of the wrong size, an influence computed
/// from the vertex group that would read it, a value the ops refuse, a connection or
/// animation.
bool RigExecBakedDecideRepins(const RigExecBakedProgramImpl &program,
                              const pxr::UsdNotice::ObjectsChanged &notice,
                              std::set<pxr::SdfPath> *taken,
                              std::vector<RigExecBakedRepin> *repins);

/// Whether every vertex group a weight of static weight object \p object
/// reaches with \p values, for a sparse one at \p indices, is written by all
/// that weigh by it: a revision over a sparse weight writes the groups it
/// reached at Build alone.
bool RigExecBakedWeightsReach(const RigExecBakedProgramImpl &program,
                              int object, const float *values, size_t count,
                              const int *indices);

/// Whether the skin \p repin names can have the weights, indices and element
/// size it holds, put as they are; its influences are filled in, and indices
/// that are the ones standing become those. False where a rebuild is needed.
bool RigExecBakedJudgeSkin(const RigExecBakedProgramImpl &program,
                           RigExecBakedRepin *repin);

/// Whether the skin \p repin names can follow \p indices, a row of its
/// element size for each of \p points, ascending; the influences that join
/// vertex groups are filled in.
bool RigExecBakedJudgeSkinRows(const RigExecBakedProgramImpl &program,
                               const std::vector<int> &points,
                               const std::vector<int> &indices,
                               RigExecBakedRepin *repin);

/// Writes decided replacements into \p program and has the next run rerun
/// the steps reading them. False when a value cannot be placed: some of the
/// edit may stand by then, so the caller must rebuild \p program.
bool RigExecBakedApplyRepins(RigExecBakedProgramImpl *program,
                             const std::vector<RigExecBakedRepin> &repins);

/// The op sample of \p revision that holds sample \p sample of channel
/// \p channel, authored numbers, or -1: Build orders a channel's samples by
/// activation.
int
RigExecBakedOpSampleOf(const RigExecBakedProgramImpl::GeomRevision &revision,
                       int channel, int sample);

/// Has every leaf reading \p path sample it again.
void RigExecBakedMarkPath(RigExecBakedProgramImpl *program,
                          const pxr::SdfPath &path);

/// Has the next run run op chain \p chain: its head, then every range over
/// the plan.
void RigExecBakedSeedChain(RigExecBakedProgramImpl *program, uint32_t chain);

/// Has the next run run op chain \p chain's head and, of the ranges that hold
/// node \p node, those of the vertex groups \p groups flags: what an edit at
/// their points alone can change first.
void RigExecBakedSeedGroups(RigExecBakedProgramImpl *program,
                            RigExecNodeId node,
                            const std::vector<char> &groups);

/// Has the next run run step \p step, and build its source key again.
void RigExecBakedSeedStep(RigExecBakedProgramImpl *program, uint32_t step);

/// Points \p run at every value replaced since Build: a run bound anew or
/// copied reads the ones Build captured. With \p bound, the ones \p run is
/// pointed at already, only at those that differ.
bool RigExecBakedBindRepins(const RigExecBakedProgramImpl &program,
                            RigExecRunState *run,
                            const RigExecBakedReplacedValues *bound = nullptr);

/// A Range skin's indices as its op reads them: each into its vertex
/// group's key, -1 for one the key does not hold.
std::vector<int32_t> RigExecBakedSkinGroupIndices(
    const RigExecBakedProgramImpl::GeomRevision &revision);

/// Its SkinGroups: the vertex groups' bounds and keys.
std::vector<int32_t> RigExecBakedSkinGroupTable(
    const RigExecBakedProgramImpl::GeomRevision &revision);

/// \p layout as the blend shape op holds it.
std::shared_ptr<const rigExecOps::BlendShapeLayout>
RigExecBakedOpBlendLayout(const RigExecBlendSampleLayout &layout);

/// The payload of a Range blend shape over the samples it holds.
rigExecOps::BlendShapePayload
RigExecBakedBlendPayload(const RigExecBakedProgramImpl::GeomRevision &revision);

} // namespace rigExec

#endif
