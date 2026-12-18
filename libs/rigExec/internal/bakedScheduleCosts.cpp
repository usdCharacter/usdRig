#include "rigExecSchema/schemaNames.h"
#include "rigExec/internal/weightField.h"
#include "rigExec/internal/bakedSchedule.h"
#include "rigExec/internal/bakedSlotDomains.h"
#include "rigExec/internal/bakedOpGraph.h"
#include "rigExec/internal/bakedScheduleShared.h"
#include "bakedSchedule.h"
#include "bakedOpGraph.h"
#include "rigExecEvalCore/closure.h"
#include "rigExecScene/solverProgram.h"
#include "rigExec/internal/bakedExecCrossCheckRows.h"

#include "rigExec/internal/bakedTrace.h"
#include "rigExec/internal/bodyPurity.h"
#include "rigExec/internal/parallel.h"
#include "rigExec/internal/pathText.h"
#include "rigExec/api/profiler.h"
#include "rigExec/api/rigEvaluator.h"

#include "pxr/base/tf/diagnostic.h"
#include "pxr/base/tf/getenv.h"
#include "pxr/base/tf/token.h"
#include "pxr/base/vt/value.h"
#include "pxr/base/work/dispatcher.h"
#include "pxr/base/work/threadLimits.h"
#include "pxr/base/work/withScopedParallelism.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace rigExec {

// The cost model.
// cost = a[kind] + b[kind] x size(step), in microseconds. Two constants per
// step kind and one size per step, which is as much model as a scheduler can
// use: the packing only ever asks "is this bin about a grain yet", so what it
// needs is the RATIO between a skin chunk and a constraint, not either one's
// absolute time.
// The size of a step is the count that its body's inner loop runs over:
//   ComposeSubtree   provider slots in the group
//   Solve            controls for an FK chain, joints for a spline IK,
//                    published elements otherwise
//   SolverCommit     candidate slots + propagation pairs -- BOTH halves of
//   Constraint       the commit walk the two of them, and a batch with forty
//                    candidates and no descendants is not free
//   CommitApply      candidate slots + propagation pairs
//   ProviderMatrix   one matrix; the whole step is its fixed term
//   FrameMatrix      one matrix, like ProviderMatrix
// An op step a revision names is sized by that revision:
//   OpNode           influences -- NOT vertices; the fold is O(joints)
//   OpChainHead      the target's vertices (ResolveAll of the envelope)
//   OpChainRange     the group's vertices x elementSize, NOT x influences:
//                    elementSize IS the influences per vertex the layout
//                    stores, and multiplying by the revision's whole
//                    influence count would make a 90-joint skin look thirty
//                    times the work a 3-influence gather does
// and every other op step by its kind:
//   OpChainTail      the CHAIN's vertices -- the sweep ends by COPYING
//                    the chain's whole point array into its spare
//                    buffer, so its time is the mesh's and not the
//                    handful of MoverFailed lines it may also emit.
//   Derived          the CHAIN's vertices, which is what recomputeNormals
//                    and recomputeExtent walk -- an extent is two vectors
//                    however large the mesh behind it is
// The constants below were fitted by RIGEXEC_BAKED_SCHEDULE_CALIBRATE=1 over
// eight frames of examples/biped/Biped_anim.usda on a 20-core box (see
// RigExecBakedScheduleCalibrationRequested). They are a machine's
// numbers, so they will be wrong on another machine by some factor -- which
// costs a schedule that is packed a little coarse or a little fine, and never
// an answer. Build must not measure: a schedule that depended on what the box
// was doing while the program was built could not be tested for producing the
// same values at every grain.

namespace {
// Interned at load: Build runs on parallel lanes.
const TfToken _elementSizeToken(SchemaAttrText::rigExecElementSize);

/// The two constants of one step kind, in microseconds.
struct StepCostConstants {
    double fixedUs = 0;
    double perUnitUs = 0;
};

constexpr StepCostConstants kZeroCost = {0.0, 0.0};

/// The cost constants of the steps an origin kind names.
struct StepCostRow {
    RigExecBakedOpOriginKind kind;
    StepCostConstants constants;
};

// One row per RigExecBakedOpOriginKind, in the enum's order.
constexpr StepCostRow kStepCosts[] = {
    {RigExecBakedOpOriginKind::ComposeSubtree, {0.0401, 0.087594}}, // 93
    {RigExecBakedOpOriginKind::Solve, {0.0000, 0.385597}},          // 14
    {RigExecBakedOpOriginKind::SolverCommit, {0.0862, 0.024661}},   // 14
    {RigExecBakedOpOriginKind::Constraint, {1.2290, 0.014504}},     // 65
    {RigExecBakedOpOriginKind::CommitApply, {0.0000, 0.004088}},    // 2
    {RigExecBakedOpOriginKind::ProviderMatrix, {0.0000, 0.051952}}, // 252
    // Unfitted -- see below.
    {RigExecBakedOpOriginKind::PoseInterpolator, {0.2000, 0.020000}},
    // 1 sample each -- 11_VolumeWeights.
    {RigExecBakedOpOriginKind::VolumePlacements, {0.0000, 0.143880}},
    {RigExecBakedOpOriginKind::WeightPacket, {0.0000, 0.066481}},
    {RigExecBakedOpOriginKind::Derived, {0.0000, 0.003744}}, // 1
    // Unfitted -- ProviderMatrix's row.
    {RigExecBakedOpOriginKind::FrameMatrix, {0.0000, 0.051952}},
    // Serial prologue.
    {RigExecBakedOpOriginKind::RestCompose, kZeroCost},
    {RigExecBakedOpOriginKind::LadderCompose, kZeroCost},
    {RigExecBakedOpOriginKind::SpaceExpression, {0.04, 0.0}},
    {RigExecBakedOpOriginKind::AvarInputs, {0.04, 0.0}},
    // Ordinary compose per carried slot.
    {RigExecBakedOpOriginKind::SpaceCheckpoint, {0.04, 0.087594}},
    // One provider and namespace carries.
    {RigExecBakedOpOriginKind::ProviderRefresh, {0.04, 0.016869}},
    {RigExecBakedOpOriginKind::OpNode, {0.04, 0.0}},
    {RigExecBakedOpOriginKind::OpChainHead, {0.04, 0.0}},
    {RigExecBakedOpOriginKind::OpChainRange, {11.3239, 0.000714}}, // 7
    {RigExecBakedOpOriginKind::OpChainTail, {0.0000, 0.000336}},   // 1
    // Unfitted -- one number out of two frames.
    {RigExecBakedOpOriginKind::Measure, {0.04, 0.0}},
};
constexpr size_t kStepKindCount = sizeof(kStepCosts) / sizeof(kStepCosts[0]);

/// The row of kStepCosts that costs \p kind.
constexpr size_t
CostRowOf(RigExecBakedOpOriginKind kind)
{
    size_t row = 0;
    while (row + 1 < kStepKindCount && kStepCosts[row].kind != kind)
        ++row;
    return row;
}

constexpr bool
CostRowsAreOrdered()
{
    for (size_t row = 1; row < kStepKindCount; ++row)
        if (int(kStepCosts[row - 1].kind) >= int(kStepCosts[row].kind))
            return false;
    return true;
}
static_assert(CostRowsAreOrdered() && kStepCosts[kStepKindCount - 1].kind ==
                                          RigExecBakedOpOriginKind::Measure,
              "rigExec: one cost row per origin kind, in the enum's order");
// An op node or head that computes a revision: per influence, and per
// vertex of the target.
constexpr StepCostConstants kRevisionNodeCost = {0.0000, 0.003781};
constexpr StepCostConstants kRevisionHeadCost = {0.0000, 0.000487};

// PoseInterpolator row: unfitted estimate. Single-step kinds: fit at
// RIGEXEC_BAKED_SCHEDULE_CALIBRATE=200.
// OpChainTail is sized by the chain's vertices.
// OpChainRange: the fixed term carries the per-group gather of key matrices,
// which has no size dimension here. A cost row affects packing, never an
// answer.

/// The vertex counts the geometry cost terms need, one entry per dense
/// revision id and per dense derived id.
///
/// Read from the stage ONCE, at Build, at the earliest time the attribute
/// answers to. A points array whose length moves with time makes this an
/// estimate rather than a fact -- which is all a cost model is, and the
/// program resets such a chain in its prologue anyway.
struct GeometrySizes {
    std::vector<double> revisionUnits;  ///< vertices x elementSize
    std::vector<double> revisionPoints; ///< vertices
    /// The influence slots one vertex stores, per revision id: the factor a
    /// chunk's own vertex range is multiplied by.
    std::vector<double> revisionElementSize;
    /// The chain's vertices, per chain index: what the chain-wide steps
    /// walk and copy.
    std::vector<double> chainPoints;
    /// The CHAIN's vertices, per derived id: recomputeNormals and
    /// recomputeExtent loop over the points they are maintained FROM, and
    /// an extent's own array is two vectors however large the mesh is.
    std::vector<double> derivedPoints;
};

size_t
PointCountOf(const UsdAttributeQuery &query)
{
    VtValue value;
    if (!query.IsValid() || !query.Get(&value, UsdTimeCode::EarliestTime()) ||
        !value.IsArrayValued()) {
        return 0;
    }
    return value.GetArraySize();
}

/// The influence slots one vertex of \p revision stores, which is what the
/// skin gather loops over per point. One is the schema's own fallback (see
/// moverGraph.cpp's layout resolution), so an unauthored elementSize costs a
/// per-vertex term of one rather than nothing.
double
ElementSizeOf(const RigExecBakedProgramImpl::GeomRevision &revision)
{
    if (revision.op != RigExecRevisionOp::Skin || !revision.moverPrim) {
        return 1;
    }
    int size = 1;
    if (const UsdAttribute attribute =
            revision.moverPrim.GetAttribute(_elementSizeToken)) {
        attribute.Get(&size, UsdTimeCode::EarliestTime());
    }
    return size < 1 ? 1 : double(size);
}

GeometrySizes
MeasureGeometry(const RigExecBakedProgramImpl &B)
{
    GeometrySizes sizes;
    sizes.revisionUnits.assign(B.revisionIndex.size(), 0);
    sizes.revisionPoints.assign(B.revisionIndex.size(), 0);
    sizes.revisionElementSize.assign(B.revisionIndex.size(), 1);
    sizes.derivedPoints.assign(B.derivedIndex.size(), 0);
    std::vector<double> &chainPoints = sizes.chainPoints;
    chainPoints.assign(B.chains.size(), 0);
    for (size_t c = 0; c < B.chains.size(); ++c) {
        chainPoints[c] = double(PointCountOf(B.chains[c].baseQuery));
    }
    for (size_t id = 0; id < B.revisionIndex.size(); ++id) {
        const auto &[chain, revision] = B.revisionIndex[id];
        sizes.revisionPoints[id] = chainPoints[size_t(chain)];
        sizes.revisionElementSize[id] =
            ElementSizeOf(B.chains[size_t(chain)].revisions[size_t(revision)]);
        sizes.revisionUnits[id] =
            chainPoints[size_t(chain)] * sizes.revisionElementSize[id];
    }
    for (size_t id = 0; id < B.derivedIndex.size(); ++id) {
        sizes.derivedPoints[id] = chainPoints[size_t(B.derivedIndex[id].first)];
    }
    return sizes;
}

/// MeasureGeometry, deferred to the first step whose size asks for it.
///
/// Measuring reads every chain's points off the stage, and Build costs the
/// pose half before the geometry half exists: none of those steps asks, so
/// the read happens once, when the geometry steps are costed, and not once
/// per pass.
class LazyGeometrySizes {
public:
    explicit LazyGeometrySizes(const RigExecBakedProgramImpl &program)
        : _program(program)
    {
    }

    const GeometrySizes &Get()
    {
        if (!_sizes) {
            _sizes = MeasureGeometry(_program);
        }
        return *_sizes;
    }

private:
    const RigExecBakedProgramImpl &_program;
    std::optional<GeometrySizes> _sizes;
};

double
StepSize(const RigExecBakedProgramImpl &B, LazyGeometrySizes &geometry,
         const RigExecBakedStep &step, const RigExecBakedStepIdentity &id)
{
    const size_t object = size_t(id.object);
    switch (id.kind) {
    case RigExecBakedOpOriginKind::ComposeSubtree: {
        const RigExecBakedComposeGroup &group = B.composeGroups[object];
        return double(group.end - group.begin);
    }
    case RigExecBakedOpOriginKind::Solve: {
        const RigExecBakedProgramImpl::Solver &solver = B.solvers[object];
        if (!solver.controls.empty()) {
            return double(solver.controls.size());
        }
        if (solver.splineCount) {
            return double(solver.splineCount);
        }
        return double(std::max<size_t>(solver.outputs.size(), 1));
    }
    case RigExecBakedOpOriginKind::SolverCommit:
    case RigExecBakedOpOriginKind::Constraint:
    case RigExecBakedOpOriginKind::CommitApply: {
        const RigExecBakedCommit &commit = B.commits[object];
        return double(commit.slots.size() + commit.propagate.size());
    }
    case RigExecBakedOpOriginKind::ProviderMatrix:
    case RigExecBakedOpOriginKind::FrameMatrix:
    case RigExecBakedOpOriginKind::SpaceExpression:
    case RigExecBakedOpOriginKind::AvarInputs:
    case RigExecBakedOpOriginKind::Measure:
        return 1;
    case RigExecBakedOpOriginKind::OpNode:
    case RigExecBakedOpOriginKind::OpChainHead:
    case RigExecBakedOpOriginKind::OpChainRange: {
        int group = -1;
        const int named = RigExecBakedRevisionOfOpStep(B, step, &group);
        if (named < 0)
            return 1;
        const size_t id = size_t(named);
        const auto &[chain, revision] = B.revisionIndex[id];
        const RigExecBakedProgramImpl::GeomRevision &geom =
            B.chains[size_t(chain)].revisions[size_t(revision)];
        if (step.kind == RigExecBakedStepKind::OpNode)
            return double(geom.influenceSlots.size());
        if (step.kind == RigExecBakedStepKind::OpChainHead)
            return geometry.Get().revisionPoints[id];
        // The group's OWN vertex range, not the revision's: the partition
        // divides the work between the groups, so sizing each of them by the
        // whole mesh counts the mesh once per group.
        if (group >= 0 && size_t(group) < geom.chunks.size()) {
            const RigExecBakedProgramImpl::GeomChunk &chunk =
                geom.chunks[size_t(group)];
            const double points =
                double(B.chains[size_t(chain)].groupPointCount);
            return points > 0.0 ? geometry.Get().revisionUnits[id] *
                                      double(chunk.end - chunk.begin) / points
                                : 0.0;
        }
        return geometry.Get().revisionUnits[id];
    }
    case RigExecBakedOpOriginKind::SpaceCheckpoint:
        return double(B.switchFrameContexts[object].recompose.size());
    case RigExecBakedOpOriginKind::ProviderRefresh:
        return double(1 + B.providerRefreshes[object].carries.size());
    case RigExecBakedOpOriginKind::PoseInterpolator:
        // One kernel row per pose in the solve.
        return double(
            std::max<size_t>(B.poseInterpolators[object].poseSlots.size(), 1));
    case RigExecBakedOpOriginKind::VolumePlacements:
        // One decomposition: the step places one volume; the fitted row is
        // per volume.
        return 1;
    case RigExecBakedOpOriginKind::WeightPacket: {
        // The ELEMENTS the packet carries, which is what every one of the
        // builders costs per unit: a painted table's values, a volume's
        // weighted points, a combine's cardinality. A constant packet is one
        // element and is very nearly free, which is the common case and the
        // reason the fixed term is zero.
        return double(B.weightObjects[object].costElements);
    }
    case RigExecBakedOpOriginKind::OpChainTail:
        // The chain's points, not its revisions: the body copies the
        // published array whole (bakedGeometry.cpp), and the MoverFailed
        // sweep over the revisions costs a branch each.
        return geometry.Get().chainPoints[object];
    case RigExecBakedOpOriginKind::Derived:
        return geometry.Get().derivedPoints[object];
    }
    return 1;
}

/// \p fixedUs for \p step, divided among the written groups of a range
/// chain's revision, so the revision's modelled cost is the one chunk's it
/// replaced.
double
RangeFixedUs(const RigExecBakedProgramImpl &B, const RigExecBakedStep &step,
             double fixedUs)
{
    const int named = step.kind == RigExecBakedStepKind::OpChainRange
                          ? RigExecBakedRevisionOfOpStep(B, step)
                          : -1;
    if (named < 0 || size_t(named) >= B.revisionIndex.size()) {
        return fixedUs;
    }
    const auto &[chain, revision] = B.revisionIndex[size_t(named)];
    const RigExecBakedProgramImpl::GeomRevision &geom =
        B.chains[size_t(chain)].revisions[size_t(revision)];
    const size_t steps = size_t(std::count(geom.groupWritten.begin(),
                                           geom.groupWritten.end(), char(1)));
    return steps > 0 ? fixedUs / double(steps) : fixedUs;
}

} // namespace

void
RigExecBakedAssignStepCosts(RigExecBakedProgramImpl *program, size_t firstStep)
{
    RigExecBakedProgramImpl &B = *program;
    LazyGeometrySizes geometry(B);
    RigExecPathText labels;
    for (int index = int(firstStep); index < int(B.steps.size()); ++index) {
        RigExecBakedStep &step = B.steps[size_t(index)];
        // Compiled identity owns the label; handwritten diagnostics may
        // still derive a label before the final descriptor is assigned.
        const auto category = step.descriptorKey.rfind("/category:");
        step.label = category == std::string::npos
                         ? StepLabel(B, step, labels)
                         : step.descriptorKey.substr(0, category);
        const RigExecBakedStepIdentity id = RigExecBakedIdentityOf(B, step);
        const bool revision =
            (step.kind == RigExecBakedStepKind::OpNode ||
             step.kind == RigExecBakedStepKind::OpChainHead) &&
            RigExecBakedRevisionOfOpStep(B, step) >= 0;
        const StepCostConstants &constants =
            !revision ? kStepCosts[CostRowOf(id.kind)].constants
            : step.kind == RigExecBakedStepKind::OpNode ? kRevisionNodeCost
                                                        : kRevisionHeadCost;
        step.sizeUnits = StepSize(B, geometry, step, id);
        step.cost = RangeFixedUs(B, step, constants.fixedUs) +
                    constants.perUnitUs * step.sizeUnits;
        // Longest path from a source, which is the level the packing groups
        // by. One forward pass, because program order is a topological order.
        int level = 0;
        for (const int pred : step.preds) {
            level = std::max(level, B.steps[size_t(pred)].level);
        }
        step.level = level + 1;
    }
}

// Calibration.

bool
RigExecBakedStepTimingRequested()
{
    return TfGetenvInt("RIGEXEC_BAKED_STEP_TIMING", 0) > 0;
}

bool
RigExecBakedScheduleCalibrationRequested()
{
    return TfGetenvInt("RIGEXEC_BAKED_SCHEDULE_CALIBRATE", 0) > 0;
}

namespace {

/// How many frames the calibration watches before it prints.
///
/// RIGEXEC_BAKED_SCHEDULE_CALIBRATE=1 means "the usual number", because 1 is
/// what an opt-in flag is usually set to; any larger value is taken as the
/// count. The first frame is watched like the rest: it is the cold one, and
/// a cost model that ignored cold frames would under-count exactly the work
/// a first frame does.
int
CalibrationFrames()
{
    const int value = TfGetenvInt("RIGEXEC_BAKED_SCHEDULE_CALIBRATE", 0);
    return value > 1 ? value : 8;
}

/// Least squares of t = a + b x size over one kind's steps.
StepCostConstants
FitKind(const std::vector<std::pair<double, double>> &samples,
        const StepCostConstants &fallback)
{
    const double n = double(samples.size());
    if (samples.empty()) {
        return fallback;
    }
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (const auto &[size, microseconds] : samples) {
        sx += size;
        sy += microseconds;
        sxx += size * size;
        sxy += size * microseconds;
    }
    StepCostConstants fitted;
    const double denominator = n * sxx - sx * sx;
    if (denominator > 1e-9) {
        fitted.perUnitUs = (n * sxy - sx * sy) / denominator;
        fitted.fixedUs = (sy - fitted.perUnitUs * sx) / n;
    }
    if (denominator > 1e-9 && fitted.perUnitUs >= 0 && fitted.fixedUs >= 0) {
        return fitted;
    }
    // The samples could not separate the two terms -- one sample, or every
    // sample the same size -- or the separation came out negative. Then fit
    // through the ORIGIN and give the whole of the measurement to the
    // per-unit term, because that is the term that extrapolates: a rig whose
    // mesh is ten times this one's should be predicted to cost about ten
    // times as much, not the same.
    fitted.fixedUs = 0;
    fitted.perUnitUs = sx > 0 ? sy / sx : 0;
    if (sx <= 0) {
        fitted.fixedUs = sy / n;
    }
    return fitted;
}

} // namespace

void
RigExecBakedScheduleCalibrate(RigExecBakedProgramImpl *program)
{
    RigExecBakedProgramImpl &B = *program;
    int &framesSeen = B.calibrationFramesSeen;
    if (framesSeen >= B.calibrationFrames) {
        return;
    }
    if (++framesSeen < B.calibrationFrames) {
        return;
    }
    std::array<std::vector<std::pair<double, double>>, kStepKindCount> samples;
    for (const RigExecBakedStep &step : B.steps) {
        if (!step.measuredRuns) {
            continue;
        }
        samples[CostRowOf(RigExecBakedIdentityOf(B, step).kind)].emplace_back(
            step.sizeUnits, step.measuredUs / double(step.measuredRuns));
    }
    std::string table =
        "rigExec baked schedule: cost table fitted over " +
        std::to_string(B.calibrationFrames) +
        " frame(s); paste over kStepCosts in bakedScheduleCosts.cpp\n"
        "constexpr StepCostRow kStepCosts[] = {\n";
    char line[256];
    for (size_t row = 0; row < kStepKindCount; ++row) {
        const StepCostConstants fitted =
            FitKind(samples[row], kStepCosts[row].constants);
        std::snprintf(line, sizeof(line),
                      "    {RigExecBakedOpOriginKind::%s, {%.4f, %.6f}}, // "
                      "%zu sample(s)\n",
                      RigExecBakedOpOriginKindName(kStepCosts[row].kind),
                      fitted.fixedUs, fitted.perUnitUs, samples[row].size());
        table += line;
    }
    table += "};\n";
    std::fwrite(table.data(), 1, table.size(), stderr);
}

namespace {

/// How many frames the step timing watches before it prints, on the same
/// rule the calibration uses: 1 means "the usual number", anything larger is
/// the count.
int
StepTimingFrames()
{
    const int value = TfGetenvInt("RIGEXEC_BAKED_STEP_TIMING", 0);
    return value > 1 ? value : 8;
}

} // namespace

void
RigExecBakedStepTimingReport(RigExecBakedProgramImpl *program)
{
    int &framesSeen = program->stepTimingFramesSeen;
    if (framesSeen >= program->stepTimingFrames) {
        return;
    }
    if (++framesSeen < program->stepTimingFrames) {
        return;
    }
    const std::string out = RigExecBakedStepTimingTable(*program);
    std::fwrite(out.data(), 1, out.size(), stderr);
}

std::string
RigExecBakedStepTimingTable(const RigExecBakedProgramImpl &B)
{
    const double frames = double(std::max<size_t>(B.timedFrames, 1));
    std::array<double, kStepKindCount> byKind{};
    std::array<size_t, kStepKindCount> runsByKind{};
    std::array<double, kStepKindCount> memoByKind{}, publishByKind{};
    std::array<size_t, kStepKindCount> memoRunsByKind{};
    double steps = 0, memos = 0, publications = 0;
    for (const RigExecBakedStep &step : B.steps) {
        const size_t row = CostRowOf(RigExecBakedIdentityOf(B, step).kind);
        memoByKind[row] += step.measuredMemoUs;
        memoRunsByKind[row] += step.measuredMemoRuns;
        publishByKind[row] += step.measuredPublishUs;
        memos += step.measuredMemoUs;
        publications += step.measuredPublishUs;
        if (!step.measuredRuns) {
            continue;
        }
        byKind[row] += step.measuredUs;
        runsByKind[row] += step.measuredRuns;
        steps += step.measuredUs;
    }
    char line[256];
    std::string out = "rigExec baked step timing over " +
                      std::to_string(B.timedFrames) + " frame(s), us/frame\n";
    std::snprintf(line, sizeof(line),
                  "  prologue %8.1f  region %8.1f  epilogue %8.1f  "
                  "frame %8.1f\n",
                  B.timedPrologueUs / frames, B.timedRegionUs / frames,
                  B.timedEpilogueUs / frames,
                  (B.timedPrologueUs + B.timedRegionUs + B.timedEpilogueUs) /
                      frames);
    out += line;
    // The steps sum to less than the region: the region also computes the
    // dirty closure, runs the sources and, in parallel mode, waits.
    std::snprintf(line, sizeof(line), "  step bodies %8.1f of the region\n",
                  steps / frames);
    out += line;
    std::vector<std::pair<double, size_t>> order;
    for (size_t kind = 0; kind < kStepKindCount; ++kind) {
        if (runsByKind[kind]) {
            order.emplace_back(byKind[kind], kind);
        }
    }
    std::sort(order.begin(), order.end(),
              [](const auto &a, const auto &b) { return a.first > b.first; });
    for (const auto &[total, kind] : order) {
        std::snprintf(line, sizeof(line),
                      "  %-16s %8.2f  %6.2f per run, %zu run(s)\n",
                      RigExecBakedOpOriginKindName(kStepCosts[kind].kind),
                      total / frames, total / double(runsByKind[kind]),
                      size_t(double(runsByKind[kind]) / frames + 0.5));
        out += line;
    }
    // Then what an op holds its thread for around its body: the memo,
    // evaluated for every candidate including one that then skips its body,
    // and the value publication. Summed over threads, so in parallel mode
    // the whole can exceed the region. "per run" marks a body-table line, so
    // no line below contains it.
    std::snprintf(line, sizeof(line),
                  "  op phases: memos %8.1f  publications %8.1f  "
                  "memo+body+publication %8.1f\n",
                  memos / frames, publications / frames,
                  (memos + steps + publications) / frames);
    out += line;
    order.clear();
    for (size_t kind = 0; kind < kStepKindCount; ++kind) {
        if (memoRunsByKind[kind]) {
            order.emplace_back(memoByKind[kind] + publishByKind[kind], kind);
        }
    }
    std::sort(order.begin(), order.end(),
              [](const auto &a, const auto &b) { return a.first > b.first; });
    for (const auto &entry : order) {
        const size_t kind = entry.second;
        std::snprintf(line, sizeof(line),
                      "  %-16s memo %8.2f over %zu memo(s)  "
                      "publish %8.2f\n",
                      RigExecBakedOpOriginKindName(kStepCosts[kind].kind),
                      memoByKind[kind] / frames,
                      size_t(double(memoRunsByKind[kind]) / frames + 0.5),
                      publishByKind[kind] / frames);
        out += line;
    }
    size_t batched = 0, batchCalls = 0;
    for (const RigExecBakedStep &step : B.steps) {
        batched += step.measuredBatched;
        batchCalls += step.measuredBatchCalls;
    }
    if (batchCalls) {
        std::snprintf(
            line, sizeof(line), "  batch steps: %.1f of %.1f op nodes each\n",
            double(batchCalls) / frames, double(batched) / double(batchCalls));
        out += line;
    }
    if (B.coldFrames) {
        const double cold = double(B.coldFrames);
        std::snprintf(line, sizeof(line),
                      "  cold runs left out: %zu (prologue %.1f  region %.1f  "
                      "epilogue %.1f us/run)\n",
                      B.coldFrames, B.coldPrologueUs / cold,
                      B.coldRegionUs / cold, B.coldEpilogueUs / cold);
        out += line;
    }
    return out;
}

// Profiling.

void
RigExecBakedReadScheduleSettings(RigExecBakedProgramImpl *program)
{
    RigExecBakedProgramImpl &B = *program;
    B.scheduleParallel = RigExecBakedScheduleModeFromEnvironment() ==
                         RigExecBakedScheduleMode::Parallel;
    B.scheduleReport = RigExecBakedScheduleReportRequested();
    B.scheduleCalibrate = RigExecBakedScheduleCalibrationRequested();
    B.scheduleStepTiming = RigExecBakedStepTimingRequested();
    B.calibrationFrames = CalibrationFrames();
    B.stepTimingFrames = StepTimingFrames();
    // RIGEXEC_TRACE_ALL_STEPS: the replay keeps steps shorter than a
    // microsecond.
    B.traceAllSteps = TfGetenvBool("RIGEXEC_TRACE_ALL_STEPS", false);
}

void
RigExecBakedReplayStepTimings(const RigExecBakedProgramImpl &B)
{
    if (!B.profiler || !B.profiler->IsEnabled()) {
        return;
    }
    const std::vector<RigExecBakedCluster> &clusters = B.clustering.clusters;
    const bool traceAll = B.traceAllSteps;
    // Only a listed step or cluster holds an interval, so the lists, sorted
    // and each entry once, give the records and order of an ascending sweep.
    std::vector<uint32_t> stamped(B.stampedSteps);
    std::sort(stamped.begin(), stamped.end());
    stamped.erase(std::unique(stamped.begin(), stamped.end()), stamped.end());
    for (const uint32_t index : stamped) {
        if (index >= B.steps.size() || index >= B.opExecution.ran.size() ||
            index >= B.opExecution.completion.size()) {
            continue;
        }
        const RigExecBakedStep &step = B.steps[index];
        // A step that did not take a whole microsecond is on nobody's
        // critical path, and a biped's graph holds several hundred of them
        // -- so recording each would cost more than the steps did and would
        // bury the events that matter under zero-length ones. The interval
        // is still measured; what is dropped is the report of it, unless
        // RIGEXEC_TRACE_ALL_STEPS asks for every timed step that ran.
        const bool timedRun = B.opExecution.ran[index] && step.startUs != 0;
        if (step.endUs <= step.startUs && !(traceAll && timedRun)) {
            continue;
        }
        B.profiler->RecordOn(
            step.runner, step.label, "op", step.startUs, step.endUs,
            {{"kind", RigExecBakedOpOriginKindName(
                          RigExecBakedIdentityOf(B, step).kind)},
             {"domain", RigExecBakedStepDomainName(B, step)},
             {"seq", std::to_string(B.opExecution.completion[index])}});
    }

    // The clusters themselves, one span each, on the row that ran them.
    // Each span covers the actual bodies run by one common cluster task.
    // Skipped clusters carry no interval.
    std::vector<uint32_t> timed(B.timedClusters);
    std::sort(timed.begin(), timed.end());
    timed.erase(std::unique(timed.begin(), timed.end()), timed.end());
    for (const uint32_t c : timed) {
        if (c >= clusters.size()) {
            continue;
        }
        const RigExecBakedCluster &cluster = clusters[c];
        if (cluster.endUs <= cluster.startUs) {
            continue;
        }
        size_t executed = 0;
        for (int member : cluster.members)
            executed += B.opExecution.ran[size_t(member)] != 0;
        B.profiler->RecordOn(cluster.runner, "cluster " + std::to_string(c),
                             "cluster", cluster.startUs, cluster.endUs,
                             {{"operations", std::to_string(executed)}});
    }
}

} // namespace rigExec
