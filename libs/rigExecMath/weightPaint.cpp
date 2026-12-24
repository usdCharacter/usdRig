#include "rigExecMath/internal/weightPaint.h"

#include "rigExecMath/internal/sculptRegion.h"

#include <algorithm>
#include <cmath>

namespace rigExec {

namespace {
using Kind = RigExecWeightBrushKind;

/// Rows a thread works on; they keep their memory between points.
struct RowScratch {
    RigExecSkinRow row, goal;
    /// Per influence, zero between uses, and the influences used.
    std::vector<double> sums;
    std::vector<int> used;
};
RowScratch &
Scratch()
{
    thread_local RowScratch scratch;
    return scratch;
}
} // namespace

const char *
RigExecWeightBrushName(RigExecWeightBrushKind kind)
{
    static constexpr const char *names[kRigExecWeightBrushKindCount] = {
        "add",     "subtract", "replace",  "scale", "smooth",
        "sharpen", "average",  "gradient", "clone"};
    const int i = int(kind);
    return i < kRigExecWeightBrushKindCount ? names[i] : "";
}

const char *
RigExecCheckWeightBrush(const RigExecWeightBrush &brush)
{
    if (int(brush.kind) >= kRigExecWeightBrushKindCount)
        return "there is no such brush";
    if (!std::isfinite(brush.value) || !std::isfinite(brush.endValue))
        return "the brush's value is not a finite number";
    return RigExecCheckSculptTip(brush.tip);
}

RigExecWeightBrushKind
RigExecEffectiveWeightKind(const RigExecWeightBrush &brush)
{
    if (brush.tip.invert) {
        switch (brush.kind) {
        case Kind::Add:
            return Kind::Subtract;
        case Kind::Subtract:
            return Kind::Add;
        case Kind::Smooth:
            return Kind::Sharpen;
        case Kind::Sharpen:
            return Kind::Smooth;
        default:
            break;
        }
    }
    return brush.kind;
}

float
RigExecPaintedWeight(RigExecWeightBrushKind kind, float start, float value,
                     float amount)
{
    switch (kind) {
    case Kind::Add:
        return RigExecSculptUnit(start + value * amount);
    case Kind::Subtract:
        return RigExecSculptUnit(start - value * amount);
    case Kind::Scale:
        return RigExecSculptUnit(start + start * (value - 1.0f) * amount);
    default:
        return RigExecSculptUnit(
            amount >= 1.0f ? value : start + (value - start) * amount);
    }
}

float
RigExecRelaxedWeight(RigExecWeightBrushKind kind, float now, float average,
                     float amount)
{
    return RigExecSculptUnit(
        now + (average - now) * (kind == Kind::Sharpen ? -amount : amount));
}

bool
RigExecSkinPainter::SumsToOne(const float *weights, int size)
{
    double sum = 0.0;
    for (int k = 0; k < size; ++k)
        sum += double(weights[k]);
    return std::abs(sum - 1.0) <= 1e-4;
}

uint8_t
RigExecSkinPainter::_Write(RigExecSkinRow *row, const int *indices,
                           const float *weights, int *outIndices,
                           float *outWeights) const
{
    const int size = _skin.elementSize;
    std::copy_n(indices, size, outIndices);
    // Fails only for more locked influences than pairs, which no stored row
    // can hold.
    if (!RigExecWriteSkinRowKernel(row, size, outIndices, outWeights)) {
        std::copy_n(indices, size, outIndices);
        std::copy_n(weights, size, outWeights);
    }
    return SumsToOne(outWeights, size) ? 0 : RigExecSkinRowUnnormalized;
}

uint8_t
RigExecSkinPainter::Paint(const int *indices, const float *weights,
                          const RigExecPaintedInfluences &painted,
                          const double *goals, int *outIndices,
                          float *outWeights) const
{
    RigExecSkinRow &row = Scratch().row;
    Read(indices, weights, &row);
    int influences[2];
    double targets[2];
    int count = 0;
    bool moves = false;
    uint8_t flags = 0;
    for (int k = 0; k < painted.count; ++k) {
        const int influence = painted.influence[k];
        const double now = double(RigExecSkinRowWeightKernel(row, influence));
        const bool wants = goals[k] >= 0.0 && goals[k] != now;
        if (_skin.IsLocked(influence)) {
            flags |= wants ? RigExecSkinRowLocked : 0;
            continue;
        }
        moves = moves || wants;
        influences[count] = influence;
        targets[count++] = goals[k] >= 0.0 ? goals[k] : now;
    }
    if (!moves) {
        std::copy_n(indices, _skin.elementSize, outIndices);
        std::copy_n(weights, _skin.elementSize, outWeights);
        return flags;
    }
    const double room = RigExecSkinRowRoomKernel(row);
    double wanted = 0.0;
    for (int k = 0; k < count; ++k)
        wanted += targets[k];
    if (wanted > room + 1e-6 && room < 1.0)
        flags |= RigExecSkinRowLocked;
    RigExecPaintSkinRowKernel(influences, targets, count, &row);
    return uint8_t(flags |
                   _Write(&row, indices, weights, outIndices, outWeights));
}

uint8_t
RigExecSkinPainter::Blend(const int *indices, const float *weights,
                          const RigExecSkinRow &goal, double amount,
                          int *outIndices, float *outWeights) const
{
    RigExecSkinRow &row = Scratch().row;
    Read(indices, weights, &row);
    RigExecBlendSkinRowKernel(goal, amount, &row);
    return _Write(&row, indices, weights, outIndices, outWeights);
}

uint8_t
RigExecSkinPainter::Relax(const RigExecSculptTopology &topology, int point,
                          RigExecWeightBrushKind kind, float amount,
                          int *outIndices, float *outWeights) const
{
    RowScratch &scratch = Scratch();
    const size_t size = size_t(_skin.elementSize);
    const int *const indices = _skin.indices.data() + size_t(point) * size;
    const float *const weights = _skin.weights.data() + size_t(point) * size;
    const RigExecBorrowedSpan<int> ring = topology.Neighbors(point);
    if (ring.empty()) {
        std::copy_n(indices, size, outIndices);
        std::copy_n(weights, size, outWeights);
        return 0;
    }
    std::vector<double> &sums = scratch.sums;
    if (sums.size() < size_t(_skin.influenceCount))
        sums.resize(size_t(_skin.influenceCount), 0.0);
    scratch.used.clear();
    const auto add = [&](int p, double share) {
        const size_t first = size_t(p) * size;
        for (size_t k = first; k < first + size; ++k) {
            const float w = _skin.weights[k];
            if (!(w > 0.0f) || !std::isfinite(w))
                continue;
            double &sum = sums[size_t(_skin.indices[k])];
            if (sum == 0.0)
                scratch.used.push_back(_skin.indices[k]);
            sum += double(w) * share;
        }
    };
    const double share = 1.0 / double(ring.size());
    for (int n : ring)
        add(n, share);
    scratch.goal.clear();
    double blend = double(amount);
    if (kind == Kind::Sharpen) {
        // The goal is as far beyond the row as the average is short of it.
        for (int influence : scratch.used)
            sums[size_t(influence)] *= -double(amount);
        add(point, 1.0 + double(amount));
        blend = 1.0;
    }
    for (int influence : scratch.used) {
        double &sum = sums[size_t(influence)];
        if (sum > 0.0)
            scratch.goal.push_back(
                {influence, float(sum), _skin.IsLocked(influence)});
        sum = 0.0;
    }
    return Blend(indices, weights, scratch.goal, blend, outIndices, outWeights);
}

float
RigExecSkinPainter::NeighborAverage(const RigExecSculptTopology &topology,
                                    int point, int influence) const
{
    const RigExecBorrowedSpan<int> ring = topology.Neighbors(point);
    double sum = 0.0;
    for (int n : ring)
        sum += double(_skin.Weight(size_t(n), influence));
    return ring.empty() ? _skin.Weight(size_t(point), influence)
                        : float(sum / double(ring.size()));
}

} // namespace rigExec
