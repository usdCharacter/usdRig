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
    /// Per painted influence.
    std::vector<int> influences;
    std::vector<double> targets, shares, held;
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

const char *
RigExecPaintedInfluences::Set(const RigExecSkinTable &skin,
                              const int *influences, size_t count,
                              const std::vector<int> *mirrorInfluence)
{
    twoSided = false;
    influence.clear();
    sides.clear();
    order[0].clear();
    order[1].clear();
    placeOf.assign(size_t(std::max(skin.influenceCount, 0)), -1);
    const auto add = [this](int k, int side) {
        int &place = placeOf[size_t(k)];
        if (place < 0) {
            place = int(influence.size());
            influence.push_back(k);
            sides.push_back(0);
        }
        if (!(sides[size_t(place)] >> side & 1))
            order[side].push_back(place);
        sides[size_t(place)] |= uint8_t(1 << side);
    };
    for (size_t i = 0; i < count; ++i) {
        if (influences[i] < 0 || influences[i] >= skin.influenceCount)
            return "the skin table has no such influence";
        add(influences[i], 0);
    }
    if (influence.empty())
        return "there is no influence to paint";
    single = influence.size() == 1;
    if (!mirrorInfluence)
        return nullptr;
    if (mirrorInfluence->size() != size_t(skin.influenceCount))
        return "the mirrored influences do not match the table's";
    bool any = false;
    const size_t near = influence.size();
    for (size_t i = 0; i < near; ++i) {
        const int across = (*mirrorInfluence)[size_t(influence[i])];
        if (across < 0 || across >= skin.influenceCount)
            continue;
        any = true;
        add(across, 1);
    }
    if (!any)
        return near == 1 ? "the influence has none on the other side"
                         : "none of the influences has one on the other side";
    for (uint8_t side : sides)
        twoSided = twoSided || side != 3;
    single = influence.size() == (twoSided ? 2u : 1u) && order[0].size() == 1 &&
             (!twoSided || order[1].size() == 1);
    return nullptr;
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

template <int Fixed>
uint8_t
RigExecSkinPainter::_PaintRow(const int *indices, const float *weights,
                              const RigExecPaintedInfluences &painted,
                              const double *goals, int *outIndices,
                              float *outWeights) const
{
    RowScratch &scratch = Scratch();
    RigExecSkinRow &row = scratch.row;
    Read(indices, weights, &row);
    const int most = Fixed ? Fixed : painted.Count();
    int fixedInfluences[Fixed ? Fixed : 1];
    double fixedTargets[Fixed ? Fixed : 1];
    int *influences = fixedInfluences;
    double *targets = fixedTargets;
    if (!Fixed) {
        scratch.influences.resize(size_t(most));
        scratch.targets.resize(size_t(most));
        influences = scratch.influences.data();
        targets = scratch.targets.data();
    }
    int count = 0;
    bool moves = false;
    uint8_t flags = 0;
    for (int k = 0; k < most; ++k) {
        const int influence = painted.influence[size_t(k)];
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
RigExecSkinPainter::Paint(const int *indices, const float *weights,
                          const RigExecPaintedInfluences &painted,
                          const double *goals, int *outIndices,
                          float *outWeights) const
{
    // One influence is the common case, and worth its own code.
    return painted.Count() == 1 ? _PaintRow<1>(indices, weights, painted, goals,
                                               outIndices, outWeights)
                                : _PaintRow<0>(indices, weights, painted, goals,
                                               outIndices, outWeights);
}

float
RigExecSkinPainter::_GroupTotal(const int *indices, const float *weights,
                                const RigExecPaintedInfluences &painted,
                                int side) const
{
    float sum = 0.0f;
    for (int s = 0; s < _skin.elementSize; ++s) {
        const int place = painted.placeOf[size_t(indices[s])];
        if (place >= 0 && (painted.sides[size_t(place)] >> side & 1) &&
            weights[s] > 0.0f)
            sum += weights[s];
    }
    return sum;
}

uint8_t
RigExecSkinPainter::_PaintGroup(const int *indices, const float *weights,
                                const RigExecPaintedInfluences &painted,
                                const float *now, const float *goals,
                                int *outIndices, float *outWeights) const
{
    std::vector<double> &shares = Scratch().shares;
    shares.resize(size_t(painted.Count()));
    const uint8_t flags =
        _Share(indices, weights, painted, now, goals, shares.data());
    return uint8_t(flags | Paint(indices, weights, painted, shares.data(),
                                 outIndices, outWeights));
}

uint8_t
RigExecSkinPainter::_Share(const int *indices, const float *weights,
                           const RigExecPaintedInfluences &painted,
                           const float *now, const float *goals,
                           double *shares) const
{
    const size_t count = painted.influence.size();
    const int sides = painted.twoSided ? 2 : 1;
    std::vector<double> &held = Scratch().held;
    held.assign(count, 0.0);
    std::fill_n(shares, count, -1.0);
    // Pairs of influences outside the group, and what weighs in them.
    int lockedPairs = 0, otherPairs = 0;
    double locked = 0.0;
    for (int s = 0; s < _skin.elementSize; ++s) {
        if (!(weights[s] > 0.0f) || !std::isfinite(weights[s]))
            continue;
        const int place = painted.placeOf[size_t(indices[s])];
        const bool stays = _skin.IsLocked(indices[s]);
        locked += stays ? double(weights[s]) : 0.0;
        if (place >= 0)
            held[size_t(place)] += double(weights[s]);
        else
            ++(stays ? lockedPairs : otherPairs);
    }
    // An influence on both sides takes the larger change.
    const auto offer = [&](size_t k, double share) {
        if (shares[k] < 0.0 ||
            std::abs(share - held[k]) > std::abs(shares[k] - held[k]))
            shares[k] = share;
    };
    uint8_t flags = 0;
    bool enters[2] = {};
    double wants[2] = {}, wanted = 0.0;
    for (int side = 0; side < sides; ++side) {
        if (!(goals[side] >= 0.0f) || goals[side] == now[side])
            continue;
        double kept = 0.0, free = 0.0;
        bool open = false;
        for (int place : painted.order[side]) {
            const size_t k = size_t(place);
            const bool stays = _skin.IsLocked(painted.influence[k]);
            (stays ? kept : free) += held[k];
            open = open || !stays;
        }
        wants[side] = double(goals[side]) - kept;
        if (!open || wants[side] < 0.0)
            flags |= RigExecSkinRowLocked;
        wants[side] = std::max(0.0, wants[side]);
        if (!open)
            continue;
        if (free > 0.0) {
            for (int place : painted.order[side]) {
                const size_t k = size_t(place);
                if (held[k] > 0.0 && !_skin.IsLocked(painted.influence[k]))
                    offer(k, held[k] / free * wants[side]);
            }
        } else if (wants[side] > 0.0) {
            enters[side] = true;
            wanted += wants[side];
        }
    }
    if (!enters[0] && !enters[1])
        return flags;
    // Members new to the row share evenly the pairs it will have to spare.
    int pairs = lockedPairs;
    for (size_t k = 0; k < count; ++k) {
        const double after = shares[k] >= 0.0 ? shares[k] : held[k];
        pairs += after > 0.0 ? 1 : 0;
        wanted += _skin.IsLocked(painted.influence[k]) ? 0.0 : after;
    }
    if (wanted < 1.0 - locked)
        pairs += otherPairs;
    const auto may = [&](size_t k) {
        return !_skin.IsLocked(painted.influence[k]);
    };
    // Two sides that do not both fit whole get half each.
    int entering = 0;
    for (size_t k = 0; k < count; ++k)
        entering += may(k) && ((enters[0] && (painted.sides[k] & 1)) ||
                               (enters[1] && (painted.sides[k] & 2)))
                        ? 1
                        : 0;
    const int spare = _skin.elementSize - pairs;
    const int each =
        entering <= spare
            ? entering
            : std::max(1, spare / (enters[0] && enters[1] ? 2 : 1));
    for (int side = 0; side < sides; ++side) {
        if (!enters[side])
            continue;
        int members = 0;
        for (int place : painted.order[side])
            members += members < each && may(size_t(place)) ? 1 : 0;
        int in = 0;
        for (int place : painted.order[side])
            if (in < members && may(size_t(place))) {
                offer(size_t(place), wants[side] / double(members));
                ++in;
            }
    }
    return flags;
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

void
RigExecSkinPainter::NeighborAverages(const RigExecSculptTopology &topology,
                                     int point,
                                     const RigExecPaintedInfluences &painted,
                                     float *averages) const
{
    const size_t count = painted.influence.size();
    if (count == 1) {
        *averages = NeighborAverage(topology, point, painted.influence[0]);
        return;
    }
    const RigExecBorrowedSpan<int> ring = topology.Neighbors(point);
    std::vector<double> &sums = Scratch().held;
    sums.assign(count, 0.0);
    const auto add = [&](int p) {
        const size_t first = size_t(p) * size_t(_skin.elementSize);
        for (size_t s = first; s < first + size_t(_skin.elementSize); ++s) {
            const int place = painted.placeOf[size_t(_skin.indices[s])];
            const float w = _skin.weights[s];
            if (place >= 0 && w > 0.0f && std::isfinite(w))
                sums[size_t(place)] += double(w);
        }
    };
    for (int n : ring)
        add(n);
    if (ring.empty())
        add(point);
    const double share = ring.empty() ? 1.0 : double(ring.size());
    for (size_t k = 0; k < count; ++k)
        averages[k] = float(sums[k] / share);
}

} // namespace rigExec
