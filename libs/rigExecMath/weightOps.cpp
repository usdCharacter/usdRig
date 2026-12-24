#include "rigExecMath/weightOps.h"

#include "rigExecMath/internal/sculptRegion.h"
#include "rigExecMath/internal/weightPaint.h"

#include <algorithm>
#include <cmath>

namespace rigExec {

namespace {
using Kind = RigExecWeightBrushKind;

float
Amount(RigExecWeightAmounts amounts, size_t p)
{
    return amounts ? RigExecSculptUnit(amounts[p]) : 1.0f;
}

/// The point \p p copies from, -1 for none. Never one on its own side, which
/// would be copied to in turn.
int
MirrorSource(const RigExecSculptMirrorMap &map, const RrVec3f *restPoints,
             RigExecMirrorSide side, size_t p)
{
    const int other = map.partner[p];
    const auto copied = [&](size_t q) {
        return (restPoints[q][map.axis] > map.plane) ==
               (side == RigExecMirrorSide::NegativeToPositive);
    };
    return other >= 0 && copied(p) && !copied(size_t(other)) ? other : -1;
}

/// Puts rows back in a table and counts what came of them.
class Rows {
public:
    Rows(RigExecSkinTable *skin, RigExecSkinReport *report)
        : painter(*skin), size(size_t(skin->elementSize)), indices(size),
          weights(size), _skin(skin), _report(report ? report : &_own)
    {
        *_report = {};
    }
    const int *IndicesOf(size_t p) const
    {
        return _skin->indices.data() + p * size;
    }
    const float *WeightsOf(size_t p) const
    {
        return _skin->weights.data() + p * size;
    }
    /// Stores indices and weights as row \p p.
    void Put(size_t p, uint8_t flags)
    {
        const bool same =
            std::equal(indices.begin(), indices.end(), IndicesOf(p)) &&
            std::equal(weights.begin(), weights.end(), WeightsOf(p));
        if (!same) {
            std::copy(indices.begin(), indices.end(),
                      _skin->indices.begin() + ptrdiff_t(p * size));
            std::copy(weights.begin(), weights.end(),
                      _skin->weights.begin() + ptrdiff_t(p * size));
            ++_report->changed;
        }
        Tally(p, flags);
    }
    void Tally(size_t p, uint8_t flags)
    {
        _report->locked += (flags & RigExecSkinRowLocked) ? 1 : 0;
        if (!RigExecSkinPainter::SumsToOne(WeightsOf(p), int(size)))
            ++_report->unnormalized;
    }
    /// Stores \p row as row \p p; \p refill is RigExecLimitSkinRowKernel's.
    void PutRow(size_t p, RigExecSkinRow *row, bool refill = true)
    {
        std::copy_n(IndicesOf(p), size, indices.begin());
        std::copy_n(WeightsOf(p), size, weights.begin());
        if (RigExecWriteSkinRowKernel(row, int(size), indices.data(),
                                      weights.data(), refill))
            Put(p, 0);
        else
            Tally(p, RigExecSkinRowLocked);
    }

    const RigExecSkinPainter painter;
    const size_t size;
    std::vector<int> indices;
    std::vector<float> weights;

private:
    RigExecSkinTable *_skin;
    RigExecSkinReport _own;
    RigExecSkinReport *_report;
};

/// Calls \p from(point, neighbours that count) for each listed point once it
/// has any, from the edge of the list inward; \p set(point) follows a round.
template <class Set>
void
Inward(const RigExecSculptTopology &topology, const int *points, size_t count,
       const Set &set)
{
    std::vector<char> open(topology.PointCount(), 0);
    std::vector<int> left;
    for (size_t i = 0; i < count; ++i) {
        if (points[i] < 0 || size_t(points[i]) >= open.size() ||
            open[size_t(points[i])])
            continue;
        open[size_t(points[i])] = 1;
        left.push_back(points[i]);
    }
    std::sort(left.begin(), left.end());
    std::vector<int> round, ring;
    while (!left.empty()) {
        round.clear();
        size_t kept = 0;
        for (int p : left) {
            ring.clear();
            for (int n : topology.Neighbors(p))
                if (!open[size_t(n)])
                    ring.push_back(n);
            if (ring.empty()) {
                left[kept++] = p;
                continue;
            }
            set(p, ring);
            round.push_back(p);
        }
        if (round.empty())
            return;
        left.resize(kept);
        for (int p : round)
            open[size_t(p)] = 0;
    }
}
} // namespace

bool
RigExecFloodWeights(const RigExecSculptTopology &topology, float *values,
                    const RigExecWeightBrush &brush,
                    RigExecWeightAmounts amounts)
{
    if (RigExecCheckWeightBrush(brush) || !values)
        return false;
    const Kind kind = RigExecEffectiveWeightKind(brush);
    const size_t count = topology.PointCount();
    const float strength = RigExecSculptUnit(brush.tip.strength);
    if (kind == Kind::Gradient || kind == Kind::Clone)
        return true;
    if (kind == Kind::Smooth || kind == Kind::Sharpen) {
        std::vector<float> now(count);
        const int passes = kind == Kind::Smooth
                               ? std::min(std::max(brush.iterations, 1), 1024)
                               : 1;
        for (int pass = 0; pass < passes; ++pass) {
            for (size_t p = 0; p < count; ++p)
                now[p] = RigExecSculptUnit(values[p]);
            for (size_t p = 0; p < count; ++p) {
                const auto ring = topology.Neighbors(int(p));
                double sum = 0.0;
                for (int n : ring)
                    sum += double(now[size_t(n)]);
                if (!ring.empty())
                    values[p] = RigExecRelaxedWeight(
                        kind, now[p], float(sum / double(ring.size())),
                        strength * Amount(amounts, p));
            }
        }
        return true;
    }
    float mean = 0.0f;
    if (kind == Kind::Average) {
        double sum = 0.0, weight = 0.0;
        for (size_t p = 0; p < count; ++p) {
            const double w = double(Amount(amounts, p));
            sum += w * double(RigExecSculptUnit(values[p]));
            weight += w;
        }
        mean = weight > 0.0 ? float(sum / weight) : 0.0f;
    }
    for (size_t p = 0; p < count; ++p) {
        const float amount = strength * Amount(amounts, p);
        const float now = RigExecSculptUnit(values[p]);
        values[p] = kind == Kind::Average
                        ? RigExecRelaxedWeight(kind, now, mean, amount)
                        : RigExecPaintedWeight(kind, now, brush.value, amount);
    }
    return true;
}

void
RigExecMirrorWeights(const RigExecSculptMirrorMap &map,
                     const RrVec3f *restPoints, RigExecMirrorSide side,
                     float *values)
{
    for (size_t p = 0; p < map.partner.size(); ++p) {
        const int other = MirrorSource(map, restPoints, side, p);
        if (other >= 0)
            values[p] = values[other];
    }
}

bool
RigExecPruneWeights(float *values, size_t count, float threshold)
{
    if (!std::isfinite(threshold))
        return false;
    for (size_t p = 0; p < count; ++p)
        if (!(values[p] >= threshold))
            values[p] = 0.0f;
    return true;
}

void
RigExecNormalizeWeights(float *values, size_t count)
{
    float most = 0.0f;
    for (size_t p = 0; p < count; ++p)
        if (std::isfinite(values[p]))
            most = std::max(most, values[p]);
    if (!(most > 0.0f))
        return;
    for (size_t p = 0; p < count; ++p)
        values[p] = RigExecSculptUnit(values[p] / most);
}

void
RigExecHammerWeights(const RigExecSculptTopology &topology, const int *points,
                     size_t count, float *values)
{
    Inward(topology, points, count, [&](int p, const std::vector<int> &ring) {
        double sum = 0.0;
        for (int n : ring)
            sum += double(RigExecSculptUnit(values[n]));
        values[p] = float(sum / double(ring.size()));
    });
}

bool
RigExecFloodWeights(const RigExecSculptTopology &topology,
                    RigExecSkinTable *skin, int influence,
                    const RigExecWeightBrush &brush,
                    RigExecWeightAmounts amounts, RigExecSkinReport *report)
{
    if (RigExecCheckWeightBrush(brush) || !skin || !skin->IsValid() ||
        skin->PointCount() != topology.PointCount() || influence < 0 ||
        influence >= skin->influenceCount)
        return false;
    const Kind kind = RigExecEffectiveWeightKind(brush);
    const size_t count = topology.PointCount();
    const float strength = RigExecSculptUnit(brush.tip.strength);
    Rows rows(skin, report);
    if (kind == Kind::Gradient || kind == Kind::Clone)
        return true;
    RigExecPaintedInfluences painted;
    painted.influence[0] = influence;
    painted.count = 1;
    if (kind == Kind::Smooth || kind == Kind::Sharpen) {
        // Every pass reads the table and fills a second one, then they trade.
        const RigExecSkinTable before = *skin;
        std::vector<int> nextIndices(skin->indices.size());
        std::vector<float> nextWeights(skin->weights.size());
        std::vector<uint8_t> flags(count, 0);
        const int passes = kind == Kind::Smooth
                               ? std::min(std::max(brush.iterations, 1), 1024)
                               : 1;
        for (int pass = 0; pass < passes; ++pass) {
            for (size_t p = 0; p < count; ++p) {
                const float amount = strength * Amount(amounts, p);
                int *const toIndices = nextIndices.data() + p * rows.size;
                float *const toWeights = nextWeights.data() + p * rows.size;
                if (!(amount > 0.0f)) {
                    std::copy_n(rows.IndicesOf(p), rows.size, toIndices);
                    std::copy_n(rows.WeightsOf(p), rows.size, toWeights);
                } else if (brush.allInfluences) {
                    flags[p] |= rows.painter.Relax(
                        topology, int(p), kind, amount, toIndices, toWeights);
                } else {
                    const double goal = double(
                        RigExecRelaxedWeight(kind, skin->Weight(p, influence),
                                             rows.painter.NeighborAverage(
                                                 topology, int(p), influence),
                                             amount));
                    flags[p] |= rows.painter.Paint(rows.IndicesOf(p),
                                                   rows.WeightsOf(p), painted,
                                                   &goal, toIndices, toWeights);
                }
            }
            skin->indices.swap(nextIndices);
            skin->weights.swap(nextWeights);
        }
        // Counted against the table as it came.
        nextIndices = std::move(skin->indices);
        nextWeights = std::move(skin->weights);
        skin->indices = before.indices;
        skin->weights = before.weights;
        for (size_t p = 0; p < count; ++p) {
            std::copy_n(nextIndices.data() + p * rows.size, rows.size,
                        rows.indices.begin());
            std::copy_n(nextWeights.data() + p * rows.size, rows.size,
                        rows.weights.begin());
            rows.Put(p, flags[p]);
        }
        return true;
    }
    RigExecSkinRow mean;
    if (kind == Kind::Average)
        rows.painter.Mean(
            count,
            [&](size_t i, int *p, float *w) {
                *p = int(i);
                *w = Amount(amounts, i);
                return true;
            },
            &mean);
    for (size_t p = 0; p < count; ++p) {
        const float amount = strength * Amount(amounts, p);
        if (!(amount > 0.0f))
            continue;
        if (kind == Kind::Average && brush.allInfluences) {
            rows.Put(p, rows.painter.Blend(rows.IndicesOf(p), rows.WeightsOf(p),
                                           mean, double(amount),
                                           rows.indices.data(),
                                           rows.weights.data()));
            continue;
        }
        const float now = skin->Weight(p, influence);
        const double goal =
            kind == Kind::Average
                ? double(RigExecRelaxedWeight(
                      kind, now, RigExecSkinRowWeightKernel(mean, influence),
                      amount))
                : double(RigExecPaintedWeight(kind, now, brush.value, amount));
        rows.Put(p, rows.painter.Paint(rows.IndicesOf(p), rows.WeightsOf(p),
                                       painted, &goal, rows.indices.data(),
                                       rows.weights.data()));
    }
    return true;
}

bool
RigExecSetSkinWeights(RigExecSkinTable *skin, int influence, const int *points,
                      const float *weights, size_t count, bool grow,
                      bool normalize, RigExecSkinReport *report)
{
    if (!skin || !skin->IsValid() || influence < 0 ||
        influence >= skin->influenceCount ||
        (count && (!points || !weights || skin->elementSize < 1)))
        return false;
    bool full = false;
    const size_t have = skin->PointCount();
    for (size_t i = 0; i < count; ++i) {
        if (points[i] < 0 || size_t(points[i]) >= have ||
            !std::isfinite(weights[i]))
            return false;
        const size_t first = size_t(points[i]) * size_t(skin->elementSize);
        bool room = !(weights[i] > 0.0f);
        for (size_t k = first; !room && k < first + size_t(skin->elementSize);
             ++k)
            room = skin->indices[k] == influence || !(skin->weights[k] > 0.0f);
        full = full || !room;
    }
    if (full && grow && !skin->IsLocked(influence) &&
        !skin->SetElementSize(skin->elementSize + 1))
        return false;
    Rows rows(skin, report);
    RigExecPaintedInfluences painted;
    painted.influence[0] = influence;
    painted.count = 1;
    RigExecSkinRow row;
    for (size_t i = 0; i < count; ++i) {
        const size_t p = size_t(points[i]);
        const double goal = double(RigExecSculptUnit(weights[i]));
        if (normalize) {
            rows.Put(p, rows.painter.Paint(rows.IndicesOf(p), rows.WeightsOf(p),
                                           painted, &goal, rows.indices.data(),
                                           rows.weights.data()));
            continue;
        }
        if (skin->IsLocked(influence)) {
            rows.Tally(p, RigExecSkinRowLocked);
            continue;
        }
        rows.painter.Read(rows.IndicesOf(p), rows.WeightsOf(p), &row);
        row.erase(std::remove_if(row.begin(), row.end(),
                                 [influence](const RigExecSkinRowEntry &e) {
                                     return e.influence == influence;
                                 }),
                  row.end());
        row.push_back({influence, float(goal), false});
        rows.PutRow(p, &row, false);
    }
    return true;
}

bool
RigExecMirrorWeights(const RigExecSculptMirrorMap &map,
                     const RrVec3f *restPoints, RigExecMirrorSide side,
                     const std::vector<int> &mirrorInfluence,
                     RigExecSkinTable *skin, RigExecSkinReport *report)
{
    if (!skin || !skin->IsValid() || !restPoints ||
        skin->PointCount() != map.partner.size() ||
        mirrorInfluence.size() != size_t(skin->influenceCount))
        return false;
    for (int k : mirrorInfluence)
        if (k < 0 || k >= skin->influenceCount)
            return false;
    Rows rows(skin, report);
    RigExecSkinRow goal;
    for (size_t p = 0; p < map.partner.size(); ++p) {
        const int other = MirrorSource(map, restPoints, side, p);
        if (other < 0)
            continue;
        rows.painter.Read(rows.IndicesOf(size_t(other)),
                          rows.WeightsOf(size_t(other)), &goal);
        for (RigExecSkinRowEntry &e : goal) {
            e.influence = mirrorInfluence[size_t(e.influence)];
            e.locked = skin->IsLocked(e.influence);
        }
        rows.Put(p, rows.painter.Blend(rows.IndicesOf(p), rows.WeightsOf(p),
                                       goal, 1.0, rows.indices.data(),
                                       rows.weights.data()));
    }
    return true;
}

bool
RigExecPruneWeights(RigExecSkinTable *skin, float threshold,
                    RigExecSkinReport *report)
{
    if (!skin || !skin->IsValid() || !std::isfinite(threshold))
        return false;
    Rows rows(skin, report);
    RigExecSkinRow row;
    for (size_t p = 0; p < skin->PointCount(); ++p) {
        rows.painter.Read(rows.IndicesOf(p), rows.WeightsOf(p), &row);
        RigExecSkinRowEntry *most = nullptr;
        for (RigExecSkinRowEntry &e : row)
            if (!e.locked && (!most || e.weight > most->weight))
                most = &e;
        for (RigExecSkinRowEntry &e : row)
            if (!e.locked && &e != most && e.weight < threshold)
                e.weight = 0.0f;
        RigExecNormalizeSkinRowKernel(&row);
        rows.PutRow(p, &row);
    }
    return true;
}

bool
RigExecNormalizeWeights(RigExecSkinTable *skin, RigExecSkinReport *report)
{
    return RigExecPruneWeights(skin, 0.0f, report);
}

bool
RigExecLimitInfluences(RigExecSkinTable *skin, int most,
                       RigExecSkinReport *report)
{
    if (!skin || !skin->IsValid() || most < 1)
        return false;
    Rows rows(skin, report);
    RigExecSkinRow row;
    for (size_t p = 0; p < skin->PointCount(); ++p) {
        rows.painter.Read(rows.IndicesOf(p), rows.WeightsOf(p), &row);
        const size_t locks = size_t(std::count_if(
            row.begin(), row.end(),
            [](const RigExecSkinRowEntry &e) { return e.locked; }));
        RigExecLimitSkinRowKernel(int(std::max(locks, size_t(most))), &row);
        RigExecNormalizeSkinRowKernel(&row);
        rows.PutRow(p, &row);
    }
    return true;
}

bool
RigExecHammerWeights(const RigExecSculptTopology &topology, const int *points,
                     size_t count, RigExecSkinTable *skin,
                     RigExecSkinReport *report)
{
    if (!skin || !skin->IsValid() || (count && !points) ||
        skin->PointCount() != topology.PointCount())
        return false;
    Rows rows(skin, report);
    RigExecSkinRow goal;
    Inward(topology, points, count, [&](int p, const std::vector<int> &ring) {
        rows.painter.Mean(
            ring.size(),
            [&](size_t i, int *q, float *w) {
                *q = ring[i];
                *w = 1.0f;
                return true;
            },
            &goal);
        rows.Put(size_t(p),
                 rows.painter.Blend(rows.IndicesOf(size_t(p)),
                                    rows.WeightsOf(size_t(p)), goal, 1.0,
                                    rows.indices.data(), rows.weights.data()));
    });
    return true;
}

} // namespace rigExec
