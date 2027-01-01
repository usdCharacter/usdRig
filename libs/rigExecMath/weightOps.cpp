#include "rigExecMath/weightOps.h"

#include "rigExecMath/internal/sculptRegion.h"
#include "rigExecMath/internal/weightPaint.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>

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

/// Calls \p set(point, neighbours that count) for each listed point once it
/// has any, from the edge of the list inward. One it answers false for is
/// tried again after each round. Returns those left over.
template <class Set>
std::vector<int>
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
            if (ring.empty() || !set(p, ring)) {
                left[kept++] = p;
                continue;
            }
            round.push_back(p);
        }
        if (round.empty())
            break;
        left.resize(kept);
        for (int p : round)
            open[size_t(p)] = 0;
    }
    return left;
}

/// Every pass of Smooth or Sharpen on a table, all influences or \p painted.
void
RelaxTable(const RigExecSculptTopology &topology, RigExecSkinTable *skin,
           const RigExecPaintedInfluences &painted, Kind kind, bool all,
           float strength, int iterations, RigExecWeightAmounts amounts,
           Rows *rows)
{
    // Every pass reads the table and fills a second one, then they trade.
    const size_t count = topology.PointCount(), size = rows->size;
    const RigExecSkinTable before = *skin;
    std::vector<int> nextIndices(skin->indices.size());
    std::vector<float> nextWeights(skin->weights.size());
    std::vector<uint8_t> flags(count, 0);
    std::vector<float> averages(painted.influence.size());
    std::vector<double> goals(painted.influence.size());
    const int passes =
        kind == Kind::Smooth ? std::min(std::max(iterations, 1), 1024) : 1;
    for (int pass = 0; pass < passes; ++pass) {
        for (size_t p = 0; p < count; ++p) {
            const float amount = strength * Amount(amounts, p);
            int *const toIndices = nextIndices.data() + p * size;
            float *const toWeights = nextWeights.data() + p * size;
            if (!(amount > 0.0f)) {
                std::copy_n(rows->IndicesOf(p), size, toIndices);
                std::copy_n(rows->WeightsOf(p), size, toWeights);
            } else if (all) {
                flags[p] |= rows->painter.Relax(topology, int(p), kind, amount,
                                                toIndices, toWeights);
            } else {
                rows->painter.NeighborAverages(topology, int(p), painted,
                                               averages.data());
                for (size_t k = 0; k < goals.size(); ++k)
                    goals[k] = double(RigExecRelaxedWeight(
                        kind, skin->Weight(p, painted.influence[k]),
                        averages[k], amount));
                flags[p] |= rows->painter.Paint(
                    rows->IndicesOf(p), rows->WeightsOf(p), painted,
                    goals.data(), toIndices, toWeights);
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
        std::copy_n(nextIndices.data() + p * size, size, rows->indices.begin());
        std::copy_n(nextWeights.data() + p * size, size, rows->weights.begin());
        rows->Put(p, flags[p]);
    }
}

/// An operation on a group: what it started from, and its report.
class Group {
public:
    Group(RigExecSkinTable *skin, RigExecGroupReport *report)
        : before(*skin), _skin(skin), _report(report ? report : &_own)
    {
        *_report = {};
    }
    /// Takes the influences, each once. False when the table lacks one.
    bool Take(const std::vector<int> &influences)
    {
        if (!influences.empty() &&
            painted.Set(before, influences.data(), influences.size()))
            return false;
        for (int k : painted.influence)
            _report->influences.push_back({k});
        return true;
    }
    bool Has(int influence) const
    {
        return !painted.influence.empty() &&
               painted.placeOf[size_t(influence)] >= 0;
    }
    void Skip(size_t place, RigExecInfluenceOutcome why)
    {
        _report->influences[place].outcome = why;
    }
    void SkipLocked()
    {
        for (size_t k = 0; k < painted.influence.size(); ++k)
            if (before.IsLocked(painted.influence[k]))
                Skip(k, RigExecInfluenceOutcome::Locked);
    }
    void Stick(size_t p)
    {
        _report->stuck.push_back(int(p));
    }
    /// Compares the table with what it was. \p mirrorInfluence, or null.
    void Finish(const std::vector<int> *mirrorInfluence = nullptr)
    {
        RigExecGroupReport &r = *_report;
        const size_t size = size_t(before.elementSize);
        const size_t count =
            painted.influence.empty() ? 0 : before.PointCount();
        for (size_t p = 0; p < count; ++p) {
            const size_t first = p * size;
            const int *const i0 = before.indices.data() + first;
            const int *const i1 = _skin->indices.data() + first;
            const float *const w0 = before.weights.data() + first;
            const float *const w1 = _skin->weights.data() + first;
            if (std::memcmp(i0, i1, size * sizeof(int)) == 0 &&
                std::memcmp(w0, w1, size * sizeof(float)) == 0)
                continue;
            r.points.push_back(int(p));
            r.indices.insert(r.indices.end(), i1, i1 + size);
            r.weights.insert(r.weights.end(), w1, w1 + size);
            r.oldIndices.insert(r.oldIndices.end(), i0, i0 + size);
            r.oldWeights.insert(r.oldWeights.end(), w0, w0 + size);
            const auto moved = [&](int k) {
                return before.Weight(p, k) != _skin->Weight(p, k);
            };
            for (RigExecInfluenceResult &result : r.influences) {
                const int across =
                    mirrorInfluence
                        ? (*mirrorInfluence)[size_t(result.influence)]
                        : -1;
                result.touched +=
                    moved(result.influence) || (across >= 0 && moved(across));
            }
        }
        for (RigExecInfluenceResult &result : r.influences)
            if (result.outcome == RigExecInfluenceOutcome::Unchanged &&
                result.touched > 0)
                result.outcome = RigExecInfluenceOutcome::Changed;
        r.changed = r.points.size();
        std::sort(r.stuck.begin(), r.stuck.end());
    }

    const RigExecSkinTable before;
    RigExecPaintedInfluences painted;

private:
    RigExecSkinTable *_skin;
    RigExecGroupReport _own;
    RigExecGroupReport *_report;
};

/// How far a weight may end from what was asked before that is told.
constexpr double kStuckTolerance = 1e-4;

/// Turns one sum an influence into shares of \p points, heaviest first.
std::vector<RigExecInfluenceShare>
Shares(std::vector<RigExecInfluenceShare> *all, const std::vector<double> &sums,
       size_t points)
{
    std::vector<RigExecInfluenceShare> out;
    for (size_t k = 0; k < all->size(); ++k) {
        RigExecInfluenceShare share = (*all)[k];
        if (share.points == 0)
            continue;
        share.influence = int(k);
        share.mean = float(sums[k] / double(points));
        out.push_back(share);
    }
    std::stable_sort(
        out.begin(), out.end(),
        [](const RigExecInfluenceShare &a, const RigExecInfluenceShare &b) {
            return a.mean > b.mean;
        });
    return out;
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
        return true;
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
    painted.Set(*skin, &influence, 1);
    if (kind == Kind::Smooth || kind == Kind::Sharpen) {
        RelaxTable(topology, skin, painted, kind, brush.allInfluences, strength,
                   brush.iterations, amounts, &rows);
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
    painted.Set(*skin, &influence, 1);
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
        return true;
    });
    return true;
}

const char *
RigExecInfluenceOutcomeName(RigExecInfluenceOutcome outcome)
{
    static constexpr const char *names[] = {"changed", "unchanged", "locked",
                                            "noOtherSide"};
    return size_t(outcome) < std::size(names) ? names[size_t(outcome)] : "";
}

bool
RigExecRemoveInfluences(const RigExecSculptTopology &topology,
                        RigExecSkinTable *skin,
                        const std::vector<int> &influences,
                        RigExecGroupReport *report)
{
    if (!skin || !skin->IsValid() ||
        skin->PointCount() != topology.PointCount())
        return false;
    Group group(skin, report);
    if (!group.Take(influences))
        return false;
    group.SkipLocked();
    Rows rows(skin, report);
    const auto goes = [&](const RigExecSkinRowEntry &e) {
        return !e.locked && group.Has(e.influence);
    };
    // What a row keeps, once the group's weights are out of it.
    const auto others = [&](const RigExecSkinRow &row) {
        double sum = 0.0;
        for (const RigExecSkinRowEntry &e : row)
            sum += e.locked || goes(e) ? 0.0 : double(e.weight);
        return sum > double(kRigExecFloatWeightSumEpsilon);
    };
    const auto drop = [&](RigExecSkinRow *row) {
        row->erase(std::remove_if(row->begin(), row->end(), goes), row->end());
    };
    RigExecSkinRow row, goal;
    std::vector<int> bare;
    const size_t count = influences.empty() ? 0 : skin->PointCount();
    for (size_t p = 0; p < count; ++p) {
        rows.painter.Read(rows.IndicesOf(p), rows.WeightsOf(p), &row);
        if (std::none_of(row.begin(), row.end(), goes))
            continue;
        if (!others(row) && RigExecSkinRowRoomKernel(row) > 0.0) {
            bare.push_back(int(p));
            continue;
        }
        drop(&row);
        RigExecNormalizeSkinRowKernel(&row);
        rows.PutRow(p, &row);
    }
    const auto left =
        Inward(topology, bare.data(), bare.size(),
               [&](int p, const std::vector<int> &ring) {
                   rows.painter.Mean(
                       ring.size(),
                       [&](size_t i, int *q, float *w) {
                           *q = ring[i];
                           *w = 1.0f;
                           return true;
                       },
                       &goal);
                   if (!others(goal))
                       return false;
                   drop(&goal);
                   rows.painter.Read(rows.IndicesOf(size_t(p)),
                                     rows.WeightsOf(size_t(p)), &row);
                   drop(&row);
                   RigExecBlendSkinRowKernel(goal, 1.0, &row);
                   rows.PutRow(size_t(p), &row);
                   return true;
               });
    for (int p : left)
        group.Stick(size_t(p));
    group.Finish();
    return true;
}

bool
RigExecPruneInfluences(RigExecSkinTable *skin,
                       const std::vector<int> &influences, float threshold,
                       RigExecGroupReport *report)
{
    if (!skin || !skin->IsValid() || !std::isfinite(threshold))
        return false;
    Group group(skin, report);
    if (!group.Take(influences))
        return false;
    group.SkipLocked();
    Rows rows(skin, report);
    RigExecSkinRow row;
    const size_t count = influences.empty() ? 0 : skin->PointCount();
    for (size_t p = 0; p < count; ++p) {
        rows.painter.Read(rows.IndicesOf(p), rows.WeightsOf(p), &row);
        const RigExecSkinRowEntry *most = nullptr;
        for (const RigExecSkinRowEntry &e : row)
            if (!e.locked && (!most || e.weight > most->weight))
                most = &e;
        bool drops = false;
        for (RigExecSkinRowEntry &e : row) {
            if (e.locked || !group.Has(e.influence) || !(e.weight < threshold))
                continue;
            if (&e == most) {
                group.Stick(p);
                continue;
            }
            e.weight = 0.0f;
            drops = true;
        }
        if (!drops)
            continue;
        RigExecNormalizeSkinRowKernel(&row);
        rows.PutRow(p, &row);
    }
    group.Finish();
    return true;
}

bool
RigExecSmoothInfluences(const RigExecSculptTopology &topology,
                        RigExecSkinTable *skin,
                        const std::vector<int> &influences, float strength,
                        int iterations, RigExecWeightAmounts amounts,
                        RigExecGroupReport *report)
{
    if (!skin || !skin->IsValid() || !std::isfinite(strength) ||
        skin->PointCount() != topology.PointCount())
        return false;
    Group group(skin, report);
    if (!group.Take(influences))
        return false;
    group.SkipLocked();
    Rows rows(skin, report);
    if (!influences.empty())
        RelaxTable(topology, skin, group.painted, Kind::Smooth, false,
                   RigExecSculptUnit(strength), iterations, amounts, &rows);
    group.Finish();
    return true;
}

bool
RigExecMirrorInfluences(const RigExecSculptMirrorMap &map,
                        const RrVec3f *restPoints, RigExecMirrorSide side,
                        const std::vector<int> &mirrorInfluence,
                        const std::vector<int> &influences,
                        RigExecSkinTable *skin, RigExecGroupReport *report)
{
    if (!skin || !skin->IsValid() || !restPoints ||
        skin->PointCount() != map.partner.size() ||
        mirrorInfluence.size() != size_t(skin->influenceCount))
        return false;
    for (int k : mirrorInfluence)
        if (k < -1 || k >= skin->influenceCount)
            return false;
    Group group(skin, report);
    if (!group.Take(influences))
        return false;
    const RigExecSkinTable &before = group.before;
    const size_t count = before.PointCount(), size = size_t(before.elementSize);

    // Where each influence has most of its weight.
    std::vector<double> lean(size_t(before.influenceCount), 0.0);
    std::vector<uint8_t> holds(lean.size(), 0);
    for (size_t p = 0; p < count; ++p) {
        if (map.partner[p] == int(p))
            continue;
        const double sign = restPoints[p][map.axis] > map.plane ? 1.0 : -1.0;
        for (size_t s = p * size; s < (p + 1) * size; ++s) {
            if (!(before.weights[s] > 0.0f) ||
                !std::isfinite(before.weights[s]))
                continue;
            lean[size_t(before.indices[s])] += sign * double(before.weights[s]);
            holds[size_t(before.indices[s])] = 1;
        }
    }
    // For each way across, the influences written and whose weight each takes.
    struct Way {
        std::vector<int> from, to;
        RigExecPaintedInfluences painted;
    };
    Way ways[2];
    std::vector<uint8_t> done(lean.size(), 0);
    const auto copy = [&](int from, int to, RigExecMirrorSide way) {
        if (done[size_t(to)] || before.IsLocked(to))
            return;
        done[size_t(to)] = 1;
        ways[size_t(way)].from.push_back(from);
        ways[size_t(way)].to.push_back(to);
    };
    for (size_t k = 0; k < group.painted.influence.size(); ++k) {
        const int from = group.painted.influence[k];
        const int to = mirrorInfluence[size_t(from)];
        if (to < 0) {
            group.Skip(k, RigExecInfluenceOutcome::NoOtherSide);
            continue;
        }
        if (before.IsLocked(to)) {
            group.Skip(k, RigExecInfluenceOutcome::Locked);
            continue;
        }
        const bool both = group.Has(to);
        if (!holds[size_t(from)] && !(both && holds[size_t(to)]))
            continue;
        const double most = both ? 0.0 : lean[size_t(from)];
        const RigExecMirrorSide way =
            most > 0.0   ? RigExecMirrorSide::PositiveToNegative
            : most < 0.0 ? RigExecMirrorSide::NegativeToPositive
                         : side;
        copy(from, to, way);
        copy(to, from, way);
    }
    Rows rows(skin, report);
    for (Way &way : ways)
        if (!way.to.empty())
            way.painted.Set(before, way.to.data(), way.to.size());
    std::vector<double> goals;
    RigExecSkinRow row, goal;
    for (size_t p = 0; p < count; ++p) {
        int other = -1;
        const Way *across = nullptr;
        for (RigExecMirrorSide each : {RigExecMirrorSide::PositiveToNegative,
                                       RigExecMirrorSide::NegativeToPositive}) {
            const int from = MirrorSource(map, restPoints, each, p);
            if (from >= 0) {
                other = from;
                across = &ways[size_t(each)];
            }
        }
        if (other < 0 || across->to.empty())
            continue;
        const RigExecPaintedInfluences &painted = across->painted;
        goals.resize(across->to.size());
        double wanted = 0.0;
        for (size_t k = 0; k < goals.size(); ++k) {
            goals[k] = double(before.Weight(size_t(other), across->from[k]));
            wanted += goals[k];
        }
        rows.painter.Read(rows.IndicesOf(p), rows.WeightsOf(p), &row);
        double rest = 0.0;
        for (const RigExecSkinRowEntry &e : row)
            rest += e.locked || painted.placeOf[size_t(e.influence)] >= 0
                        ? 0.0
                        : double(e.weight);
        uint8_t flags;
        if (!row.empty() && !(rest > double(kRigExecFloatWeightSumEpsilon)) &&
            wanted + kStuckTolerance < RigExecSkinRowRoomKernel(row)) {
            rows.painter.Read(before.indices.data() + size_t(other) * size,
                              before.weights.data() + size_t(other) * size,
                              &goal);
            for (RigExecSkinRowEntry &e : goal) {
                e.influence = mirrorInfluence[size_t(e.influence)];
                e.locked = e.influence < 0 || skin->IsLocked(e.influence);
            }
            flags = rows.painter.Blend(rows.IndicesOf(p), rows.WeightsOf(p),
                                       goal, 1.0, rows.indices.data(),
                                       rows.weights.data());
        } else {
            flags = rows.painter.Paint(
                rows.IndicesOf(p), rows.WeightsOf(p), painted, goals.data(),
                rows.indices.data(), rows.weights.data());
        }
        rows.Put(p, flags);
        for (size_t k = 0; k < goals.size(); ++k) {
            if (std::abs(double(skin->Weight(p, across->to[k])) - goals[k]) >
                kStuckTolerance) {
                group.Stick(p);
                break;
            }
        }
    }
    group.Finish(&mirrorInfluence);
    return true;
}

bool
RigExecCopyInfluences(const RigExecSkinTable &skin,
                      const std::vector<int> &influences,
                      RigExecInfluenceClip *clip)
{
    RigExecPaintedInfluences group;
    if (!clip || !skin.IsValid() ||
        group.Set(skin, influences.data(), influences.size()))
        return false;
    *clip = {};
    clip->influences = group.influence;
    clip->pointCount = skin.PointCount();
    std::vector<float> row(group.influence.size());
    const size_t size = size_t(skin.elementSize);
    for (size_t p = 0; p < clip->pointCount; ++p) {
        std::fill(row.begin(), row.end(), 0.0f);
        bool any = false;
        for (size_t s = p * size; s < (p + 1) * size; ++s) {
            const int place = group.placeOf[size_t(skin.indices[s])];
            const float w = skin.weights[s];
            if (place < 0 || !(w > 0.0f) || !std::isfinite(w))
                continue;
            row[size_t(place)] += w;
            any = true;
        }
        if (!any)
            continue;
        clip->points.push_back(int(p));
        clip->weights.insert(clip->weights.end(), row.begin(), row.end());
    }
    return true;
}

bool
RigExecPasteInfluences(const RigExecInfluenceClip &clip, RigExecSkinTable *skin,
                       const std::vector<int> &influences,
                       RigExecGroupReport *report)
{
    const size_t held = clip.influences.size();
    if (!skin || !skin->IsValid() || held == 0 ||
        clip.pointCount != skin->PointCount() ||
        clip.weights.size() != clip.points.size() * held)
        return false;
    for (size_t i = 0; i < clip.points.size(); ++i)
        if (clip.points[i] < 0 || size_t(clip.points[i]) >= clip.pointCount ||
            (i > 0 && clip.points[i] <= clip.points[i - 1]))
            return false;
    for (float w : clip.weights)
        if (!std::isfinite(w))
            return false;
    Group group(skin, report);
    if (!group.Take(influences))
        return false;
    group.SkipLocked();
    const RigExecPaintedInfluences &painted = group.painted;
    const size_t members = painted.influence.size();
    const bool each = members == held;
    bool open = false;
    for (int k : painted.influence)
        open = open || !skin->IsLocked(k);
    Rows rows(skin, report);
    std::vector<double> goals(members);
    size_t next = 0;
    for (size_t p = 0; open && p < clip.pointCount; ++p) {
        const float *from = nullptr;
        if (next < clip.points.size() && size_t(clip.points[next]) == p)
            from = clip.weights.data() + next++ * held;
        float total = 0.0f;
        for (size_t k = 0; from && k < held; ++k)
            total += RigExecSculptUnit(from[k]);
        total = std::min(total, 1.0f);
        const float now = rows.painter.Total(rows.IndicesOf(p),
                                             rows.WeightsOf(p), painted, 0);
        if (!from && !(now > 0.0f))
            continue;
        uint8_t flags;
        if (each) {
            for (size_t k = 0; k < members; ++k)
                goals[k] = skin->IsLocked(painted.influence[k]) ? -1.0
                           : from ? double(RigExecSculptUnit(from[k]))
                                  : 0.0;
            flags = rows.painter.Paint(
                rows.IndicesOf(p), rows.WeightsOf(p), painted, goals.data(),
                rows.indices.data(), rows.weights.data());
        } else {
            flags = rows.painter.PaintTotals(
                rows.IndicesOf(p), rows.WeightsOf(p), painted, &now, &total,
                rows.indices.data(), rows.weights.data());
        }
        rows.Put(p, flags);
        bool missed = false;
        if (each) {
            for (size_t k = 0; k < members; ++k)
                missed =
                    missed ||
                    (goals[k] >= 0.0 &&
                     std::abs(double(skin->Weight(p, painted.influence[k])) -
                              goals[k]) > kStuckTolerance);
        } else {
            missed = std::abs(double(rows.painter.Total(rows.IndicesOf(p),
                                                        rows.WeightsOf(p),
                                                        painted, 0)) -
                              double(total)) > kStuckTolerance;
        }
        if (missed)
            group.Stick(p);
    }
    group.Finish();
    return true;
}

bool
RigExecGroupWeights(const RigExecSkinTable &skin,
                    const std::vector<int> &influences, float *values)
{
    if (!skin.IsValid() || (!values && skin.PointCount() > 0))
        return false;
    const size_t count = skin.PointCount(), size = size_t(skin.elementSize);
    RigExecPaintedInfluences group;
    if (influences.empty()) {
        std::fill_n(values, count, 0.0f);
        return true;
    }
    if (group.Set(skin, influences.data(), influences.size()))
        return false;
    for (size_t p = 0; p < count; ++p) {
        float sum = 0.0f;
        for (size_t s = p * size; s < (p + 1) * size; ++s)
            if (group.placeOf[size_t(skin.indices[s])] >= 0 &&
                skin.weights[s] > 0.0f && std::isfinite(skin.weights[s]))
                sum += skin.weights[s];
        values[p] = sum;
    }
    return true;
}

std::vector<RigExecInfluenceShare>
RigExecInfluencesAt(const RigExecSkinTable &skin, const int *points,
                    size_t count)
{
    if (!skin.IsValid() || !points)
        return {};
    std::vector<RigExecInfluenceShare> all(size_t(skin.influenceCount));
    std::vector<double> sums(all.size(), 0.0);
    const RigExecSkinPainter painter(skin);
    const size_t size = size_t(skin.elementSize);
    RigExecSkinRow row;
    size_t used = 0;
    for (size_t i = 0; i < count; ++i) {
        if (points[i] < 0 || size_t(points[i]) >= skin.PointCount())
            continue;
        ++used;
        painter.Read(skin.indices.data() + size_t(points[i]) * size,
                     skin.weights.data() + size_t(points[i]) * size, &row);
        for (const RigExecSkinRowEntry &e : row) {
            RigExecInfluenceShare &share = all[size_t(e.influence)];
            ++share.points;
            share.most = std::max(share.most, e.weight);
            sums[size_t(e.influence)] += double(e.weight);
        }
    }
    return Shares(&all, sums, used);
}

std::vector<RigExecInfluenceShare>
RigExecInfluencesBeside(const RigExecSkinTable &skin,
                        const std::vector<int> &influences, float threshold)
{
    std::vector<float> total(skin.IsValid() ? skin.PointCount() : 0);
    if (total.empty() || !std::isfinite(threshold) ||
        !RigExecGroupWeights(skin, influences, total.data()))
        return {};
    std::vector<int> points;
    for (size_t p = 0; p < total.size(); ++p)
        if (total[p] > threshold)
            points.push_back(int(p));
    std::vector<RigExecInfluenceShare> out =
        RigExecInfluencesAt(skin, points.data(), points.size());
    out.erase(std::remove_if(out.begin(), out.end(),
                             [&](const RigExecInfluenceShare &share) {
                                 return !(share.most > threshold) ||
                                        std::find(influences.begin(),
                                                  influences.end(),
                                                  share.influence) !=
                                            influences.end();
                             }),
              out.end());
    return out;
}

} // namespace rigExec
