#include "rigExecMath/weightStroke.h"

#include "rigExecMath/internal/sculptRegion.h"
#include "rigExecMath/internal/weightPaint.h"
#include "rigExecMath/strokeRecord.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>

namespace rigExec {

namespace {
using Kind = RigExecWeightBrushKind;

/// Whether a dab moves the weights on from where they are, rather than
/// setting them by how much of the coat a point has.
bool
Relaxes(Kind kind)
{
    return kind == Kind::Smooth || kind == Kind::Sharpen ||
           kind == Kind::Average;
}

/// What a thread works on for more than two influences.
struct RelaxScratch {
    std::vector<double> goals;
    std::vector<float> averages;
};
RelaxScratch &
Scratch()
{
    thread_local RelaxScratch scratch;
    return scratch;
}
} // namespace

struct RigExecWeightStroke::_Impl {
    RigExecSculptSurface *surface = nullptr;
    float *values = nullptr;
    RigExecSkinTable *skin = nullptr;
    /// Weights per point: 1, or the table's elementSize.
    size_t size = 1;
    RigExecPaintedInfluences painted;
    RigExecWeightBrush brush;
    RigExecWeightStrokeInputs inputs;
    Kind kind = Kind::Add;
    std::vector<float> falloff;
    RigExecSculptPath path;
    RigExecSculptRegion region;

    /// Gradient: where it runs from.
    bool held = false;
    RigExecSculptStamp hold;

    /// The points touched so far, and their state, by place in the stroke.
    std::vector<int> placeOf;
    std::vector<int> touched;
    std::vector<float> startWeights;
    std::vector<int> startIndices;
    /// How much of the brush each has taken, from it and its mirror image.
    std::vector<float> coat, coatAcross;
    std::vector<uint8_t> flags;
    std::vector<char> changed;
    std::vector<int> changes;

    /// Per region point.
    std::vector<int> places, nextIndices;
    std::vector<float> nextWeights, along;
    std::vector<uint8_t> nextFlags;
    RigExecSkinRow meanRow, meanRowAcross;

    RigExecStrokeReport report;
    RigExecSculptTally masked;
    std::vector<int> outIndices, outSkin, oldSkin;
    std::vector<float> outWeights, oldWeights;

    template <class Body> void Each(size_t count, const Body &body) const
    {
        RigExecRunSculptRange(surface->Ranges(), count, 2048,
                              [&body](size_t begin, size_t end) {
                                  for (size_t i = begin; i < end; ++i)
                                      body(i);
                              });
    }
    float *WeightsOf(int p) const
    {
        return (skin ? skin->weights.data() : values) + size_t(p) * size;
    }
    int *IndicesOf(int p) const
    {
        return skin ? skin->indices.data() + size_t(p) * size : nullptr;
    }
    const float *Mask() const
    {
        if (inputs.mask)
            return inputs.mask;
        return surface->Mask().empty() ? nullptr : surface->Mask().data();
    }
    /// Whether the far side paints influences of its own.
    bool TwoSided() const
    {
        return skin && painted.twoSided;
    }

    void Touch()
    {
        const size_t count = region.points.size();
        places.resize(count);
        for (size_t i = 0; i < count; ++i) {
            const int p = region.points[i];
            int &place = placeOf[size_t(p)];
            if (place < 0) {
                place = int(touched.size());
                touched.push_back(p);
                const float *const w = WeightsOf(p);
                startWeights.insert(startWeights.end(), w, w + size);
                if (const int *const index = IndicesOf(p))
                    startIndices.insert(startIndices.end(), index,
                                        index + size);
                coat.push_back(0.0f);
                coatAcross.push_back(0.0f);
                flags.push_back(0);
                changed.push_back(0);
            }
            places[i] = place;
        }
        nextWeights.resize(count * size);
        nextIndices.resize(skin ? count * size : 0);
        nextFlags.assign(count, 0);
    }
    bool Differs(int p, const int *indices, const float *weights) const
    {
        // By the bits, so that going back is exact.
        return std::memcmp(weights, WeightsOf(p), size * sizeof(float)) != 0 ||
               (skin &&
                std::memcmp(indices, IndicesOf(p), size * sizeof(int)) != 0);
    }
    void Put(int place, int p, const int *indices, const float *weights)
    {
        if (!Differs(p, indices, weights))
            return;
        std::copy_n(weights, size, WeightsOf(p));
        if (skin)
            std::copy_n(indices, size, IndicesOf(p));
        if (!changed[size_t(place)]) {
            changed[size_t(place)] = 1;
            changes.push_back(place);
        }
    }
    const int *StartIndices(int place) const
    {
        return skin ? startIndices.data() + size_t(place) * size : nullptr;
    }
    const float *StartWeights(int place) const
    {
        return startWeights.data() + size_t(place) * size;
    }
    void Commit()
    {
        for (size_t i = 0; i < region.points.size(); ++i) {
            Put(places[i], region.points[i],
                skin ? nextIndices.data() + i * size : nullptr,
                nextWeights.data() + i * size);
            flags[size_t(places[i])] |= nextFlags[i];
        }
    }
    void PutBack()
    {
        for (size_t place = 0; place < touched.size(); ++place)
            Put(int(place), touched[place], StartIndices(int(place)),
                StartWeights(int(place)));
    }

    bool Reach(RigExecSculptStamp *stamp)
    {
        const bool any =
            region.Gather(*surface, brush.tip, falloff, Mask(), true, stamp);
        ++report.dabs;
        if (any && inputs.mirror)
            region.Mirror(*inputs.mirror, surface->Points(), Mask());
        masked.Add(region.masked, surface->PointCount());
        return any;
    }

    void Lay(RigExecSculptStamp stamp)
    {
        if (!Reach(&stamp))
            return;
        Touch();
        if (Relaxes(kind)) {
            const float rate =
                RigExecBrushRateKernel(stamp.strength, path.Share());
            const int passes = kind == Kind::Smooth
                                   ? std::min(std::max(brush.iterations, 1), 64)
                                   : 1;
            for (int pass = 0; pass < passes; ++pass) {
                if (skin)
                    RelaxRows(rate);
                else
                    RelaxValues(rate);
                Commit();
            }
        } else {
            LayCoat(stamp.strength);
            Each(region.points.size(), [&](size_t i) { Paint(i); });
            Commit();
        }
        region.Release();
    }

    void LayCoat(float strength)
    {
        const float share = path.Share();
        const bool adds = kind == Kind::Add || kind == Kind::Subtract;
        const float quick = std::min(1.0f, 4.0f * share);
        const auto lay = [&](float amount, float *coat) {
            if (!brush.accumulate)
                *coat = std::max(*coat, amount);
            else if (adds)
                *coat += amount * share;
            else
                *coat = 1.0f - (1.0f - *coat) * (1.0f - amount * quick);
        };
        for (size_t i = 0; i < region.points.size(); ++i) {
            const size_t place = size_t(places[i]);
            if (TwoSided()) {
                lay(strength * region.own[i], &coat[place]);
                lay(strength * region.across[i], &coatAcross[place]);
            } else {
                lay(strength * region.Influence(i), &coat[place]);
            }
        }
    }

    /// The answer for a point the brush has no effect on: a row as it is.
    void Keep(size_t i, const int *indices, const float *weights)
    {
        std::copy_n(weights, size, nextWeights.data() + i * size);
        if (skin)
            std::copy_n(indices, size, nextIndices.data() + i * size);
    }
    /// The point's start with its coat over it.
    void Paint(size_t i)
    {
        const int p = region.points[i], place = places[i];
        const float amount = coat[size_t(place)];
        const float *const start = StartWeights(place);
        if (!(amount > 0.0f) && !(coatAcross[size_t(place)] > 0.0f)) {
            Keep(i, StartIndices(place), start);
            return;
        }
        if (!skin) {
            const float goal =
                kind == Kind::Clone ? inputs.sourceField[p] : brush.value;
            nextWeights[i] =
                RigExecPaintedWeight(kind, RigExecSculptUnit(*start), goal,
                                     std::isfinite(goal) ? amount : 0.0f);
            return;
        }
        const RigExecSkinPainter painter(*skin);
        int *const outIndices_ = nextIndices.data() + i * size;
        float *const outWeights_ = nextWeights.data() + i * size;
        if (kind == Kind::Clone) {
            const RigExecSkinTable &source = *inputs.sourceSkin;
            const size_t first = size_t(p) * size_t(source.elementSize);
            thread_local RigExecSkinRow goal;
            RigExecReadSkinRowKernel(
                source.indices.data() + first, source.weights.data() + first,
                source.elementSize, [this](int k) { return skin->IsLocked(k); },
                &goal);
            nextFlags[i] = painter.Blend(
                StartIndices(place), start, goal,
                double(std::max(amount, coatAcross[size_t(place)])),
                outIndices_, outWeights_);
            return;
        }
        const float amounts[2] = {amount, coatAcross[size_t(place)]};
        float now[2] = {}, goals[2] = {-1.0f, -1.0f};
        for (int side = 0; side < (painted.twoSided ? 2 : 1); ++side) {
            if (!(amounts[side] > 0.0f))
                continue;
            now[side] =
                painter.Total(StartIndices(place), start, painted, side);
            goals[side] = RigExecPaintedWeight(kind, now[side], brush.value,
                                               amounts[side]);
        }
        nextFlags[i] =
            painter.PaintTotals(StartIndices(place), start, painted, now, goals,
                                outIndices_, outWeights_);
    }

    /// Two goals, each with its side's influence, as one.
    static float Meet(float own, float ownWeight, float across,
                      float acrossWeight)
    {
        const float sum = ownWeight + acrossWeight;
        return sum > 0.0f
                   ? own * (ownWeight / sum) + across * (acrossWeight / sum)
                   : 0.0f;
    }

    void RelaxValues(float rate)
    {
        float mean = 0.0f, meanAcross = 0.0f;
        if (kind == Kind::Average) {
            double sums[2] = {}, weights[2] = {};
            for (size_t i = 0; i < region.points.size(); ++i) {
                const double v =
                    double(RigExecSculptUnit(values[region.points[i]]));
                sums[0] += v * double(region.own[i]);
                sums[1] += v * double(region.across[i]);
                weights[0] += double(region.own[i]);
                weights[1] += double(region.across[i]);
            }
            mean = weights[0] > 0.0 ? float(sums[0] / weights[0]) : 0.0f;
            meanAcross = weights[1] > 0.0 ? float(sums[1] / weights[1]) : 0.0f;
        }
        Each(region.points.size(), [&](size_t i) {
            const int p = region.points[i];
            if (!(rate * region.Influence(i) > 0.0f)) {
                Keep(i, nullptr, values + p);
                return;
            }
            const float now = RigExecSculptUnit(values[p]);
            float average = now;
            if (kind == Kind::Average) {
                average =
                    Meet(mean, region.own[i], meanAcross, region.across[i]);
            } else {
                const auto ring = surface->Topology().Neighbors(p);
                double sum = 0.0;
                for (int n : ring)
                    sum += double(RigExecSculptUnit(values[n]));
                if (!ring.empty())
                    average = float(sum / double(ring.size()));
            }
            nextWeights[i] = RigExecRelaxedWeight(kind, now, average,
                                                  rate * region.Influence(i));
        });
    }

    void RelaxRows(float rate)
    {
        const RigExecSkinPainter painter(*skin);
        const auto mean = [&](const std::vector<float> &weights,
                              RigExecSkinRow *row) {
            painter.Mean(
                region.points.size(),
                [&](size_t i, int *p, float *w) {
                    *p = region.points[i];
                    *w = weights[i];
                    return true;
                },
                row);
        };
        if (kind == Kind::Average) {
            mean(region.own, &meanRow);
            meanRowAcross.clear();
            if (inputs.mirror)
                mean(region.across, &meanRowAcross);
        }
        Each(region.points.size(), [&](size_t i) {
            const int p = region.points[i];
            const int *const indices = IndicesOf(p);
            const float *const weights = WeightsOf(p);
            int *const toIndices = nextIndices.data() + i * size;
            float *const toWeights = nextWeights.data() + i * size;
            const float amount = rate * region.Influence(i);
            if (!(amount > 0.0f)) {
                Keep(i, indices, weights);
                return;
            }
            if (brush.allInfluences && kind != Kind::Average) {
                nextFlags[i] = painter.Relax(surface->Topology(), p, kind,
                                             amount, toIndices, toWeights);
                return;
            }
            if (brush.allInfluences) {
                thread_local RigExecSkinRow goal;
                goal.clear();
                const float sum = region.own[i] + region.across[i];
                for (const RigExecSkinRowEntry &e : meanRow)
                    goal.push_back({e.influence,
                                    e.weight * (region.own[i] / sum),
                                    e.locked});
                for (const RigExecSkinRowEntry &e : meanRowAcross) {
                    const float w = e.weight * (region.across[i] / sum);
                    const auto held =
                        std::find_if(goal.begin(), goal.end(),
                                     [&e](const RigExecSkinRowEntry &g) {
                                         return g.influence == e.influence;
                                     });
                    if (held != goal.end())
                        held->weight += w;
                    else
                        goal.push_back({e.influence, w, e.locked});
                }
                nextFlags[i] =
                    painter.Blend(indices, weights, goal, double(amount),
                                  toIndices, toWeights);
                return;
            }
            const size_t count = painted.influence.size();
            const auto goalOf = [&](size_t k, const float *averages) {
                const bool both = !painted.twoSided || painted.sides[k] == 3;
                const bool near = painted.sides[k] == 1;
                const float side = both   ? region.Influence(i)
                                   : near ? region.own[i]
                                          : region.across[i];
                const int which = painted.influence[k];
                const float now = skin->Weight(size_t(p), which);
                float average;
                if (kind != Kind::Average)
                    average = averages ? averages[k]
                                       : painter.NeighborAverage(
                                             surface->Topology(), p, which);
                else if (both)
                    average =
                        Meet(RigExecSkinRowWeightKernel(meanRow, which),
                             region.own[i],
                             RigExecSkinRowWeightKernel(meanRowAcross, which),
                             region.across[i]);
                else
                    average = RigExecSkinRowWeightKernel(
                        near ? meanRow : meanRowAcross, which);
                return side > 0.0f ? double(RigExecRelaxedWeight(
                                         kind, now, average, rate * side))
                                   : -1.0;
            };
            if (count <= 2) {
                double goals[2];
                for (size_t k = 0; k < count; ++k)
                    goals[k] = goalOf(k, nullptr);
                nextFlags[i] = painter.Paint(indices, weights, painted, goals,
                                             toIndices, toWeights);
                return;
            }
            RelaxScratch &scratch = Scratch();
            scratch.goals.resize(count);
            scratch.averages.resize(count);
            if (kind != Kind::Average)
                painter.NeighborAverages(surface->Topology(), p, painted,
                                         scratch.averages.data());
            for (size_t k = 0; k < count; ++k)
                scratch.goals[k] = goalOf(k, scratch.averages.data());
            nextFlags[i] =
                painter.Paint(indices, weights, painted, scratch.goals.data(),
                              toIndices, toWeights);
        });
    }

    void LayGradient(const RigExecSculptSample &sample)
    {
        if (!held) {
            held = true;
            hold = path.At(sample);
        }
        PutBack();
        std::fill(flags.begin(), flags.end(), uint8_t(0));
        if (!(hold.radius > 0.0f))
            return;
        ++report.dabs;
        const RrVec3f to = sample.position, way = to - hold.center;
        const float length = way.GetLengthSq();
        const float strength = path.At(sample).strength;
        region.GatherAlong(*surface, brush.tip, falloff, Mask(), hold.center,
                           to, sample.normal, hold.radius);
        if (inputs.mirror)
            region.Mirror(*inputs.mirror, surface->Points(), Mask());
        masked.Add(region.masked, surface->PointCount());
        Touch();
        along.resize(region.ownCount);
        for (size_t i = 0; i < region.ownCount; ++i) {
            const float t =
                length > 0.0f
                    ? ((surface->Points()[region.points[i]] - hold.center) *
                       way) /
                          length
                    : 0.0f;
            along[i] = brush.value +
                       (brush.endValue - brush.value) * RigExecSculptUnit(t);
        }
        Each(region.points.size(), [&](size_t i) {
            const int p = region.points[i], place = places[i];
            const float ownGoal = i < region.ownCount ? along[i] : 0.0f;
            float acrossGoal = 0.0f;
            if (region.across[i] > 0.0f)
                acrossGoal = along[size_t(
                    region.SlotOf(inputs.mirror->partner[size_t(p)]))];
            const float one =
                Meet(ownGoal, region.own[i], acrossGoal, region.across[i]);
            const float *const start = StartWeights(place);
            if (!(strength * region.Influence(i) > 0.0f)) {
                Keep(i, StartIndices(place), start);
                return;
            }
            if (!skin) {
                nextWeights[i] = RigExecPaintedWeight(
                    Kind::Replace, RigExecSculptUnit(*start), one,
                    strength * region.Influence(i));
                return;
            }
            const RigExecSkinPainter painter(*skin);
            const bool two = painted.twoSided;
            const float amounts[2] = {two ? region.own[i] : region.Influence(i),
                                      region.across[i]};
            const float aims[2] = {two ? ownGoal : one, acrossGoal};
            float now[2] = {}, goals[2] = {-1.0f, -1.0f};
            for (int side = 0; side < (two ? 2 : 1); ++side) {
                if (!(amounts[side] > 0.0f))
                    continue;
                now[side] =
                    painter.Total(StartIndices(place), start, painted, side);
                goals[side] =
                    RigExecPaintedWeight(Kind::Replace, now[side], aims[side],
                                         strength * amounts[side]);
            }
            nextFlags[i] = painter.PaintTotals(
                StartIndices(place), start, painted, now, goals,
                nextIndices.data() + i * size, nextWeights.data() + i * size);
        });
        Commit();
        region.Release();
    }

    /// Puts what \p place holds now, and with \p old what it held at Begin,
    /// in the answer.
    void Tell(int place, bool old)
    {
        const int p = touched[size_t(place)];
        outIndices.push_back(p);
        outWeights.insert(outWeights.end(), WeightsOf(p), WeightsOf(p) + size);
        if (skin)
            outSkin.insert(outSkin.end(), IndicesOf(p), IndicesOf(p) + size);
        if (!old)
            return;
        const float *const was = StartWeights(place);
        oldWeights.insert(oldWeights.end(), was, was + size);
        if (const int *const index = StartIndices(place))
            oldSkin.insert(oldSkin.end(), index, index + size);
    }
    void ClearAnswer()
    {
        outIndices.clear();
        outWeights.clear();
        outSkin.clear();
        oldWeights.clear();
        oldSkin.clear();
    }
    RigExecWeightChange Answer()
    {
        ClearAnswer();
        for (int place : changes) {
            changed[size_t(place)] = 0;
            Tell(place, false);
        }
        changes.clear();
        return {outIndices, outWeights, outSkin, oldWeights, oldSkin};
    }
    void Count(RigExecStrokeReport *to) const
    {
        to->reached = touched.size();
        to->masked = masked.Count();
        to->changed = to->locked = to->unnormalized = 0;
        for (size_t place = 0; place < touched.size(); ++place) {
            const int p = touched[place];
            to->changed +=
                Differs(p, StartIndices(int(place)), StartWeights(int(place)));
            to->locked += (flags[place] & RigExecSkinRowLocked) ? 1 : 0;
            to->unnormalized +=
                skin && !RigExecSkinPainter::SumsToOne(WeightsOf(p), int(size));
        }
    }
    void Close()
    {
        Count(&report);
        masked.Clear();
        region.Release();
        for (int p : touched)
            placeOf[size_t(p)] = -1;
        touched.clear();
        startWeights.clear();
        startIndices.clear();
        coat.clear();
        coatAcross.clear();
        flags.clear();
        changed.clear();
        changes.clear();
        inputs = {};
        surface = nullptr;
        values = nullptr;
        skin = nullptr;
    }

    const char *Begin(RigExecSculptSurface *over, float *field,
                      RigExecSkinTable *table, const int *influences,
                      size_t influenceCount, const RigExecWeightBrush &with,
                      const RigExecWeightStrokeInputs &reads)
    {
        if (surface)
            return "a stroke is already under way";
        if (!over)
            return "there is no surface";
        if (!field && !table && over->PointCount() > 0)
            return "there are no weights to paint";
        if (const char *why = RigExecCheckWeightBrush(with))
            return why;
        if (reads.mirror && reads.mirror->partner.size() != over->PointCount())
            return "the mirror map is for another mesh";
        const Kind effective = RigExecEffectiveWeightKind(with);
        if (table) {
            if (!table->IsValid())
                return "the skin table is not valid";
            if (table->PointCount() != over->PointCount())
                return "the skin table is for another mesh";
            if (const char *why =
                    painted.Set(*table, influences, influenceCount,
                                reads.mirror ? reads.mirrorInfluence : nullptr))
                return why;
            if (effective == Kind::Clone &&
                (!reads.sourceSkin || !reads.sourceSkin->IsValid() ||
                 reads.sourceSkin->PointCount() != over->PointCount() ||
                 reads.sourceSkin->influenceCount != table->influenceCount))
                return "the brush needs a source skin table of the same mesh "
                       "and influences";
        } else if (effective == Kind::Clone && !reads.sourceField) {
            return "the brush needs a source field";
        }
        report = {};
        const RigExecSculptClock clock(&report.seconds);
        surface = over;
        values = field;
        skin = table;
        size = table ? size_t(table->elementSize) : 1;
        brush = with;
        kind = effective;
        inputs = reads;
        held = false;
        if (placeOf.size() != over->PointCount())
            placeOf.assign(over->PointCount(), -1);
        RigExecSampleSculptFalloff(brush.tip, &falloff);
        path.Begin(&brush.tip);
        if (inputs.record) {
            *inputs.record = RigExecStrokeRecord();
            inputs.record->paintsWeights = true;
            inputs.record->weightBrush = with;
            if (table) {
                inputs.record->influence = influences[0];
                if (influenceCount > 1)
                    inputs.record->influences.assign(
                        influences, influences + influenceCount);
            }
        }
        return nullptr;
    }
};

RigExecWeightStroke::RigExecWeightStroke() : _impl(std::make_unique<_Impl>())
{
}

RigExecWeightStroke::~RigExecWeightStroke() = default;

bool
RigExecWeightStroke::Begin(RigExecSculptSurface *surface, float *values,
                           const RigExecWeightBrush &brush,
                           const RigExecWeightStrokeInputs &inputs,
                           std::string *error)
{
    const char *const why =
        _impl->Begin(surface, values, nullptr, nullptr, 0, brush, inputs);
    if (why && error)
        *error = why;
    return !why;
}

bool
RigExecWeightStroke::Begin(RigExecSculptSurface *surface,
                           RigExecSkinTable *skin, int influence,
                           const RigExecWeightBrush &brush,
                           const RigExecWeightStrokeInputs &inputs,
                           std::string *error)
{
    const char *const why = skin ? _impl->Begin(surface, nullptr, skin,
                                                &influence, 1, brush, inputs)
                                 : "there is no skin table";
    if (why && error)
        *error = why;
    return !why;
}

bool
RigExecWeightStroke::Begin(RigExecSculptSurface *surface,
                           RigExecSkinTable *skin,
                           const std::vector<int> &influences,
                           const RigExecWeightBrush &brush,
                           const RigExecWeightStrokeInputs &inputs,
                           std::string *error)
{
    const char *const why =
        skin ? _impl->Begin(surface, nullptr, skin, influences.data(),
                            influences.size(), brush, inputs)
             : "there is no skin table";
    if (why && error)
        *error = why;
    return !why;
}

bool
RigExecWeightStroke::IsActive() const
{
    return _impl->surface != nullptr;
}

RigExecWeightChange
RigExecWeightStroke::Dab(const RigExecSculptSample *samples, size_t count)
{
    _Impl &s = *_impl;
    if (!s.surface || !samples)
        return {};
    const RigExecSculptClock clock(&s.report.seconds);
    if (s.inputs.record)
        std::copy_if(samples, samples + count,
                     std::back_inserter(s.inputs.record->samples),
                     RigExecSculptSampleIsFinite);
    const RigExecSculptSample *last = nullptr;
    for (size_t i = 0; i < count; ++i) {
        if (!RigExecSculptSampleIsFinite(samples[i]))
            continue;
        last = samples + i;
        if (s.kind != Kind::Gradient) {
            s.path.Advance(samples[i], [&s](const RigExecSculptStamp &stamp) {
                s.Lay(stamp);
            });
        } else if (!s.held) {
            s.held = true;
            s.hold = s.path.At(samples[i]);
        }
    }
    if (last && s.kind == Kind::Gradient)
        s.LayGradient(*last);
    return s.Answer();
}

RigExecWeightChange
RigExecWeightStroke::End()
{
    _Impl &s = *_impl;
    if (!s.surface)
        return {};
    {
        const RigExecSculptClock clock(&s.report.seconds);
        s.ClearAnswer();
        // By place, in the order of the points.
        s.places.resize(s.touched.size());
        for (size_t i = 0; i < s.places.size(); ++i)
            s.places[i] = int(i);
        std::sort(s.places.begin(), s.places.end(), [&s](int a, int b) {
            return s.touched[size_t(a)] < s.touched[size_t(b)];
        });
        for (int place : s.places)
            if (s.Differs(s.touched[size_t(place)], s.StartIndices(place),
                          s.StartWeights(place)))
                s.Tell(place, true);
    }
    s.Close();
    return {s.outIndices, s.outWeights, s.outSkin, s.oldWeights, s.oldSkin};
}

RigExecWeightChange
RigExecWeightStroke::Cancel()
{
    _Impl &s = *_impl;
    if (!s.surface)
        return {};
    for (int place : s.changes)
        s.changed[size_t(place)] = 0;
    s.changes.clear();
    s.PutBack();
    s.Answer();
    s.Close();
    return {s.outIndices, s.outWeights, s.outSkin, s.oldWeights, s.oldSkin};
}

RigExecStrokeReport
RigExecWeightStroke::Report() const
{
    RigExecStrokeReport report = _impl->report;
    if (_impl->surface)
        _impl->Count(&report);
    return report;
}

size_t
RigExecWeightStroke::Bytes() const
{
    const _Impl &s = *_impl;
    return s.region.Bytes() + s.masked.Bytes() +
           RigExecSculptBytes(
               s.falloff, s.placeOf, s.touched, s.startWeights, s.startIndices,
               s.coat, s.coatAcross, s.flags, s.changed, s.changes, s.places,
               s.nextIndices, s.nextWeights, s.along, s.nextFlags, s.meanRow,
               s.painted.influence, s.painted.sides, s.painted.placeOf,
               s.painted.order[0], s.painted.order[1], s.meanRowAcross,
               s.outIndices, s.outSkin, s.oldSkin, s.outWeights, s.oldWeights);
}

} // namespace rigExec
