#include "rigExecMath/pointStroke.h"

#include "rigExecMath/internal/sculptRegion.h"
#include "rigExecMath/sculptBrushKernel.h"
#include "rigExecMath/strokeRecord.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <numeric>

namespace rigExec {

namespace {

using Kind = RigExecPointBrushKind;

/// A brush's table entry: what hosts see, and how a stroke runs it.
struct Entry {
    RigExecPointBrushInfo info;
    enum class Motion : uint8_t {
        /// Dabs along the path, each on the surface.
        Laid,
        /// The points under the first sample, moved from where they began.
        Held,
        /// Dabs along the path that carry the points under them.
        Carried,
    } motion;
    /// Works out one push for the dab, which symmetry turns over; the rest
    /// treat each point by itself, on both sides.
    bool framed;
};

constexpr RigExecPointBrushInfo
Info(const char *name, bool drags, bool usesAmount, bool needsBase,
     bool needsSource, bool paintsMask, bool inverts)
{
    RigExecPointBrushInfo info;
    info.name = name;
    info.drags = drags;
    info.usesAmount = usesAmount;
    info.needsBase = needsBase;
    info.needsSource = needsSource;
    info.paintsMask = paintsMask;
    info.inverts = inverts;
    return info;
}

using Motion = Entry::Motion;
// Drags, amount, base, source, mask, inverts.
constexpr Entry kEntries[kRigExecPointBrushKindCount] = {
    {Info("grab", 1, 0, 0, 0, 0, 0), Motion::Held, true},
    {Info("elasticGrab", 1, 0, 0, 0, 0, 0), Motion::Held, true},
    {Info("thumb", 1, 0, 0, 0, 0, 0), Motion::Held, true},
    {Info("snakeHook", 1, 0, 0, 0, 0, 0), Motion::Carried, true},
    {Info("nudge", 0, 0, 0, 0, 0, 0), Motion::Carried, true},
    {Info("twist", 1, 1, 0, 0, 0, 1), Motion::Held, true},
    {Info("scale", 1, 1, 0, 0, 0, 1), Motion::Held, true},
    {Info("draw", 0, 0, 0, 0, 0, 1), Motion::Laid, true},
    {Info("layer", 0, 0, 0, 0, 0, 1), Motion::Laid, false},
    {Info("clay", 0, 0, 0, 0, 0, 1), Motion::Laid, true},
    {Info("inflate", 0, 0, 0, 0, 0, 1), Motion::Laid, false},
    {Info("blob", 0, 0, 0, 0, 0, 1), Motion::Laid, true},
    {Info("crease", 0, 0, 0, 0, 0, 1), Motion::Laid, true},
    {Info("pinch", 0, 0, 0, 0, 0, 1), Motion::Laid, true},
    {Info("flatten", 0, 0, 0, 0, 0, 1), Motion::Laid, true},
    {Info("fill", 0, 0, 0, 0, 0, 1), Motion::Laid, true},
    {Info("scrape", 0, 0, 0, 0, 0, 1), Motion::Laid, true},
    {Info("smooth", 0, 0, 0, 0, 0, 1), Motion::Laid, false},
    {Info("relax", 0, 0, 0, 0, 0, 0), Motion::Laid, false},
    {Info("sharpen", 0, 0, 0, 0, 0, 1), Motion::Laid, false},
    {Info("eraseDelta", 0, 0, 1, 0, 0, 0), Motion::Laid, false},
    {Info("smoothDelta", 0, 0, 1, 0, 0, 0), Motion::Laid, false},
    {Info("amplifyDelta", 0, 0, 1, 0, 0, 1), Motion::Laid, false},
    {Info("clone", 0, 0, 0, 1, 0, 0), Motion::Laid, false},
    {Info("mask", 0, 0, 0, 0, 1, 1), Motion::Laid, false},
    {Info("unmask", 0, 0, 0, 0, 1, 1), Motion::Laid, false},
    {Info("smoothMask", 0, 0, 0, 0, 1, 0), Motion::Laid, false},
};

/// The brush an inverted one is, where that is another brush.
Kind
Inverse(Kind kind)
{
    switch (kind) {
    case Kind::Fill:
        return Kind::Scrape;
    case Kind::Scrape:
        return Kind::Fill;
    case Kind::Smooth:
        return Kind::Sharpen;
    case Kind::Sharpen:
        return Kind::Smooth;
    case Kind::Mask:
        return Kind::Unmask;
    case Kind::Unmask:
        return Kind::Mask;
    default:
        return kind;
    }
}

/// Elastic grab's falloff: whole, but for a fade over the outer quarter.
constexpr float kElasticFade[] = {0.0f, 0.15625f, 0.5f, 0.84375f, 1.0f, 1.0f,
                                  1.0f, 1.0f,     1.0f, 1.0f,     1.0f, 1.0f,
                                  1.0f, 1.0f,     1.0f, 1.0f,     1.0f};
constexpr float kElasticReach = 2.0f;

/// \p v turned by \p angle about the unit \p axis (Rodrigues).
RrVec3f
Turn(const RrVec3f &v, const RrVec3f &axis, double angle)
{
    const double c = std::cos(angle), s = std::sin(angle);
    const RrVec3d a(axis), p(v);
    return RrVec3f(p * c + (a ^ p) * s + a * ((a * p) * (1.0 - c)));
}

} // namespace

const RigExecPointBrushInfo &
RigExecGetPointBrushInfo(RigExecPointBrushKind kind)
{
    const int i = int(kind);
    return kEntries[i < kRigExecPointBrushKindCount ? i : 0].info;
}

RigExecPointBrush
RigExecMakePointBrush(RigExecPointBrushKind kind, float radius)
{
    RigExecPointBrush brush;
    brush.kind = kind;
    brush.tip.radius = radius;
    switch (kind) {
    case Kind::Grab:
    case Kind::ElasticGrab:
    case Kind::Thumb:
    case Kind::Twist:
    case Kind::Scale:
        // Follow the pointer all the way.
        brush.tip.strength = 1.0f;
        break;
    case Kind::SnakeHook:
        brush.tip.strength = 1.0f;
        brush.tip.spacing = 0.1f;
        break;
    case Kind::Nudge:
        brush.tip.spacing = 0.1f;
        break;
    case Kind::Clay:
    case Kind::Fill:
    case Kind::Scrape:
    case Kind::Flatten:
        brush.tip.profile = RigExecFalloffProfile::EaseOut;
        break;
    case Kind::Crease:
        brush.tip.profile = RigExecFalloffProfile::EaseIn;
        break;
    case Kind::Mask:
    case Kind::Unmask:
        brush.tip.strength = 1.0f;
        break;
    default:
        break;
    }
    return brush;
}

struct RigExecPointStroke::_Impl {
    RigExecSculptSurface *surface = nullptr;
    RigExecPointBrush brush;
    RigExecPointStrokeInputs inputs;
    Kind kind = Kind::Draw;
    const Entry *entry = nullptr;
    /// -1 when inverted, for brushes whose inverse is their own reverse.
    float sign = 1.0f;
    bool madeMask = false;
    std::vector<float> falloff;
    RigExecSculptPath path;
    RigExecSculptRegion region;

    /// Held brushes: where the stroke took hold.
    bool held = false;
    RigExecSculptStamp hold;
    RrVec3f holdPosition{0, 0, 0}, axis{0, 0, 0};

    /// RigExecPointStrokeInputs::own as the stroke changes them, and as they
    /// were at the points touched, by place.
    std::vector<std::vector<RrVec3f>> own, ownStart;
    /// The points touched by the stroke that ended, ascending.
    std::vector<int> ended;
    std::vector<int> ownIndices;
    std::vector<RrVec3f> ownDeltas;

    /// The points touched so far, and their state, by place in the stroke.
    std::vector<int> placeOf;
    std::vector<int> touched;
    std::vector<RrVec3f> start;
    std::vector<float> startMask;
    /// Layer: the height laid. Relax: the point it began nearest to.
    std::vector<float> height;
    std::vector<int> home;
    std::vector<char> changed;
    /// Places changed since the last answer.
    std::vector<int> changes;

    /// Per region point.
    std::vector<int> places;
    std::vector<RrVec3f> normals, now, next, turn;
    std::vector<float> nowMask, nextMask;

    RigExecStrokeReport report;
    RigExecSculptTally masked;

    std::vector<int> movedIndices, outIndices;
    std::vector<RrVec3f> movedPoints, outPoints;
    std::vector<float> outMask;

    /// \p grain is a slice's fewest points; less for a dearer body.
    template <class Body>
    void Each(size_t count, const Body &body, size_t grain = 4096) const
    {
        RigExecRunSculptRange(surface->Ranges(), count, grain,
                              [&body](size_t begin, size_t end) {
                                  for (size_t i = begin; i < end; ++i)
                                      body(i);
                              });
    }
    /// Where a point was when the stroke began.
    RrVec3f Began(int p) const
    {
        const int place = placeOf[size_t(p)];
        return place < 0 ? surface->Points()[p] : start[size_t(place)];
    }
    bool PaintsMask() const
    {
        return entry->info.paintsMask;
    }

    void Touch()
    {
        places.resize(region.points.size());
        for (size_t i = 0; i < region.points.size(); ++i) {
            const int p = region.points[i];
            int &place = placeOf[size_t(p)];
            if (place < 0) {
                place = int(touched.size());
                touched.push_back(p);
                changed.push_back(0);
                if (PaintsMask()) {
                    startMask.push_back(surface->_mask[size_t(p)]);
                } else {
                    start.push_back(surface->Points()[p]);
                    for (size_t k = 0; k < own.size(); ++k)
                        ownStart[k].push_back(own[k][size_t(p)]);
                    if (kind == Kind::Layer)
                        height.push_back(0.0f);
                    if (kind == Kind::Relax)
                        home.push_back(p);
                }
            }
            places[i] = place;
        }
    }
    void Note(int place)
    {
        if (!changed[size_t(place)]) {
            changed[size_t(place)] = 1;
            changes.push_back(place);
        }
    }
    /// Moves the region's points to next, but for any that is not finite.
    void Commit()
    {
        movedIndices.clear();
        movedPoints.clear();
        for (size_t i = 0; i < region.points.size(); ++i) {
            const int p = region.points[i];
            if (!(region.Influence(i) > 0.0f) ||
                next[i] == surface->Points()[p] ||
                !RigExecFinitePointKernel(next[i]))
                continue;
            movedIndices.push_back(p);
            movedPoints.push_back(next[i]);
            Note(places[i]);
        }
        if (brush.tip.distance == RigExecSculptDistance::Volume)
            // The next dab looks for its points in the boxes.
            surface->MovePoints(movedIndices.data(), movedPoints.data(),
                                movedIndices.size());
        else
            surface->_MoveLoosely(movedIndices.data(), movedPoints.data(),
                                  movedIndices.size());
    }

    /// The normals of the first \p count points of the region, or of every
    /// \p step th; as the stroke began with \p began.
    void FindNormals(bool began, size_t count, size_t step = 1)
    {
        count = (count + step - 1) / step;
        normals.resize(count);
        Each(
            count,
            [&](size_t i) {
                normals[i] =
                    began ? RigExecPointNormalKernel<RrVec3f>(
                                surface->Topology(), region.points[i * step],
                                [this](int p) { return Began(p); })
                          : surface->Normal(region.points[i * step]);
            },
            1024);
    }
    /// The average place and normal under the dab. Summed in order, so they
    /// do not depend on threads, and over a sample of a large dab, whose
    /// average a thousand points give as well as all.
    void FindPlane(const RigExecSculptStamp &stamp, RrVec3f *place,
                   RrVec3f *normal)
    {
        // Blob reads every normal afterwards.
        const size_t step = kind == Kind::Blob
                                ? 1
                                : std::max<size_t>(region.ownCount / 1024, 1);
        FindNormals(false, region.ownCount, step);
        RrVec3d placeSum(0.0), normalSum(0.0);
        double weight = 0.0;
        for (size_t i = 0; i < region.ownCount; i += step) {
            // A mask holds points still; the surface is where it was.
            const double w = double(region.bare[i]);
            placeSum += RrVec3d(surface->Points()[region.points[i]]) * w;
            normalSum += RrVec3d(normals[i / step]) * w;
            weight += w;
        }
        *place = weight > 0.0 ? RrVec3f(placeSum / weight) : stamp.center;
        *normal = normalSum.GetLength() > 1e-6 * weight
                      ? RrVec3f(normalSum.GetNormalized())
                      : stamp.normal;
    }

    RrVec3f Reflect(RrVec3f v) const
    {
        v[inputs.mirror->axis] = -v[inputs.mirror->axis];
        return v;
    }
    /// Fills next with each point moved from where it is or, with \p began,
    /// was. \p push(i, w) is what the dab does to its own point i at influence
    /// w. A mirrored point gets its partner's push turned over, at the
    /// influence its own mask leaves; \p weigh(i, w) weighs the two pushes
    /// that meet near the seam.
    template <class PushAt, class Weigh>
    void Push(bool began, const PushAt &push, const Weigh &weigh)
    {
        const size_t count = region.points.size();
        next.resize(count);
        Each(count, [&](size_t i) {
            const int p = region.points[i];
            const bool mine = i < region.ownCount;
            RrVec3f d = mine ? push(i, region.own[i]) : RrVec3f(0.0f);
            if (inputs.mirror) {
                const int other = inputs.mirror->partner[size_t(p)];
                const int slot = other < 0 ? -1 : region.SlotOf(other);
                if (slot >= 0 && size_t(slot) < region.ownCount) {
                    const float w = region.across[i];
                    d = RigExecMirrorBlendKernel(
                        d, mine ? weigh(i, region.own[i]) : 0.0f,
                        Reflect(push(size_t(slot), w)), weigh(size_t(slot), w));
                }
            }
            next[i] = (began ? Began(p) : surface->Points()[p]) + d;
        });
    }

    // Held brushes ------------------------------------------------------------

    void TakeHold(const RigExecSculptSample &sample)
    {
        held = true;
        hold = path.At(sample);
        holdPosition = sample.position;
        RigExecSculptTip tip = brush.tip;
        RigExecBorrowedSpan<float> fade(falloff);
        if (kind == Kind::ElasticGrab) {
            hold.radius *= kElasticReach;
            fade = {kElasticFade, std::size(kElasticFade)};
            tip.hardness = 0.0f;
            // The push fades by itself; the walk only keeps it off surfaces
            // that merely lie near.
            if (tip.distance == RigExecSculptDistance::Surface)
                tip.distance = RigExecSculptDistance::Connected;
        }
        const bool any =
            region.Gather(*surface, tip, fade, Mask(), true, &hold);
        ++report.dabs;
        if (!any)
            return;
        if (inputs.mirror)
            region.Mirror(*inputs.mirror, surface->Points(), Mask());
        masked.Add(region.masked, surface->PointCount());
        Touch();
        switch (kind == Kind::Twist ? brush.axis : RigExecSculptAxis::Normal) {
        case RigExecSculptAxis::View:
            axis = hold.view;
            break;
        case RigExecSculptAxis::X:
            axis = RrVec3f(1, 0, 0);
            break;
        case RigExecSculptAxis::Y:
            axis = RrVec3f(0, 1, 0);
            break;
        case RigExecSculptAxis::Z:
            axis = RrVec3f(0, 0, 1);
            break;
        case RigExecSculptAxis::Normal: {
            RrVec3f place;
            FindPlane(hold, &place, &axis);
            break;
        }
        }
        if (!(axis.Normalize() > 0.0f))
            axis = hold.normal;
    }

    void Carry(const RigExecSculptSample &sample)
    {
        if (region.points.empty())
            return;
        const float strength = path.At(sample).strength;
        RrVec3f drag = (sample.position - holdPosition) * strength;
        if (kind == Kind::Thumb)
            drag = RigExecTangentPartKernel(drag, axis);
        const double amount =
            double(sample.amount) * double(sign) * double(strength);
        const float size = 0.5f * hold.radius / kElasticReach;
        // A point taken for want of any within the radius is pulled whole.
        const auto offset = [&](size_t i) {
            return region.tookNearest ? RrVec3f(0.0f)
                                      : Began(region.points[i]) - hold.center;
        };
        const auto push = [&](size_t i, float w) -> RrVec3f {
            const RrVec3f from = Began(region.points[i]) - hold.center;
            switch (kind) {
            case Kind::ElasticGrab:
                return RigExecElasticGrabKernel(offset(i), drag, size) * w;
            case Kind::Twist:
                return Turn(from, axis, amount * double(w)) - from;
            case Kind::Scale:
                return from * std::max(amount * double(w), -1.0);
            default:
                return drag * w;
            }
        };
        Push(true, push, [&](size_t i, float w) {
            if (kind != Kind::ElasticGrab)
                return w;
            float influence = 0.0f;
            RigExecElasticGrabKernel(offset(i), RrVec3f(0.0f), size,
                                     &influence);
            return influence * w;
        });
        Commit();
    }

    // Laid brushes ------------------------------------------------------------

    const float *Mask() const
    {
        return surface->_mask.empty() || PaintsMask() ? nullptr
                                                      : surface->_mask.data();
    }

    void Lay(RigExecSculptStamp stamp)
    {
        const bool carried = entry->motion == Motion::Carried;
        if (carried) {
            // What the pointer carries is what was under it a dab ago.
            if (stamp.motion == RrVec3f(0.0f))
                return;
            stamp.center -= stamp.motion;
        }
        const bool any = region.Gather(*surface, brush.tip, falloff, Mask(),
                                       kind != Kind::SnakeHook, &stamp);
        ++report.dabs;
        if (!any)
            return;
        if (inputs.mirror)
            region.Mirror(*inputs.mirror, surface->Points(), Mask());
        masked.Add(region.masked, surface->PointCount());
        Touch();
        if (PaintsMask()) {
            LayMask(stamp);
        } else if (entry->framed) {
            LayPush(stamp);
        } else {
            LayEach(stamp);
        }
        region.Release();
    }

    void LayPush(const RigExecSculptStamp &stamp)
    {
        const float share = path.Share();
        const float rate = RigExecBrushRateKernel(stamp.strength, share);
        // One dab's rise, so that a pass adds up to the brush's height.
        const float rise =
            kRigExecBrushHeight * stamp.radius * stamp.strength * share;
        RrVec3f place, normal;
        FindPlane(stamp, &place, &normal);
        const RrVec3f up = normal * sign;
        const RrVec3f plane =
            place + normal * (brush.planeOffset * stamp.radius);
        const RrVec3f along = RigExecTangentPartKernel(stamp.motion, normal);
        const auto push = [&](size_t i, float w) -> RrVec3f {
            const RrVec3f p = surface->Points()[region.points[i]];
            const RrVec3f in =
                RigExecTangentPartKernel(stamp.center - p, normal);
            const float below = (plane - p) * normal;
            switch (kind) {
            case Kind::SnakeHook:
                return stamp.motion * (stamp.strength * w);
            case Kind::Nudge:
                return along * (stamp.strength * w);
            case Kind::Draw:
                return up * (rise * w);
            case Kind::Clay:
                return up *
                       (RigExecClayKernel((plane - p) * up, rise, rate) * w);
            case Kind::Blob:
                return normals[i] * (sign * rise * w) -
                       in * (0.25f * sign * rate * w);
            case Kind::Crease:
                return up * (-rise * w) + in * (0.25f * rate * w);
            case Kind::Pinch:
                return in * (0.4f * sign * rate * w);
            case Kind::Flatten:
                // Away from the plane, half as fast, to stay in hand.
                return normal *
                       (below * rate * w * (sign > 0.0f ? 1.0f : -0.5f));
            case Kind::Fill:
                return normal * (std::max(below, 0.0f) * rate * w);
            case Kind::Scrape:
                return normal * (std::min(below, 0.0f) * rate * w);
            default:
                return RrVec3f(0.0f);
            }
        };
        Push(false, push, [](size_t, float w) { return w; });
        Commit();
    }

    void LayEach(const RigExecSculptStamp &stamp)
    {
        const size_t count = region.points.size();
        const float share = path.Share();
        const float rate = RigExecBrushRateKernel(stamp.strength, share);
        const float rise = kRigExecBrushHeight * stamp.radius * stamp.strength;
        const RrVec3f *const at = surface->Points();
        next.resize(count);
        if (!own.empty())
            LayOwn(rate, sign * stamp.strength * share, 1e-5f * stamp.radius);
        switch (kind) {
        case Kind::Layer:
            FindNormals(true, count);
            Each(count, [&](size_t i) {
                float &laid = height[size_t(places[i])];
                laid = std::max(laid, rise * region.Influence(i));
                next[i] = start[size_t(places[i])] + normals[i] * (sign * laid);
            });
            break;
        case Kind::Inflate:
            FindNormals(false, count);
            Each(count, [&](size_t i) {
                next[i] =
                    at[region.points[i]] +
                    normals[i] * (sign * rise * share * region.Influence(i));
            });
            break;
        case Kind::EraseDelta:
        case Kind::Clone: {
            const RrVec3f *const goal =
                kind == Kind::Clone ? inputs.source : inputs.base;
            const float close = 1e-5f * stamp.radius;
            Each(count, [&](size_t i) {
                const RrVec3f to = goal[region.points[i]];
                const RrVec3f p = at[region.points[i]];
                const float w = rate * region.Influence(i);
                next[i] = p + (to - p) * w;
                // Arrive, rather than draw near for ever.
                if (w >= 1.0f || (to - next[i]).GetLengthSq() <= close * close)
                    next[i] = to;
            });
            break;
        }
        case Kind::AmplifyDelta:
            Each(count, [&](size_t i) {
                const RrVec3f p = at[region.points[i]];
                next[i] = p + (p - inputs.base[region.points[i]]) *
                                  (sign * stamp.strength * share *
                                   region.Influence(i));
            });
            break;
        case Kind::Relax:
            Relax(rate);
            break;
        case Kind::SmoothDelta:
            Smooth(rate, inputs.base);
            break;
        case Kind::Sharpen:
            Each(count, [&](size_t i) {
                const int point = region.points[i];
                const RrVec3f p = at[point];
                next[i] = p;
                const auto ring = surface->Topology().Neighbors(point);
                RrVec3f average;
                if (!Average(point, &average,
                             [at](size_t n) { return at + n; }))
                    return;
                float edge = 0.0f;
                for (int n : ring)
                    edge = std::max(edge, (at[n] - p).GetLength());
                next[i] = p + RigExecSharpenKernel(p, average, edge,
                                                   rate * region.Influence(i));
            });
            break;
        default:
            Smooth(rate, nullptr);
        }
        Commit();
    }

    /// Edits every one of own as LayEach does the offsets from the base.
    void LayOwn(float rate, float gain, float close)
    {
        const size_t count = region.points.size();
        next.resize(count);
        now.resize(count);
        for (std::vector<RrVec3f> &offsets : own) {
            if (kind != Kind::SmoothDelta) {
                Each(count, [&](size_t i) {
                    RrVec3f &offset = offsets[size_t(region.points[i])];
                    const float w = region.Influence(i);
                    if (kind == Kind::AmplifyDelta) {
                        offset += offset * (gain * w);
                        return;
                    }
                    offset -= offset * (rate * w);
                    if (rate * w >= 1.0f ||
                        offset.GetLengthSq() <= close * close)
                        offset = RrVec3f(0.0f);
                });
                continue;
            }
            const int passes = std::min(std::max(brush.iterations, 1), 64);
            for (int pass = 0; pass < passes; ++pass) {
                // The offsets hold still while a pass reads them.
                Each(count, [&](size_t i) {
                    const int p = region.points[i];
                    const RrVec3f offset = offsets[size_t(p)];
                    const auto ring = surface->Topology().Neighbors(p);
                    now[i] = offset;
                    if (ring.empty())
                        return;
                    RrVec3f sum(0.0f);
                    for (int n : ring)
                        sum += offsets[size_t(n)];
                    now[i] += (sum / float(ring.size()) - offset) *
                              (rate * region.Influence(i));
                });
                Each(count, [&](size_t i) {
                    offsets[size_t(region.points[i])] = now[i];
                });
            }
        }
    }

    /// The mean of the points round \p point; on a border, of its neighbours
    /// along the border, so that open edges keep their line.
    template <class Read>
    bool Average(int point, RrVec3f *out, const Read &read) const
    {
        const RigExecSculptTopology &topology = surface->Topology();
        const RigExecBorrowedSpan<int> ring = topology.Neighbors(point);
        if (ring.empty())
            return false;
        if (!topology.IsBoundary(point))
            return RigExecRingAverageKernel(ring, read, out);
        RrVec3f sum(0.0f);
        int count = 0;
        for (int n : ring) {
            if (topology.IsBoundaryEdge(point, n)) {
                sum += *read(size_t(n));
                ++count;
            }
        }
        if (count == 0)
            return false;
        *out = sum / float(count);
        return true;
    }

    /// Smooths the points, or with \p base their offsets from it, into next.
    void Smooth(float rate, const RrVec3f *base)
    {
        const size_t count = region.points.size();
        const RrVec3f *const at = surface->Points();
        const bool keep = brush.preserveVolume && !base;
        const RrVec3f still(0.0f);
        now.resize(count);
        turn.resize(keep ? count : 0);
        for (size_t i = 0; i < count; ++i)
            now[i] = at[region.points[i]];
        const int passes = std::min(std::max(brush.iterations, 1), 64);
        for (int pass = 0; pass < passes; ++pass) {
            const auto here = [&](int p) {
                const int slot = region.SlotOf(p);
                return slot < 0 ? at + p : &now[size_t(slot)];
            };
            Each(count, [&](size_t i) {
                const int p = region.points[i];
                const float w = rate * region.Influence(i);
                RrVec3f average;
                next[i] = now[i];
                if (base) {
                    RrVec3f sum(0.0f);
                    const auto ring = surface->Topology().Neighbors(p);
                    if (ring.empty())
                        return;
                    for (int n : ring)
                        sum += *here(n) - base[n];
                    average = base[p] + sum / float(ring.size());
                } else if (!Average(p, &average,
                                    [&](size_t n) { return here(int(n)); })) {
                    return;
                }
                next[i] = now[i] + (average - now[i]) * w;
            });
            if (keep) {
                // Give back what the neighbourhood moved together: that is
                // the shrinking, and the rest is the detail.
                Each(count, [&](size_t i) { turn[i] = next[i] - now[i]; });
                Each(count, [&](size_t i) {
                    const int p = region.points[i];
                    now[i] = next[i];
                    RrVec3f drift;
                    if (!(region.Influence(i) > 0.0f) ||
                        !Average(p, &drift, [&](size_t n) {
                            const int slot = region.SlotOf(int(n));
                            return slot < 0 ? &still : &turn[size_t(slot)];
                        }))
                        return;
                    now[i] = next[i] - (turn[i] + drift) * 0.5f;
                });
                next.swap(now);
            }
            now.swap(next);
        }
        next.swap(now);
    }

    /// Evens out the points and sets each back on the surface as the stroke
    /// found it, walking from the point it was last nearest to.
    void Relax(float rate)
    {
        const size_t count = region.points.size();
        const RrVec3f *const at = surface->Points();
        const RigExecSculptTopology &topology = surface->Topology();
        const auto began = [this](int p) { return Began(p); };
        FindNormals(false, count);
        now.resize(count);
        for (size_t i = 0; i < count; ++i)
            now[i] = at[region.points[i]];
        const int passes = std::min(std::max(brush.iterations, 1), 64);
        for (int pass = 0; pass < passes; ++pass) {
            const auto here = [&](size_t p) {
                const int slot = region.SlotOf(int(p));
                return slot < 0 ? at + p : &now[size_t(slot)];
            };
            Each(
                count,
                [&](size_t i) {
                    const int p = region.points[i];
                    next[i] = now[i];
                    RrVec3f average;
                    if (!(region.Influence(i) > 0.0f) ||
                        (topology.Flags(p) &
                         RigExecSculptTopology::NonManifold) ||
                        IsCorner(p) || !Average(p, &average, here))
                        return;
                    const RrVec3f slide =
                        topology.IsBoundary(p)
                            ? average - now[i]
                            : RigExecTangentPartKernel(average - now[i],
                                                       normals[i]);
                    next[i] = now[i] + slide * (rate * region.Influence(i));
                    if (pass + 1 == passes)
                        next[i] =
                            OntoStart(next[i], topology.IsBoundary(p),
                                      &home[size_t(places[i])], began, now[i]);
                },
                512);
            now.swap(next);
        }
        next.swap(now);
    }
    /// A border point where the border turns by more than 45 degrees, or that
    /// does not lie on one plain border.
    bool IsCorner(int p) const
    {
        const RigExecSculptTopology &topology = surface->Topology();
        if (!topology.IsBoundary(p))
            return false;
        RrVec3f way[2];
        int count = 0;
        for (int n : topology.Neighbors(p)) {
            if (!topology.IsBoundaryEdge(p, n))
                continue;
            if (count < 2)
                way[count] = (Began(n) - Began(p)).GetNormalized();
            ++count;
        }
        return count != 2 || way[0] * way[1] > -0.7071f;
    }
    template <class Read>
    RrVec3f OntoStart(const RrVec3f &p, bool border, int *nearest,
                      const Read &began, const RrVec3f &otherwise) const
    {
        const RigExecSculptTopology &topology = surface->Topology();
        float best = (began(*nearest) - p).GetLengthSq();
        for (int hop = 0; hop < 64; ++hop) {
            const int from = *nearest;
            for (int n : topology.Neighbors(from)) {
                if (border && !topology.IsBoundaryEdge(from, n))
                    continue;
                const float distance = (began(n) - p).GetLengthSq();
                if (distance < best) {
                    best = distance;
                    *nearest = n;
                }
            }
            if (*nearest == from)
                break;
        }
        RrVec3f place = otherwise, found;
        float closest = std::numeric_limits<float>::infinity();
        if (border) {
            for (int n : topology.Neighbors(*nearest)) {
                if (!topology.IsBoundaryEdge(*nearest, n))
                    continue;
                const RrVec3f a = began(*nearest), b = began(n);
                found = RigExecClosestOnSegmentKernel(p, a, b);
                const float distance = (found - p).GetLengthSq();
                if (distance < closest) {
                    closest = distance;
                    place = found;
                }
            }
            return place;
        }
        for (int face : topology.Faces(*nearest)) {
            const float distance = RigExecClosestOnFaceKernel(
                p, topology.Corners(face), began, &found);
            if (distance < closest) {
                closest = distance;
                place = found;
            }
        }
        return place;
    }

    void LayMask(const RigExecSculptStamp &stamp)
    {
        const size_t count = region.points.size();
        const float rate = RigExecBrushRateKernel(stamp.strength, path.Share());
        std::vector<float> &mask = surface->_mask;
        nowMask.resize(count);
        nextMask.resize(count);
        for (size_t i = 0; i < count; ++i)
            nowMask[i] = mask[size_t(region.points[i])];
        const int passes = kind == Kind::SmoothMask
                               ? std::min(std::max(brush.iterations, 1), 64)
                               : 1;
        for (int pass = 0; pass < passes; ++pass) {
            Each(count, [&](size_t i) {
                const float w = rate * region.Influence(i);
                float goal = kind == Kind::Mask ? 1.0f : 0.0f;
                if (kind == Kind::SmoothMask) {
                    const auto ring =
                        surface->Topology().Neighbors(region.points[i]);
                    goal = nowMask[i];
                    if (!ring.empty())
                        RigExecRingAverageKernel(
                            ring,
                            [&](size_t n) {
                                const int slot = region.SlotOf(int(n));
                                return slot < 0 ? &mask[n]
                                                : &nowMask[size_t(slot)];
                            },
                            &goal);
                }
                nextMask[i] =
                    RigExecSculptUnit(nowMask[i] + (goal - nowMask[i]) * w);
            });
            nowMask.swap(nextMask);
        }
        for (size_t i = 0; i < count; ++i) {
            float &value = mask[size_t(region.points[i])];
            if (value != nowMask[i]) {
                value = nowMask[i];
                Note(places[i]);
            }
        }
    }

    /// What changed since the last answer. The dabs of one call share a
    /// refit of the surface's boxes here, since most of their points do too.
    RigExecSculptChange Answer()
    {
        outIndices.clear();
        outPoints.clear();
        outMask.clear();
        for (int place : changes) {
            const int p = touched[size_t(place)];
            changed[size_t(place)] = 0;
            outIndices.push_back(p);
            if (PaintsMask())
                outMask.push_back(surface->_mask[size_t(p)]);
            else
                outPoints.push_back(surface->Points()[p]);
        }
        changes.clear();
        if (!PaintsMask() &&
            brush.tip.distance != RigExecSculptDistance::Volume)
            surface->_Refit(outIndices.data(), outIndices.size());
        return {outIndices, outPoints, outMask};
    }
    size_t CountChanged() const
    {
        size_t count = 0;
        for (size_t i = 0; i < touched.size(); ++i) {
            const size_t p = size_t(touched[i]);
            count += PaintsMask() ? surface->_mask[p] != startMask[i]
                                  : surface->_points[p] != start[i];
        }
        return count;
    }
    void Close(size_t changedCount)
    {
        report.reached = touched.size();
        report.changed = changedCount;
        report.masked = masked.Count();
        masked.Clear();
        region.Release();
        for (int p : touched)
            placeOf[size_t(p)] = -1;
        touched.clear();
        start.clear();
        startMask.clear();
        height.clear();
        home.clear();
        changed.clear();
        changes.clear();
        for (std::vector<RrVec3f> &offsets : ownStart)
            offsets.clear();
        inputs = {};
        surface = nullptr;
    }
};

RigExecPointStroke::RigExecPointStroke() : _impl(std::make_unique<_Impl>())
{
}

RigExecPointStroke::~RigExecPointStroke() = default;

bool
RigExecPointStroke::Begin(RigExecSculptSurface *surface,
                          const RigExecPointBrush &brush,
                          const RigExecPointStrokeInputs &inputs,
                          std::string *error)
{
    _Impl &s = *_impl;
    const auto fail = [error](const char *why) {
        if (error)
            *error = why;
        return false;
    };
    if (s.surface)
        return fail("a stroke is already under way");
    if (!surface)
        return fail("there is no surface");
    if (int(brush.kind) >= kRigExecPointBrushKindCount)
        return fail("there is no such brush");
    if (const char *why = RigExecCheckSculptTip(brush.tip))
        return fail(why);
    if (!std::isfinite(brush.planeOffset))
        return fail("a brush setting is not a finite number");
    const Kind kind = brush.tip.invert ? Inverse(brush.kind) : brush.kind;
    const Entry &entry = kEntries[int(kind)];
    if (entry.info.needsBase && !inputs.base)
        return fail("the brush needs a base shape");
    if (entry.info.needsSource && !inputs.source)
        return fail("the brush needs a source shape");
    if (std::find(inputs.own.begin(), inputs.own.end(), nullptr) !=
        inputs.own.end())
        return fail("a shape's own offsets are missing");
    if (inputs.mirror && inputs.mirror->partner.size() != surface->PointCount())
        return fail("the mirror map is for another mesh");
    s.report = {};
    const RigExecSculptClock clock(&s.report.seconds);
    s.surface = surface;
    s.brush = brush;
    s.inputs = inputs;
    s.kind = kind;
    s.entry = &entry;
    s.sign = brush.tip.invert && kind == brush.kind ? -1.0f : 1.0f;
    s.held = false;
    s.own.resize(entry.info.needsBase ? inputs.own.size() : 0);
    s.ownStart.resize(s.own.size());
    for (size_t k = 0; k < s.own.size(); ++k)
        s.own[k].assign(inputs.own[k], inputs.own[k] + surface->PointCount());
    s.ended.clear();
    s.madeMask = entry.info.paintsMask && surface->_mask.empty();
    if (s.madeMask)
        surface->_mask.assign(surface->PointCount(), 0.0f);
    if (s.placeOf.size() != surface->PointCount())
        s.placeOf.assign(surface->PointCount(), -1);
    RigExecSampleSculptFalloff(brush.tip, &s.falloff);
    s.path.Begin(&s.brush.tip);
    if (inputs.record) {
        *inputs.record = RigExecStrokeRecord();
        inputs.record->pointBrush = brush;
    }
    return true;
}

bool
RigExecPointStroke::IsActive() const
{
    return _impl->surface != nullptr;
}

RigExecSculptChange
RigExecPointStroke::Dab(const RigExecSculptSample *samples, size_t count)
{
    _Impl &s = *_impl;
    if (!s.surface || !samples)
        return {};
    const RigExecSculptClock clock(&s.report.seconds);
    if (s.inputs.record)
        std::copy_if(samples, samples + count,
                     std::back_inserter(s.inputs.record->samples),
                     RigExecSculptSampleIsFinite);
    if (s.entry->motion != Motion::Held) {
        for (size_t i = 0; i < count; ++i)
            if (RigExecSculptSampleIsFinite(samples[i]))
                s.path.Advance(samples[i], [&s](const RigExecSculptStamp &dab) {
                    s.Lay(dab);
                });
        return s.Answer();
    }
    // A held brush depends only on where it took hold and where it is now.
    const RigExecSculptSample *last = nullptr;
    for (size_t i = 0; i < count; ++i) {
        if (!RigExecSculptSampleIsFinite(samples[i]))
            continue;
        if (!s.held)
            s.TakeHold(samples[i]);
        last = samples + i;
    }
    if (last)
        s.Carry(*last);
    return s.Answer();
}

RigExecSculptDeltas
RigExecPointStroke::End()
{
    _Impl &s = *_impl;
    if (!s.surface)
        return {};
    const RigExecSculptClock clock(&s.report.seconds);
    if (s.entry->motion == Motion::Carried) {
        s.path.Finish([&s](const RigExecSculptStamp &dab) { s.Lay(dab); });
        s.Answer();
    }
    s.outIndices.clear();
    s.outPoints.clear();
    s.outMask.clear();
    std::sort(s.touched.begin(), s.touched.end());
    if (!s.own.empty())
        s.ended = s.touched;
    for (size_t k = 0; k < s.own.size(); ++k) {
        // From here on it holds the change at each of ended.
        std::vector<RrVec3f> &offsets = s.own[k];
        s.ownDeltas.clear();
        for (int p : s.touched)
            s.ownDeltas.push_back(offsets[size_t(p)] -
                                  s.ownStart[k][size_t(s.placeOf[size_t(p)])]);
        offsets.swap(s.ownDeltas);
    }
    for (int p : s.touched) {
        const size_t place = size_t(s.placeOf[size_t(p)]);
        if (s.PaintsMask()) {
            const float now = s.surface->_mask[size_t(p)];
            if (now == s.startMask[place])
                continue;
            s.outMask.push_back(now - s.startMask[place]);
        } else {
            const RrVec3f now = s.surface->Points()[p];
            if (now == s.start[place])
                continue;
            s.outPoints.push_back(now - s.start[place]);
        }
        s.outIndices.push_back(p);
    }
    s.Close(s.outIndices.size());
    return {s.outIndices, s.outPoints, s.outMask};
}

RigExecSculptDeltas
RigExecPointStroke::OwnDeltas(size_t k)
{
    _Impl &s = *_impl;
    s.ownIndices.clear();
    s.ownDeltas.clear();
    if (s.surface || k >= s.own.size() || s.ended.empty())
        return {};
    for (size_t i = 0; i < s.ended.size(); ++i) {
        if (s.own[k][i] != RrVec3f(0.0f)) {
            s.ownIndices.push_back(s.ended[i]);
            s.ownDeltas.push_back(s.own[k][i]);
        }
    }
    return {s.ownIndices, s.ownDeltas, {}};
}

RigExecSculptChange
RigExecPointStroke::Cancel()
{
    _Impl &s = *_impl;
    if (!s.surface)
        return {};
    s.own.clear();
    s.outIndices.clear();
    s.outPoints.clear();
    s.outMask.clear();
    for (size_t place = 0; place < s.touched.size(); ++place) {
        const int p = s.touched[place];
        if (s.PaintsMask()) {
            float &now = s.surface->_mask[size_t(p)];
            if (std::memcmp(&now, &s.startMask[place], sizeof(now)) == 0)
                continue;
            now = s.startMask[place];
            s.outMask.push_back(now);
        } else {
            // By the bits, so that going back is exact.
            if (std::memcmp(s.surface->Points() + p, &s.start[place],
                            sizeof(RrVec3f)) == 0)
                continue;
            s.outPoints.push_back(s.start[place]);
        }
        s.outIndices.push_back(p);
    }
    if (s.PaintsMask() && s.madeMask)
        s.surface->_mask.clear();
    s.surface->MovePoints(s.outIndices.data(), s.outPoints.data(),
                          s.outPoints.size());
    s.Close(0);
    return {s.outIndices, s.outPoints, s.outMask};
}

RigExecStrokeReport
RigExecPointStroke::Report() const
{
    RigExecStrokeReport report = _impl->report;
    if (_impl->surface) {
        report.reached = _impl->touched.size();
        report.changed = _impl->CountChanged();
        report.masked = _impl->masked.Count();
    }
    return report;
}

size_t
RigExecPointStroke::Bytes() const
{
    const _Impl &s = *_impl;
    size_t own = RigExecSculptBytes(s.ended, s.ownIndices, s.ownDeltas);
    for (size_t k = 0; k < s.own.size(); ++k)
        own += RigExecSculptBytes(s.own[k]);
    for (const std::vector<RrVec3f> &began : s.ownStart)
        own += RigExecSculptBytes(began);
    return own + s.region.Bytes() + s.masked.Bytes() +
           RigExecSculptBytes(
               s.falloff, s.placeOf, s.touched, s.start, s.startMask, s.height,
               s.home, s.changed, s.changes, s.places, s.normals, s.now, s.next,
               s.turn, s.nowMask, s.nextMask, s.movedIndices, s.outIndices,
               s.movedPoints, s.outPoints, s.outMask);
}

} // namespace rigExec
