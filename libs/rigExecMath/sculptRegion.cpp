#include "rigExecMath/internal/sculptRegion.h"

namespace rigExec {

const char *
RigExecCheckSculptTip(const RigExecSculptTip &tip)
{
    for (float value : {tip.radius, tip.strength, tip.hardness,
                        tip.pressureToRadius, tip.pressureToStrength,
                        tip.tiltToStretch, tip.spacing, tip.dabsPerSecond})
        if (!std::isfinite(value))
            return "a brush setting is not a finite number";
    for (float value : tip.curve)
        if (!std::isfinite(value))
            return "the falloff curve has a value that is not finite";
    if (!(tip.radius > 0.0f))
        return "the brush radius is not above zero";
    return nullptr;
}

void
RigExecSampleSculptFalloff(const RigExecSculptTip &tip, std::vector<float> *lut)
{
    if (tip.curve.size() >= 2) {
        // An influence, so within 0 and 1 whatever was drawn.
        lut->resize(tip.curve.size());
        std::transform(tip.curve.begin(), tip.curve.end(), lut->begin(),
                       RigExecSculptUnit);
    } else if (tip.profile == RigExecFalloffProfile::Constant) {
        // Full at the rim too, where the profile's own table ends at 0.
        lut->assign(2, 1.0f);
    } else {
        RigExecFillFalloffLut(tip.profile, RigExecFalloffLutSize, lut);
    }
}

bool
RigExecSculptSampleIsFinite(const RigExecSculptSample &sample)
{
    return RigExecFinitePointKernel(sample.position) &&
           RigExecFinitePointKernel(sample.normal) &&
           RigExecFinitePointKernel(sample.view) &&
           RigExecFinitePointKernel(sample.tilt) &&
           std::isfinite(sample.pressure) && std::isfinite(sample.time) &&
           std::isfinite(sample.amount);
}

bool
RigExecSculptRegion::Gather(const RigExecSculptSurface &surface,
                            const RigExecSculptTip &tip,
                            RigExecBorrowedSpan<float> falloff,
                            const float *mask, bool laid,
                            RigExecSculptStamp *stamp)
{
    Release();
    const RigExecSculptTopology &topology = surface.Topology();
    const RrVec3f *const at = surface.Points();
    if (_slotOf.size() != surface.PointCount())
        _slotOf.assign(surface.PointCount(), -1);
    if (!(stamp->radius > 0.0f))
        return false;
    const RigExecSculptHit hit =
        surface.ClosestPoint(stamp->center, stamp->radius, stamp->normal);
    if (hit) {
        if (laid)
            stamp->center = hit.position;
        if (!(stamp->normal.GetLengthSq() > 0.0f))
            stamp->normal = hit.normal;
    }
    stamp->normal.Normalize();

    // A leaning pen draws the dab out into an ellipse.
    RrVec3f lean = RigExecTangentPartKernel(stamp->tilt, stamp->normal);
    const float leaning = std::min(lean.GetLength(), 1.0f);
    const float stretch = 1.0f + std::max(tip.tiltToStretch, 0.0f) * leaning;
    lean.Normalize();
    const float reach = stamp->radius * stretch;

    if (tip.distance == RigExecSculptDistance::Volume) {
        points.clear();
        _distances.clear();
        surface._VisitInRadius(stamp->center, reach, [this](int p, float d) {
            points.push_back(p);
            _distances.push_back(d);
        });
    } else {
        if (!hit)
            return false;
        const RigExecBorrowedSpan<int> seeds = topology.Corners(hit.face);
        if (tip.distance == RigExecSculptDistance::Surface)
            RigExecMarchSurfaceDistanceKernel(
                topology, at,
                [&](const auto &offer) {
                    for (int seed : seeds)
                        offer(seed, (at[seed] - stamp->center).GetLength());
                },
                reach, _slotOf.data(), &points, &_distances, &_march);
        else
            RigExecFloodWithinReachKernel(topology, at, stamp->center, seeds,
                                          reach, _slotOf.data(), &points,
                                          &_distances);
        for (int p : points)
            _slotOf[size_t(p)] = -1;
    }

    const RigExecFalloffKernelParams fade{RigExecSculptUnit(tip.hardness),
                                          1.0f,
                                          0.0f,
                                          1.0f,
                                          falloff.data(),
                                          falloff.size()};
    RrVec3f view = stamp->view;
    if (!(view.GetLengthSq() > 0.0f))
        view = -stamp->normal;
    view.Normalize();
    const auto inFront = [&](int p) {
        // Fades over the last few degrees before the outline.
        return tip.frontFacesOnly
                   ? RigExecSculptUnit(-(surface.Normal(p) * view) * 5.0f)
                   : 1.0f;
    };
    const size_t seen = points.size();
    bare.resize(seen);
    RigExecRunSculptRange(
        surface.Ranges(), points.size(), 4096, [&](size_t begin, size_t end) {
            for (size_t i = begin; i < end; ++i) {
                const int p = points[i];
                float t = _distances[i] / stamp->radius;
                if (stretch > 1.0f) {
                    const RrVec3f away = RigExecTangentPartKernel(
                        at[p] - stamp->center, stamp->normal);
                    const float square = away.GetLengthSq();
                    const float along = away * lean;
                    const float c =
                        square > 0.0f ? along * along / square : 1.0f;
                    t *= std::sqrt(c / (stretch * stretch) + (1.0f - c));
                }
                _distances[i] = t;
                float w =
                    t <= 1.0f ? RigExecEvaluateFalloffKernel(t, fade) : 0.0f;
                if (w > 0.0f)
                    w *= inFront(p);
                bare[i] = w;
            }
        });
    size_t kept = 0;
    for (size_t i = 0; i < points.size(); ++i) {
        if (!(bare[i] > 0.0f) || !RigExecFinitePointKernel(at[points[i]]))
            continue;
        bare[kept] = bare[i];
        points[kept] = points[i];
        _slotOf[size_t(points[kept])] = int(kept);
        own.push_back(bare[kept] * _Free(points[kept], mask));
        ++kept;
    }
    points.resize(kept);
    bare.resize(kept);
    across.assign(kept, 0.0f);
    ownCount = kept;
    // Only where the radius is empty: a point in it that the falloff or the
    // view rules out stays out, and no other takes its place.
    if (kept == 0 && hit.point >= 0 &&
        std::none_of(_distances.begin(), _distances.begin() + ptrdiff_t(seen),
                     [](float t) { return t < 1.0f; }))
        _TakeNearest(hit.point, inFront(hit.point), mask);
    return ownCount > 0;
}

void
RigExecSculptRegion::GatherAlong(const RigExecSculptSurface &surface,
                                 const RigExecSculptTip &tip,
                                 RigExecBorrowedSpan<float> falloff,
                                 const float *mask, const RrVec3f &from,
                                 const RrVec3f &to, const RrVec3f &normal,
                                 float radius)
{
    Release();
    if (_slotOf.size() != surface.PointCount())
        _slotOf.assign(surface.PointCount(), -1);
    const RigExecFalloffKernelParams fade{RigExecSculptUnit(tip.hardness),
                                          1.0f,
                                          0.0f,
                                          1.0f,
                                          falloff.data(),
                                          falloff.size()};
    bool empty = true;
    surface._VisitInRadius(
        (from + to) * 0.5f, 0.5f * (to - from).GetLength() + radius,
        [&](int p, float) {
            const float t =
                RigExecSegmentDistanceKernel(surface.Points()[p], from, to) /
                radius;
            const float w =
                t <= 1.0f ? RigExecEvaluateFalloffKernel(t, fade) : 0.0f;
            empty = empty && !(t < 1.0f);
            if (!(w > 0.0f))
                return;
            _slotOf[size_t(p)] = int(points.size());
            points.push_back(p);
            bare.push_back(w);
            own.push_back(w * _Free(p, mask));
        });
    across.assign(points.size(), 0.0f);
    ownCount = points.size();
    if (empty && ownCount == 0) {
        const int nearest = surface.ClosestPoint(to, radius, normal).point;
        if (nearest >= 0)
            _TakeNearest(nearest, 1.0f, mask);
    }
}

void
RigExecSculptRegion::_TakeNearest(int point, float influence, const float *mask)
{
    if (!(influence > 0.0f))
        return;
    tookNearest = true;
    _slotOf[size_t(point)] = 0;
    points.push_back(point);
    bare.push_back(influence);
    own.push_back(influence * _Free(point, mask));
    across.push_back(0.0f);
    ownCount = 1;
}

void
RigExecSculptRegion::Mirror(const RigExecSculptMirrorMap &map,
                            const RrVec3f *at, const float *mask)
{
    for (size_t i = 0; i < ownCount; ++i) {
        const int other = map.partner[size_t(points[i])];
        if (other < 0 || !RigExecFinitePointKernel(at[other]))
            continue;
        int &slot = _slotOf[size_t(other)];
        if (slot < 0) {
            slot = int(points.size());
            points.push_back(other);
            own.push_back(0.0f);
            across.push_back(0.0f);
        }
        across[size_t(slot)] = bare[i] * _Free(other, mask);
    }
}

float
RigExecSculptRegion::_Free(int point, const float *mask)
{
    if (!mask || !(mask[point] > 0.0f))
        return 1.0f;
    masked.push_back(point);
    return 1.0f - RigExecSculptUnit(mask[point]);
}

void
RigExecSculptRegion::Release()
{
    for (int p : points)
        _slotOf[size_t(p)] = -1;
    points.clear();
    own.clear();
    bare.clear();
    masked.clear();
    across.clear();
    ownCount = 0;
    tookNearest = false;
}

size_t
RigExecSculptRegion::Bytes() const
{
    return RigExecSculptBytes(points, own, across, bare, masked, _slotOf,
                              _distances, _march.waiting, _march.passed);
}

} // namespace rigExec
