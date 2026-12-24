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
        *lut = tip.curve;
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
    own.resize(points.size());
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
                float w =
                    t <= 1.0f ? RigExecEvaluateFalloffKernel(t, fade) : 0.0f;
                if (mask)
                    w *= 1.0f - RigExecSculptUnit(mask[p]);
                if (tip.frontFacesOnly && w > 0.0f) {
                    // Fades over the last few degrees before the outline.
                    const float facing = -(surface.Normal(p) * view);
                    w *= RigExecSculptUnit(facing * 5.0f);
                }
                own[i] = w;
            }
        });
    size_t kept = 0;
    for (size_t i = 0; i < points.size(); ++i) {
        if (mask && mask[points[i]] > 0.0f && _distances[i] <= reach)
            masked.push_back(points[i]);
        if (!(own[i] > 0.0f) || !RigExecFinitePointKernel(at[points[i]]))
            continue;
        own[kept] = own[i];
        points[kept] = points[i];
        _slotOf[size_t(points[kept])] = int(kept);
        ++kept;
    }
    points.resize(kept);
    own.resize(kept);
    across.assign(kept, 0.0f);
    ownCount = kept;
    return kept > 0;
}

void
RigExecSculptRegion::GatherAlong(const RigExecSculptSurface &surface,
                                 const RigExecSculptTip &tip,
                                 RigExecBorrowedSpan<float> falloff,
                                 const float *mask, const RrVec3f &from,
                                 const RrVec3f &to, float radius)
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
    surface._VisitInRadius(
        (from + to) * 0.5f, 0.5f * (to - from).GetLength() + radius,
        [&](int p, float) {
            const float t =
                RigExecSegmentDistanceKernel(surface.Points()[p], from, to) /
                radius;
            float w = t <= 1.0f ? RigExecEvaluateFalloffKernel(t, fade) : 0.0f;
            if (mask && mask[p] > 0.0f && w > 0.0f) {
                masked.push_back(p);
                w *= 1.0f - RigExecSculptUnit(mask[p]);
            }
            if (!(w > 0.0f))
                return;
            _slotOf[size_t(p)] = int(points.size());
            points.push_back(p);
            own.push_back(w);
        });
    across.assign(points.size(), 0.0f);
    ownCount = points.size();
}

void
RigExecSculptRegion::Mirror(const RigExecSculptMirrorMap &map)
{
    for (size_t i = 0; i < ownCount; ++i) {
        const int other = map.partner[size_t(points[i])];
        if (other < 0)
            continue;
        int &slot = _slotOf[size_t(other)];
        if (slot < 0) {
            slot = int(points.size());
            points.push_back(other);
            own.push_back(0.0f);
            across.push_back(0.0f);
        }
        across[size_t(slot)] = own[i];
    }
}

void
RigExecSculptRegion::Release()
{
    for (int p : points)
        _slotOf[size_t(p)] = -1;
    points.clear();
    own.clear();
    masked.clear();
    across.clear();
    ownCount = 0;
}

size_t
RigExecSculptRegion::Bytes() const
{
    return RigExecSculptBytes(points, own, across, masked, _slotOf, _distances,
                              _march.waiting, _march.passed);
}

} // namespace rigExec
