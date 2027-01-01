// The parts every stroke is made of: the dabs laid along the pointer's path,
// and the points one dab reaches. Private to rigExecMath.
#ifndef RIGEXEC_MATH_INTERNAL_SCULPT_REGION_H
#define RIGEXEC_MATH_INTERNAL_SCULPT_REGION_H

#include "rigExecMath/sculptBrush.h"
#include "rigExecMath/sculptBrushKernel.h"
#include "rigExecMath/sculptMirrorMap.h"
#include "rigExecMath/sculptSurface.h"
#include "rigExecMath/surfaceDistanceKernel.h"
#include "rigExecMath/weightFieldKernel.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace rigExec {

/// Below this many points a dab's loops stay on the calling thread.
inline constexpr size_t kRigExecSculptParallelThreshold = 1024;

/// \p body(begin, end) over [0, count), through \p ranges when worth it. The
/// runner gets a body small enough that std::function does not allocate.
template <class Body>
void
RigExecRunSculptRange(const RigExecRangeRunner &ranges, size_t count,
                      size_t grain, const Body &body)
{
    if (count == 0)
        return;
    if (!ranges || count <= grain) {
        body(size_t(0), count);
        return;
    }
    RigExecRunRanges(&ranges, count, grain,
                     [&body](size_t begin, size_t end) { body(begin, end); });
}

/// Within 0 and 1, a value that is not a number as 0.
inline float
RigExecSculptUnit(float x)
{
    return x > 0.0f ? std::min(x, 1.0f) : 0.0f;
}

template <class... Vectors>
size_t
RigExecSculptBytes(const Vectors &...vectors)
{
    return (size_t(0) + ... +
            (vectors.capacity() * sizeof(typename Vectors::value_type)));
}

/// Why \p tip cannot be used, or null.
const char *RigExecCheckSculptTip(const RigExecSculptTip &tip);
/// The falloff \p tip asks for, sampled from rim to centre.
void RigExecSampleSculptFalloff(const RigExecSculptTip &tip,
                                std::vector<float> *lut);
/// Every number in it finite.
bool RigExecSculptSampleIsFinite(const RigExecSculptSample &sample);

/// Mesh points counted once each however often they are added: a bit a point,
/// taken up when first used.
class RigExecSculptTally {
public:
    void Add(const std::vector<int> &points, size_t pointCount)
    {
        if (points.empty())
            return;
        _bits.resize((pointCount + 63) / 64, 0);
        for (int p : points) {
            uint64_t &word = _bits[size_t(p) / 64];
            const uint64_t bit = uint64_t(1) << (size_t(p) % 64);
            _count += (word & bit) ? 0 : 1;
            word |= bit;
        }
    }
    size_t Count() const
    {
        return _count;
    }
    void Clear()
    {
        if (_count)
            std::fill(_bits.begin(), _bits.end(), 0);
        _count = 0;
    }
    size_t Bytes() const
    {
        return _bits.capacity() * sizeof(uint64_t);
    }

private:
    std::vector<uint64_t> _bits;
    size_t _count = 0;
};

/// Adds the time it lives to \p seconds.
class RigExecSculptClock {
public:
    explicit RigExecSculptClock(double *seconds) : _seconds(seconds)
    {
    }
    ~RigExecSculptClock()
    {
        *_seconds += std::chrono::duration<double>(
                         std::chrono::steady_clock::now() - _start)
                         .count();
    }
    RigExecSculptClock(const RigExecSculptClock &) = delete;
    RigExecSculptClock &operator=(const RigExecSculptClock &) = delete;

private:
    double *_seconds;
    std::chrono::steady_clock::time_point _start =
        std::chrono::steady_clock::now();
};

/// One dab, somewhere along the path.
struct RigExecSculptStamp {
    RrVec3f center{0, 0, 0}, normal{0, 0, 0}, view{0, 0, 0}, tilt{0, 0, 0};
    /// From the dab before; zero for the first.
    RrVec3f motion{0, 0, 0};
    /// The tip's, under the pressure here.
    float radius = 0.0f, strength = 0.0f;
};

/// Lays dabs along straight lines between samples, by distance or by time,
/// so that where they fall depends on the path and not on the samples.
class RigExecSculptPath {
public:
    /// A stroke that never rests cannot outrun this many dabs a sample.
    static constexpr int kMostPerSample = 4096;

    void Begin(const RigExecSculptTip *tip)
    {
        _tip = tip;
        _started = false;
        _since = 0.0;
    }
    /// The share of one pass a dab stands for: passes at any spacing add up
    /// to the same. Laid by time, a quarter second is a pass.
    float Share() const
    {
        return _tip->dabsPerSecond > 0.0f
                   ? std::min(1.0f, 4.0f / _tip->dabsPerSecond)
                   : _Spacing();
    }
    RigExecSculptStamp At(const RigExecSculptSample &sample) const
    {
        const float pressure = RigExecSculptUnit(sample.pressure);
        const auto driven = [pressure](float value, float amount) {
            const float a = RigExecSculptUnit(amount);
            return value * (1.0f - a + a * pressure);
        };
        RigExecSculptStamp stamp;
        stamp.center = sample.position;
        stamp.normal = sample.normal;
        stamp.view = sample.view;
        stamp.tilt = sample.tilt;
        stamp.radius = driven(_tip->radius, _tip->pressureToRadius);
        stamp.strength =
            driven(RigExecSculptUnit(_tip->strength), _tip->pressureToStrength);
        return stamp;
    }
    /// Calls \p emit(stamp) for each dab the path to \p sample completes.
    template <class Emit>
    void Advance(const RigExecSculptSample &sample, Emit &&emit)
    {
        if (!_started) {
            _started = true;
            _last = _dab = sample;
            emit(At(sample));
            return;
        }
        const RigExecSculptSample from = _last;
        _last = sample;
        const bool timed = _tip->dabsPerSecond > 0.0f;
        const double length =
            timed ? std::max(0.0, sample.time - from.time)
                  : (RrVec3d(sample.position) - RrVec3d(from.position))
                        .GetLength();
        if (!(length > 0.0) || !std::isfinite(length))
            return;
        double at = 0.0;
        for (int made = 0; made < kMostPerSample; ++made) {
            const double step = _Step(timed);
            const double next = at + step - _since;
            // Slack, so a dab due where two samples meet is laid once
            // however the sum rounded.
            if (next > length + 1e-4 * step)
                break;
            at = next;
            _since = 0.0;
            const RigExecSculptSample here =
                _Mix(from, sample, std::min(std::max(at / length, 0.0), 1.0));
            _Emit(here, emit);
        }
        _since += length - at;
        // Past the cap, the rest of the way is let go.
        _since = std::min(_since, _Step(timed));
    }
    /// The way still to go from the last dab to the last sample, for brushes
    /// that carry points along.
    template <class Emit> void Finish(Emit &&emit)
    {
        if (_started && _last.position != _dab.position)
            _Emit(_last, emit);
    }

private:
    float _Spacing() const
    {
        return std::min(std::max(_tip->spacing, 0.01f), 1.0f);
    }
    double _Step(bool timed) const
    {
        if (timed)
            return 1.0 / double(_tip->dabsPerSecond);
        // Pressure may take the radius to nothing, but not the step.
        const float radius = std::max(At(_dab).radius, 0.05f * _tip->radius);
        return double(_Spacing()) * double(radius);
    }
    template <class Emit>
    void _Emit(const RigExecSculptSample &sample, Emit &&emit)
    {
        RigExecSculptStamp stamp = At(sample);
        stamp.motion = sample.position - _dab.position;
        _dab = sample;
        emit(stamp);
    }
    static RigExecSculptSample _Mix(const RigExecSculptSample &a,
                                    const RigExecSculptSample &b, double t)
    {
        const auto mix = [t](const RrVec3f &x, const RrVec3f &y) {
            return RrVec3f(RrVec3d(x) + (RrVec3d(y) - RrVec3d(x)) * t);
        };
        RigExecSculptSample s;
        s.position = mix(a.position, b.position);
        s.normal = mix(a.normal, b.normal);
        s.view = mix(a.view, b.view);
        s.tilt = mix(a.tilt, b.tilt);
        s.pressure = float(double(a.pressure) +
                           (double(b.pressure) - double(a.pressure)) * t);
        s.time = a.time + (b.time - a.time) * t;
        s.amount =
            float(double(a.amount) + (double(b.amount) - double(a.amount)) * t);
        return s;
    }

    const RigExecSculptTip *_tip = nullptr;
    bool _started = false;
    /// The last sample and the last dab.
    RigExecSculptSample _last, _dab;
    /// How far, or how long, since the last dab.
    double _since = 0.0;
};

/// Squared distance from \p p to the box, a little less so that rounding
/// never drops a point on the rim; infinity for an empty box.
inline float
RigExecSculptBoxDistanceSq(const spatialAccelDetail::BvhNode &node,
                           const RrVec3f &p)
{
    if (!(node.lo[0] <= node.hi[0]))
        return std::numeric_limits<float>::infinity();
    return spatialAccelDetail::BoxLowerSq(node, p) * (1.0f - 1e-5f);
}

template <class Visit>
void
RigExecSculptSurface::_VisitInRadius(const RrVec3f &center, float radius,
                                     Visit &&visit) const
{
    if (_order.empty() || !RigExecFinitePointKernel(center) || !(radius >= 0))
        return;
    const float reach = radius * radius;
    uint32_t stack[64];
    int top = 0;
    stack[top++] = 0;
    while (top > 0) {
        const uint32_t n = stack[--top];
        const spatialAccelDetail::BvhNode &node = _nodes[n];
        if (!(RigExecSculptBoxDistanceSq(node, center) <= reach))
            continue;
        if (node.count == 0) {
            stack[top++] = node.child + 1;
            stack[top++] = node.child;
            continue;
        }
        for (uint32_t i = _ownedStart[n]; i < _ownedStart[n + 1]; ++i) {
            const float distance =
                (_points[size_t(_owned[i])] - center).GetLengthSq();
            if (distance <= reach)
                visit(_owned[i], std::sqrt(distance));
        }
    }
}

/// The points a dab reaches and how strongly, with the ones its mirror image
/// reaches after them.
class RigExecSculptRegion {
public:
    std::vector<int> points;
    /// The dab's influence on each point, and its mirror image's. A point
    /// that a mask protects wholly is here with none, since its partner may
    /// be free.
    std::vector<float> own, across;
    /// The dab's own influence before any mask.
    std::vector<float> bare;
    /// Points within reach that a mask holds back.
    std::vector<int> masked;
    /// How many the dab itself reaches; they come first.
    size_t ownCount = 0;
    /// No point was within the radius, so the dab took the corner nearest to
    /// it, whole.
    bool tookNearest = false;

    /// Fills the region for \p stamp and settles its centre, on the surface
    /// when \p laid, and its normal. On a face larger than the brush, with no
    /// point within the radius, takes the nearest corner. False when it
    /// reaches nothing.
    bool Gather(const RigExecSculptSurface &surface,
                const RigExecSculptTip &tip, RigExecBorrowedSpan<float> falloff,
                const float *mask, bool laid, RigExecSculptStamp *stamp);
    /// The points within \p radius of a line, or the corner nearest to its end
    /// when there are none.
    void GatherAlong(const RigExecSculptSurface &surface,
                     const RigExecSculptTip &tip,
                     RigExecBorrowedSpan<float> falloff, const float *mask,
                     const RrVec3f &from, const RrVec3f &to,
                     const RrVec3f &normal, float radius);
    /// Adds the partners of the points reached, each under its own mask.
    void Mirror(const RigExecSculptMirrorMap &map, const RrVec3f *at,
                const float *mask);
    void Release();
    /// The place of a mesh point in the region, -1 when not in it.
    int SlotOf(int point) const
    {
        return _slotOf[size_t(point)];
    }
    /// The stronger of a point's two influences: for brushes that treat each
    /// point by itself and so have no push to turn over.
    float Influence(size_t slot) const
    {
        return std::max(own[slot], across[slot]);
    }
    size_t Bytes() const;

private:
    /// How much of an influence \p mask lets through, noting what it holds.
    float _Free(int point, const float *mask);
    void _TakeNearest(int point, float influence, const float *mask);

    /// Per mesh point; all -1 between dabs.
    std::vector<int> _slotOf;
    std::vector<float> _distances;
    RigExecSurfaceDistanceScratch _march;
};

} // namespace rigExec

#endif // RIGEXEC_MATH_INTERNAL_SCULPT_REGION_H
