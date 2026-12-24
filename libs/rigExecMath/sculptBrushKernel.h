// What a sculpting brush does to one point, given the dab's frame and the
// point's influence. Header-only and USD-free; the strokes that gather the
// points and keep the state are in pointStroke.h. V is a float vector.
//
// Elastic grab: de Goes and James, "Regularized Kelvinlets: sculpting brushes
// based on fundamental solutions of elasticity", 2017. Volume-preserving
// smooth: Vollmer, Mencl and Mueller, "Improved Laplacian smoothing of noisy
// surface meshes", 1999.
#ifndef RIGEXEC_MATH_SCULPT_BRUSH_KERNEL_H
#define RIGEXEC_MATH_SCULPT_BRUSH_KERNEL_H

#include "rigExecMath/epsilons.h"
#include "rigExecMath/smoothKernel.h"
#include "rigExecMath/surfaceSnapKernel.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace rigExec {

/// How high, in radii, one pass at full strength raises the surface.
inline constexpr float kRigExecBrushHeight = 0.25f;

/// The share of the way to its goal a brush goes in one dab, so that a pass
/// goes as far whatever the spacing. \p share is the dab's share of a pass.
inline float
RigExecBrushRateKernel(float strength, float share)
{
    const float s = std::min(std::max(strength, 0.0f), 1.0f);
    return s >= 1.0f ? 1.0f : 1.0f - std::pow(1.0f - s, 4.0f * share);
}

/// \p v without its part along the unit \p normal.
template <class V>
V
RigExecTangentPartKernel(const V &v, const V &normal)
{
    return v - normal * (v * normal);
}

template <class V>
bool
RigExecFinitePointKernel(const V &v)
{
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

/// The point's normal, each corner weighted by its area, from the points
/// \p read answers. Corners that are not finite are left out; zero when
/// nothing is left.
template <class V, class Topology, class Read>
V
RigExecPointNormalKernel(const Topology &topology, int point, Read &&read)
{
    const V p = read(point);
    V sum(0.0f);
    for (int face : topology.Faces(point)) {
        const auto corners = topology.Corners(face);
        const size_t n = corners.size();
        for (size_t k = 0; k < n; ++k) {
            if (corners[k] != point)
                continue;
            const V a = read(corners[k + 1 < n ? k + 1 : 0]) - p;
            const V b = read(corners[k ? k - 1 : n - 1]) - p;
            const V area = surfaceSnapDetail::Cross(a, b);
            if (RigExecFinitePointKernel(area))
                sum += area;
        }
    }
    const float length = sum.GetLength();
    if (!(length > kRigExecFloatNormalLengthEpsilon) || !std::isfinite(length))
        return V(0.0f);
    return sum * (topology.IsLeftHanded() ? -1.0f / length : 1.0f / length);
}

/// The nearest place to \p p between \p a and \p b.
template <class V>
V
RigExecClosestOnSegmentKernel(const V &p, const V &a, const V &b)
{
    const V way = b - a;
    const float square = way.GetLengthSq();
    const float t = square > 0.0f ? ((p - a) * way) / square : 0.0f;
    return t >= 1.0f ? b : t > 0.0f ? a + way * t : a;
}

/// The nearest place to \p p on \p face, cut into a fan; infinity, with
/// \p out untouched, for a face with nothing finite. \p normal, when asked
/// for, is the winning triangle's, not normalised.
template <class V, class Corners, class Read>
float
RigExecClosestOnFaceKernel(const V &p, const Corners &corners, Read &&read,
                           V *out, V *normal = nullptr)
{
    float best = std::numeric_limits<float>::infinity();
    for (size_t k = 1; k + 1 < corners.size(); ++k) {
        const V a = read(corners[0]), b = read(corners[k]),
                c = read(corners[k + 1]);
        const V area = surfaceSnapDetail::Cross(b - a, c - a);
        V q;
        if (area.GetLengthSq() > 0.0f) {
            q = surfaceSnapDetail::Closest(p, a, b, c);
        } else {
            // A triangle without area is the longest of its edges.
            const float ab = (b - a).GetLengthSq(), bc = (c - b).GetLengthSq(),
                        ca = (a - c).GetLengthSq();
            q = ab >= bc && ab >= ca ? RigExecClosestOnSegmentKernel(p, a, b)
                : bc >= ca           ? RigExecClosestOnSegmentKernel(p, b, c)
                                     : RigExecClosestOnSegmentKernel(p, c, a);
        }
        const float distance = (q - p).GetLengthSq();
        if (distance < best && RigExecFinitePointKernel(q)) {
            best = distance;
            *out = q;
            if (normal)
                *normal = area;
        }
    }
    return best;
}

/// Clay: up to a plane \p height above the average one, and through deeper
/// hollows \p rate of the way. \p below is how far the point is under the
/// average plane, counted along the direction the brush builds.
inline float
RigExecClayKernel(float below, float height, float rate)
{
    const float gap = below + height;
    if (!(gap > 0.0f))
        return 0.0f;
    return std::min(gap, height) + std::max(0.0f, gap - height) * rate;
}

/// Moves away from the ring's average, never by more than a tenth of
/// \p edge, a length of the ring, so that repeated dabs stay stable.
template <class V>
V
RigExecSharpenKernel(const V &p, const V &average, float edge, float amount)
{
    V d = (p - average) * (0.5f * amount);
    const float length = d.GetLength(), most = 0.1f * edge * amount;
    if (length > most && length > 0.0f)
        d *= most / length;
    return d;
}

/// The push a pull \p drag at the origin gives a soft solid at \p offset from
/// it, the pull itself at the origin. \p size sets how soft. Of the three
/// scales, whose sum fades fast enough to end at a brush's rim. \p influence,
/// when asked for, is the push's share of the pull sideways to it.
template <class V>
V
RigExecElasticGrabKernel(const V &offset, const V &drag, float size,
                         float *influence = nullptr)
{
    // Poisson ratio 0.4: volume mostly kept.
    constexpr double a = 1.0, b = a / (4.0 * (1.0 - 0.4));
    constexpr double scales[3] = {1.0, 1.1, 1.21};
    constexpr double sq[3] = {1.0, 1.21, 1.4641};
    constexpr double weights[3] = {1.0, -(sq[2] - sq[0]) / (sq[2] - sq[1]),
                                   (sq[1] - sq[0]) / (sq[2] - sq[1])};
    double whole = 0.0, even = 0.0, along = 0.0;
    const double r2 = double(offset.GetLengthSq());
    for (int i = 0; i < 3; ++i) {
        const double e = double(size) * scales[i];
        const double re = std::sqrt(r2 + e * e), inv = 1.0 / re;
        const double inv3 = inv * inv * inv;
        whole += weights[i] * (1.5 * a - b) / e;
        even += weights[i] * ((a - b) * inv + 0.5 * a * e * e * inv3);
        along += weights[i] * b * inv3;
    }
    if (influence)
        *influence = float(std::abs(even / whole));
    return drag * float(even / whole) +
           offset * float(along / whole * double(offset * drag));
}

/// Two pushes on one point under symmetry, its own and its partner's turned
/// over, each with its influence: whichever acts alone acts whole, and on the
/// seam the two meet in the middle.
template <class V>
V
RigExecMirrorBlendKernel(const V &own, float ownInfluence, const V &other,
                         float otherInfluence)
{
    const float sum = ownInfluence + otherInfluence;
    if (!(sum > 0.0f))
        return V(0.0f);
    return own * (ownInfluence / sum) + other * (otherInfluence / sum);
}

} // namespace rigExec

#endif // RIGEXEC_MATH_SCULPT_BRUSH_KERNEL_H
