// Distance along a surface from a place on it, as far as a given reach: a
// fast-marching walk over the mesh's own faces. Each face unfolds the front
// that crosses it into the plane, so distances are exact on a flat mesh in
// every direction, however its edges run. Header-only and USD-free.
//
// Fast marching: Kimmel and Sethian, "Computing geodesic paths on manifolds",
// 1998; the unfolded virtual source follows Mitchell, Mount and
// Papadimitriou, "The discrete geodesic problem", 1987.
#ifndef RIGEXEC_MATH_SURFACE_DISTANCE_KERNEL_H
#define RIGEXEC_MATH_SURFACE_DISTANCE_KERNEL_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace rigExec {

/// Distance squared to a corner w through the edge u-v, given the distances
/// to u and v, all squared: the source is laid out in the plane across the
/// edge from w. \p uv, \p uw and \p vw are the triangle's sides, squared too.
/// Infinity when the straight way does not cross the edge.
inline float
RigExecUnfoldedDistanceSqKernel(float du, float dv, float uv, float uw,
                                float vw)
{
    constexpr float none = std::numeric_limits<float>::infinity();
    if (!(uv > 0.0f))
        return none;
    // The edge from (0, 0) to (1, 0), w above it and the source below.
    const float scale = 1.0f / uv;
    du *= scale;
    uw *= scale;
    const float sx = 0.5f * (du - dv * scale + 1.0f);
    const float wx = 0.5f * (uw - vw * scale + 1.0f);
    const float sySq = du - sx * sx, wySq = uw - wx * wx;
    if (!(sySq >= 0.0f) || !(wySq > 0.0f))
        return none;
    // Both heights multiplied, so that one root does for the whole.
    const float both = std::sqrt(sySq * wySq);
    const float crossing = sx * wySq + wx * both, height = wySq + both;
    if (!(crossing >= 0.0f) || !(crossing <= height))
        return none;
    const float dx = wx - sx;
    return (dx * dx + sySq + wySq + 2.0f * both) * uv;
}

/// Buffers the walks below refill on every call.
struct RigExecSurfaceDistanceScratch {
    /// A point waiting at the distance it had when it was put here, and the
    /// next one in its bucket.
    struct Waiting {
        float distance;
        int point;
        int next;
    };
    std::vector<Waiting> waiting;
    std::vector<char> passed;
};

/// Walks out over the points within \p reach of where \p seed starts it:
/// seed(offer) calls offer(point, distance) for the corners of the face the
/// source is on, or for each source at no distance. Fills \p found with
/// the points and \p distances with how far each is. \p slotOf has one entry
/// per mesh point, all -1 on entry; on return it holds each found point's
/// place in \p found, for the caller to use and reset. Topology answers
/// Faces(point) and Corners(face).
///
/// The front waits in buckets a small share of the reach wide rather than in
/// strict order, which costs a fraction of a heap; a point reached again by a
/// shorter way passes that on.
template <class Topology, class V, class Seed>
void
RigExecMarchSurfaceDistanceKernel(const Topology &topology, const V *points,
                                  const Seed &seed, float reach, int *slotOf,
                                  std::vector<int> *found,
                                  std::vector<float> *distances,
                                  RigExecSurfaceDistanceScratch *scratch)
{
    constexpr int buckets = 256;
    auto &waiting = scratch->waiting;
    auto &passed = scratch->passed;
    waiting.clear();
    passed.clear();
    found->clear();
    distances->clear();
    if (!(reach >= 0.0f) || !std::isfinite(reach))
        return;
    int heads[buckets];
    std::fill_n(heads, buckets, -1);
    const float scale = reach > 0.0f ? float(buckets) / reach : 0.0f;
    // Less than this much shorter is not worth walking again.
    const float slack = 1e-4f * reach;
    int now = 0;
    const auto offer = [&](int point, float distance) {
        if (!(distance <= reach))
            return;
        int &slot = slotOf[point];
        if (slot < 0) {
            slot = int(found->size());
            found->push_back(point);
            distances->push_back(distance);
            passed.push_back(0);
        } else if (distance < (*distances)[size_t(slot)] -
                                  (passed[size_t(slot)] ? slack : 0.0f)) {
            (*distances)[size_t(slot)] = distance;
        } else {
            return;
        }
        const int bucket =
            std::max(now, std::min(int(distance * scale), buckets - 1));
        waiting.push_back({distance, point, heads[bucket]});
        heads[bucket] = int(waiting.size()) - 1;
    };
    seed(offer);
    while (now < buckets) {
        if (heads[now] < 0) {
            ++now;
            continue;
        }
        const auto next = waiting[size_t(heads[now])];
        heads[now] = next.next;
        const float dv = next.distance;
        const int v = next.point, slotV = slotOf[v];
        if (dv > (*distances)[size_t(slotV)])
            continue;
        passed[size_t(slotV)] = 1;
        const V pv = points[v];
        for (int face : topology.Faces(v)) {
            const auto corners = topology.Corners(face);
            for (int w : corners) {
                const int slotW = slotOf[w];
                // Never nearer than what is passed on to it.
                if (w == v || (slotW >= 0 && (*distances)[size_t(slotW)] <= dv))
                    continue;
                const V pw = points[w];
                const float vw = (pw - pv).GetLengthSq();
                float best = std::numeric_limits<float>::infinity();
                for (int u : corners) {
                    if (u == v || u == w)
                        continue;
                    const int slotU = slotOf[u];
                    if (slotU < 0 || !passed[size_t(slotU)])
                        continue;
                    const V pu = points[u];
                    const float du = (*distances)[size_t(slotU)];
                    best = std::min(best, RigExecUnfoldedDistanceSqKernel(
                                              du * du, dv * dv,
                                              (pv - pu).GetLengthSq(),
                                              (pw - pu).GetLengthSq(), vw));
                }
                // Along the edge only where no straight way crosses the face,
                // which would be shorter.
                if (best < std::numeric_limits<float>::infinity())
                    best = std::sqrt(best);
                else
                    best = dv + std::sqrt(vw);
                offer(w, best);
            }
        }
    }
}

/// The points within \p reach of \p source, straight through space, that
/// edges join to a seed without leaving the ball. Fills its outputs as the
/// march does. Topology answers Neighbors(point).
template <class Topology, class V, class Seeds>
void
RigExecFloodWithinReachKernel(const Topology &topology, const V *points,
                              const V &source, const Seeds &seeds, float reach,
                              int *slotOf, std::vector<int> *found,
                              std::vector<float> *distances)
{
    found->clear();
    distances->clear();
    const auto offer = [&](int point) {
        if (slotOf[point] >= 0)
            return;
        const float distance = (points[point] - source).GetLength();
        if (!(distance <= reach))
            return;
        slotOf[point] = int(found->size());
        found->push_back(point);
        distances->push_back(distance);
    };
    for (int seed : seeds)
        offer(seed);
    for (size_t next = 0; next < found->size(); ++next)
        for (int n : topology.Neighbors((*found)[next]))
            offer(n);
}

} // namespace rigExec

#endif // RIGEXEC_MATH_SURFACE_DISTANCE_KERNEL_H
