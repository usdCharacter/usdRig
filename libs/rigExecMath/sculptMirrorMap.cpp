#include "rigExecMath/sculptMirrorMap.h"

#include "rigExecMath/sculptBrushKernel.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace rigExec {

namespace {

/// Points by the grid cell they are in, cells hashed into buckets.
struct Grid {
    double cell = 1.0;
    size_t mask = 0;
    std::vector<int> head, next;

    int64_t Cell(double x) const
    {
        const double c = std::floor(x / cell);
        // Past this a cell is finer than the numbers; one cell holds all.
        return int64_t(std::min(std::max(c, -9e15), 9e15));
    }
    size_t Bucket(int64_t x, int64_t y, int64_t z) const
    {
        uint64_t h = uint64_t(x) * 0x9E3779B97F4A7C15ull;
        h = (h ^ (h >> 32) ^ uint64_t(y)) * 0xC2B2AE3D27D4EB4Full;
        h = (h ^ (h >> 29) ^ uint64_t(z)) * 0x165667B19E3779F9ull;
        return size_t(h ^ (h >> 32)) & mask;
    }
};

} // namespace

RigExecSculptMirrorMap::Ptr
RigExecSculptMirrorMap::Build(const RrVec3f *restPoints, size_t pointCount,
                              int axis, float plane, float tolerance)
{
    if (axis < 0 || axis > 2 || !std::isfinite(plane) ||
        (pointCount && !restPoints) ||
        pointCount > size_t(std::numeric_limits<int>::max()))
        return nullptr;
    auto map = std::make_shared<RigExecSculptMirrorMap>();
    map->axis = axis;
    map->plane = plane;
    map->partner.assign(pointCount, -1);
    std::vector<int> &partner = map->partner;
    RrVec3d lo(std::numeric_limits<double>::infinity()), hi = -lo;
    for (size_t p = 0; p < pointCount; ++p) {
        if (!RigExecFinitePointKernel(restPoints[p]))
            continue;
        for (int k = 0; k < 3; ++k) {
            lo[k] = std::min(lo[k], double(restPoints[p][k]));
            hi[k] = std::max(hi[k], double(restPoints[p][k]));
        }
    }
    double reach = double(tolerance);
    if (!(reach > 0.0) || !std::isfinite(reach))
        reach = lo[0] <= hi[0] ? 1e-3 * (hi - lo).GetLength() : 0.0;
    reach = std::max(reach, double(std::numeric_limits<float>::min()));

    std::vector<int> open;
    for (size_t p = 0; p < pointCount; ++p) {
        if (RigExecFinitePointKernel(restPoints[p]))
            open.push_back(int(p));
    }
    Grid grid;
    grid.cell = 2.0 * reach;
    size_t buckets = 1;
    while (buckets < open.size())
        buckets *= 2;
    grid.mask = buckets - 1;
    grid.head.assign(buckets, -1);
    grid.next.assign(pointCount, -1);
    // Backwards, so that each bucket lists its points ascending.
    for (size_t i = open.size(); i-- > 0;) {
        const RrVec3f &p = restPoints[open[i]];
        int &head = grid.head[grid.Bucket(grid.Cell(p[0]), grid.Cell(p[1]),
                                          grid.Cell(p[2]))];
        grid.next[size_t(open[i])] = head;
        head = open[i];
    }
    const auto closest = [&](int p) {
        RrVec3d want(restPoints[p]);
        want[axis] = 2.0 * double(plane) - want[axis];
        int found = -1;
        double best = reach * reach;
        int64_t from[3], to[3];
        for (int k = 0; k < 3; ++k) {
            from[k] = grid.Cell(want[k] - reach);
            to[k] = grid.Cell(want[k] + reach);
        }
        for (int64_t x = from[0]; x <= to[0]; ++x)
            for (int64_t y = from[1]; y <= to[1]; ++y)
                for (int64_t z = from[2]; z <= to[2]; ++z)
                    for (int q = grid.head[grid.Bucket(x, y, z)]; q >= 0;
                         q = grid.next[size_t(q)]) {
                        if (partner[size_t(q)] >= 0)
                            continue;
                        const double d =
                            (RrVec3d(restPoints[q]) - want).GetLengthSq();
                        // Of two as near, itself, then the lower.
                        if (d < best || (d == best && found != p &&
                                         (found < 0 || q == p || q < found))) {
                            best = d;
                            found = q;
                        }
                    }
        return found;
    };
    // Pairs that choose each other, over and over among those left: points
    // stacked in one place pair off one by one.
    std::vector<int> choice(pointCount, -1);
    while (!open.empty()) {
        for (int p : open)
            choice[size_t(p)] = closest(p);
        size_t left = 0;
        for (int p : open) {
            const int q = choice[size_t(p)];
            if (q >= 0 && choice[size_t(q)] == p)
                partner[size_t(p)] = q;
            else if (q >= 0)
                open[left++] = p;
        }
        if (left == open.size())
            break;
        open.resize(left);
    }
    for (size_t p = 0; p < pointCount; ++p) {
        map->unmatchedCount += partner[p] < 0 ? 1 : 0;
        map->seamCount += partner[p] == int(p) ? 1 : 0;
    }
    return map;
}

RigExecSculptMirrorMap::Ptr
RigExecSculptMirrorMap::BuildCentred(const RrVec3f *restPoints,
                                     size_t pointCount, int axis,
                                     float tolerance)
{
    const Ptr origin = Build(restPoints, pointCount, axis, 0.0f, tolerance);
    if (!origin || origin->unmatchedCount == 0)
        return origin;
    float lo = std::numeric_limits<float>::infinity(), hi = -lo;
    for (size_t p = 0; p < pointCount; ++p) {
        if (RigExecFinitePointKernel(restPoints[p])) {
            lo = std::min(lo, restPoints[p][axis]);
            hi = std::max(hi, restPoints[p][axis]);
        }
    }
    if (!(lo <= hi))
        return origin;
    const Ptr middle = Build(restPoints, pointCount, axis,
                             float(0.5 * (double(lo) + double(hi))), tolerance);
    return middle && middle->unmatchedCount < origin->unmatchedCount ? middle
                                                                     : origin;
}

} // namespace rigExec
