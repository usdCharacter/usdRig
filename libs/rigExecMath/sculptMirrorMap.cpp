#include "rigExecMath/sculptMirrorMap.h"

#include "rigExecMath/sculptBrushKernel.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>

namespace rigExec {

namespace {

/// Places by the grid cell they are in, cells hashed into buckets.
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

/// The diagonal of the bounding box of the finite ones, 0 for none.
double
Extent(const RrVec3f *points, size_t count)
{
    RrVec3d lo(std::numeric_limits<double>::infinity()), hi = -lo;
    for (size_t p = 0; p < count; ++p) {
        if (!RigExecFinitePointKernel(points[p]))
            continue;
        for (int k = 0; k < 3; ++k) {
            lo[k] = std::min(lo[k], double(points[p][k]));
            hi[k] = std::max(hi[k], double(points[p][k]));
        }
    }
    return lo[0] <= hi[0] ? (hi - lo).GetLength() : 0.0;
}

/// The parts of a name: runs of letters, split where a capital starts a word,
/// and whatever is between them.
std::vector<std::string>
NameParts(const std::string &name)
{
    const auto upper = [](char c) { return c >= 'A' && c <= 'Z'; };
    const auto lower = [](char c) { return c >= 'a' && c <= 'z'; };
    std::vector<std::string> parts;
    for (size_t i = 0; i < name.size(); ++i) {
        const char c = name[i], before = i ? name[i - 1] : ' ';
        const bool letter = upper(c) || lower(c);
        const bool word =
            upper(c) &&
            (lower(before) ||
             (upper(before) && i + 1 < name.size() && lower(name[i + 1])));
        if (i == 0 || word || letter != (upper(before) || lower(before)))
            parts.emplace_back();
        parts.back() += c;
    }
    return parts;
}

/// Whether two names differ, and only in their side markers, all one way.
bool
OppositeNames(const std::vector<std::string> &a,
              const std::vector<std::string> &b)
{
    static const char *const kSides[][2] = {{"l", "r"},
                                            {"L", "R"},
                                            {"left", "right"},
                                            {"Left", "Right"},
                                            {"LEFT", "RIGHT"}};
    if (a.size() != b.size())
        return false;
    bool ways[2] = {false, false};
    for (size_t i = 0; i < a.size(); ++i) {
        if (a[i] == b[i])
            continue;
        bool marker = false;
        for (const auto &side : kSides)
            for (int way : {0, 1})
                if (a[i] == side[way] && b[i] == side[1 - way])
                    marker = ways[way] = true;
        if (!marker)
            return false;
    }
    return ways[0] != ways[1];
}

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
    double reach = double(tolerance);
    if (!(reach > 0.0) || !std::isfinite(reach))
        reach = 1e-3 * Extent(restPoints, pointCount);
    reach = std::max(reach, double(std::numeric_limits<float>::min()));

    // Points by position, those in one place together and ascending.
    std::vector<int> points;
    for (size_t p = 0; p < pointCount; ++p) {
        if (RigExecFinitePointKernel(restPoints[p]))
            points.push_back(int(p));
    }
    std::sort(points.begin(), points.end(), [restPoints](int a, int b) {
        const RrVec3f &p = restPoints[a], &q = restPoints[b];
        for (int k = 0; k < 3; ++k)
            if (p[k] != q[k])
                return p[k] < q[k];
        return a < b;
    });
    /// One place: its points still free, as a range of points.
    struct Place {
        size_t next, end;
    };
    std::vector<Place> places;
    for (size_t i = 0; i < points.size(); ++i) {
        if (i == 0 || restPoints[points[i]] != restPoints[points[i - 1]])
            places.push_back({i, i});
        places.back().end = i + 1;
    }
    const auto at = [&](int place) -> const RrVec3f & {
        return restPoints[points[places[size_t(place)].end - 1]];
    };
    const auto isOpen = [&](int place) {
        return places[size_t(place)].next < places[size_t(place)].end;
    };
    /// The lowest free point there.
    const auto lowest = [&](int place) {
        return points[places[size_t(place)].next];
    };

    Grid grid;
    grid.cell = 2.0 * reach;
    size_t buckets = 1;
    while (buckets < places.size())
        buckets *= 2;
    grid.mask = buckets - 1;
    grid.head.assign(buckets, -1);
    grid.next.assign(places.size(), -1);
    for (int i = 0; i < int(places.size()); ++i) {
        const RrVec3f &p = at(i);
        int &head = grid.head[grid.Bucket(grid.Cell(p[0]), grid.Cell(p[1]),
                                          grid.Cell(p[2]))];
        grid.next[size_t(i)] = head;
        head = i;
    }
    const auto closest = [&](int place) {
        RrVec3d want(at(place));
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
                        if (!isOpen(q))
                            continue;
                        const double d = (RrVec3d(at(q)) - want).GetLengthSq();
                        // Of two as near, itself, then the lower.
                        if (d < best || (d == best && found != place &&
                                         (found < 0 || q == place ||
                                          lowest(q) < lowest(found)))) {
                            best = d;
                            found = q;
                        }
                    }
        return found;
    };
    // Places that choose each other pair their points in order, over and
    // over among those with any left.
    std::vector<int> open(places.size()), choice(places.size(), -1);
    std::iota(open.begin(), open.end(), 0);
    for (bool paired = true; paired;) {
        paired = false;
        for (int place : open)
            choice[size_t(place)] = closest(place);
        for (int place : open) {
            const int other = choice[size_t(place)];
            if (other < place || choice[size_t(other)] != place)
                continue;
            Place &a = places[size_t(place)], &b = places[size_t(other)];
            while (a.next < a.end && b.next < b.end) {
                const int p = points[a.next++];
                const int q = other == place ? p : points[b.next++];
                partner[size_t(p)] = q;
                partner[size_t(q)] = p;
                paired = true;
            }
        }
        open.erase(std::remove_if(open.begin(), open.end(),
                                  [&](int place) {
                                      return !isOpen(place) ||
                                             choice[size_t(place)] < 0;
                                  }),
                   open.end());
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

bool
RigExecPairInfluences(const RrVec3f *restPositions, const std::string *names,
                      size_t count, RigExecInfluencePairs *pairs, int axis,
                      float plane, float tolerance)
{
    *pairs = {};
    if (axis < 0 || axis > 2 || !std::isfinite(plane) ||
        (count && !restPositions) ||
        count > size_t(std::numeric_limits<int>::max()))
        return false;
    std::vector<int> &partner = pairs->partner;
    partner.assign(count, -1);
    const double share =
        tolerance > 0.0f && std::isfinite(tolerance) ? double(tolerance) : 1e-3;
    const double reach = std::max(share * Extent(restPositions, count),
                                  double(std::numeric_limits<float>::min()));
    // Distances this close are the same, and this close to the plane is on it.
    const double same = 0.01 * reach;
    const auto offset = [&](size_t i) {
        return double(restPositions[i][axis]) - double(plane);
    };
    const auto sideOf = [&](size_t i) {
        const double d = offset(i);
        return d > same ? 1 : d < -same ? -1 : 0;
    };

    /// Two that may be partners, by where they are.
    struct Pair {
        int a, b;
        double distance;
        bool named;
    };
    std::vector<Pair> near;
    std::vector<std::vector<std::string>> parts(names ? count : 0);
    for (size_t i = 0; i < parts.size(); ++i)
        parts[i] = NameParts(names[i]);
    for (size_t i = 0; i < count; ++i) {
        if (!RigExecFinitePointKernel(restPositions[i]))
            continue;
        RrVec3d image(restPositions[i]);
        image[axis] = 2.0 * double(plane) - image[axis];
        for (size_t j = i + 1; j < count; ++j) {
            if (!RigExecFinitePointKernel(restPositions[j]) ||
                sideOf(i) * sideOf(j) > 0)
                continue;
            const double d = (RrVec3d(restPositions[j]) - image).GetLength();
            if (d <= reach)
                near.push_back({int(i), int(j), d,
                                names && OppositeNames(parts[i], parts[j])});
        }
    }
    // The names' choice, where each has the one namesake.
    std::vector<int> namesakes(count, 0);
    for (const Pair &p : near)
        if (p.named)
            ++namesakes[size_t(p.a)], ++namesakes[size_t(p.b)];
    for (const Pair &p : near)
        if (p.named && namesakes[size_t(p.a)] == 1 &&
            namesakes[size_t(p.b)] == 1) {
            partner[size_t(p.a)] = p.b;
            partner[size_t(p.b)] = p.a;
        }
    // Then the closest, where each is the only one so close to the other.
    // One that is as close to its own image is central. A partner the names
    // took still counts, since the one left would be a guess.
    std::vector<double> best(count);
    std::vector<int> closest(count, 0);
    for (size_t i = 0; i < count; ++i)
        best[i] = 2.0 * std::abs(offset(i));
    for (const Pair &p : near)
        for (int i : {p.a, p.b})
            best[size_t(i)] = std::min(best[size_t(i)], p.distance);
    const auto isClosest = [&](const Pair &p, int i) {
        return p.distance <= best[size_t(i)] + same &&
               2.0 * std::abs(offset(size_t(i))) > p.distance + same;
    };
    for (const Pair &p : near)
        for (int i : {p.a, p.b})
            closest[size_t(i)] += isClosest(p, i) ? 1 : 0;
    for (const Pair &p : near) {
        int &a = partner[size_t(p.a)], &b = partner[size_t(p.b)];
        if (a < 0 && b < 0 && isClosest(p, p.a) && isClosest(p, p.b) &&
            closest[size_t(p.a)] == 1 && closest[size_t(p.b)] == 1) {
            a = p.b;
            b = p.a;
        }
    }
    for (size_t i = 0; i < count; ++i) {
        if (partner[i] < 0 && RigExecFinitePointKernel(restPositions[i]) &&
            2.0 * std::abs(offset(i)) <= reach && closest[i] < 2)
            partner[i] = int(i);
        pairs->centralCount += partner[i] == int(i) ? 1 : 0;
        pairs->unmatchedCount += partner[i] < 0 ? 1 : 0;
    }
    return true;
}

} // namespace rigExec
