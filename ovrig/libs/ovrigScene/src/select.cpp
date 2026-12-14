// Rings and mirror images of a mesh selection -- see select.h.
#include "select.h"

#include "pxr/base/gf/vec3d.h"
#include "pxr/base/gf/vec3f.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>

namespace ovrig {
namespace {

using Edge = std::pair<int, int>;

enum { kFace = 0, kPoint = 1, kEdge = 2 };

// The corners of each face whose indices are all points of the mesh; a
// face that is not sound has none and keeps its place.
struct Faces {
    std::vector<int> starts;
    std::vector<int> corners;

    Faces(const VtIntArray &counts, const VtIntArray &indices,
          size_t pointCount)
    {
        const size_t total = indices.size();
        size_t at = 0;
        starts.reserve(counts.size() + 1);
        for (const int n : counts) {
            starts.push_back(int(corners.size()));
            const size_t count = n > 0 ? size_t(n) : 0;
            bool sound = count >= 2 && at + count <= total;
            for (size_t k = 0; sound && k < count; ++k) {
                const int point = indices[at + k];
                sound = point >= 0 && size_t(point) < pointCount;
            }
            for (size_t k = 0; sound && k < count; ++k) {
                corners.push_back(indices[at + k]);
            }
            at += count;
        }
        starts.push_back(int(corners.size()));
    }

    size_t Count() const
    {
        return starts.size() - 1;
    }

    template <typename Fn> void EachEdge(Fn &&fn) const
    {
        for (size_t f = 0; f < Count(); ++f) {
            const int begin = starts[f], n = starts[f + 1] - begin;
            for (int k = 0; k < n; ++k) {
                const int a = corners[begin + k];
                const int b = corners[begin + (k + 1) % n];
                if (a != b) {
                    fn(std::min(a, b), std::max(a, b));
                }
            }
        }
    }

    std::vector<Edge> Edges() const
    {
        std::vector<Edge> edges;
        EachEdge([&](int a, int b) { edges.emplace_back(a, b); });
        std::sort(edges.begin(), edges.end());
        edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
        return edges;
    }
};

std::vector<Edge>
Pairs(const std::vector<int> &flat, size_t pointCount)
{
    std::vector<Edge> edges;
    for (size_t i = 0; i + 1 < flat.size(); i += 2) {
        const int a = std::min(flat[i], flat[i + 1]);
        const int b = std::max(flat[i], flat[i + 1]);
        if (a >= 0 && size_t(b) < pointCount && a != b) {
            edges.emplace_back(a, b);
        }
    }
    std::sort(edges.begin(), edges.end());
    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
    return edges;
}

std::vector<int>
Listed(const std::vector<uint8_t> &flags)
{
    std::vector<int> out;
    for (size_t i = 0; i < flags.size(); ++i) {
        if (flags[i]) {
            out.push_back(int(i));
        }
    }
    return out;
}

// One cell of a grid whose cells are the tolerance across.
uint64_t
Cell(int64_t x, int64_t y, int64_t z)
{
    const uint64_t mask = (uint64_t(1) << 21) - 1;
    return ((uint64_t(x) & mask) << 42) | ((uint64_t(y) & mask) << 21) |
           (uint64_t(z) & mask);
}

// Each point's image in the plane at `plane`, and how many have none.
size_t
PairPoints(const VtVec3fArray &rest, int axis, double plane, double tolerance,
           const GfVec3d &low, std::vector<int> *images)
{
    const auto cell = [&](const GfVec3d &p, int k) {
        return int64_t(std::floor((p[k] - low[k]) / tolerance));
    };
    std::vector<std::pair<uint64_t, int>> grid;
    grid.reserve(rest.size());
    for (size_t i = 0; i < rest.size(); ++i) {
        const GfVec3d p(rest[i]);
        grid.emplace_back(Cell(cell(p, 0), cell(p, 1), cell(p, 2)), int(i));
    }
    std::sort(grid.begin(), grid.end());
    images->assign(rest.size(), -1);
    size_t unmatched = 0;
    for (size_t i = 0; i < rest.size(); ++i) {
        GfVec3d image(rest[i]);
        image[axis] = 2.0 * plane - image[axis];
        const int64_t at[3] = {cell(image, 0), cell(image, 1), cell(image, 2)};
        double nearest = tolerance * tolerance;
        int found = -1;
        for (int64_t dx = -1; dx <= 1; ++dx) {
            for (int64_t dy = -1; dy <= 1; ++dy) {
                for (int64_t dz = -1; dz <= 1; ++dz) {
                    const uint64_t key =
                        Cell(at[0] + dx, at[1] + dy, at[2] + dz);
                    auto it = std::lower_bound(grid.begin(), grid.end(),
                                               std::make_pair(key, -1));
                    for (; it != grid.end() && it->first == key; ++it) {
                        const double d =
                            (GfVec3d(rest[it->second]) - image).GetLengthSq();
                        // The nearest, and of two as near the lower.
                        if (d < nearest ||
                            (d == nearest && found >= 0 &&
                             it->second < found) ||
                            (d == nearest && found < 0)) {
                            nearest = d;
                            found = it->second;
                        }
                    }
                }
            }
        }
        (*images)[i] = found;
        unmatched += found < 0;
    }
    return unmatched;
}

struct CornersHash {
    size_t operator()(const std::vector<int> &corners) const
    {
        size_t h = 1469598103934665603ull;
        for (const int c : corners) {
            h = (h ^ size_t(c)) * 1099511628211ull;
        }
        return h;
    }
};

} // namespace

std::vector<int>
SelectionRing(const VtIntArray &counts, const VtIntArray &indices,
              size_t pointCount, int element, const std::vector<int> &selected,
              bool shrink)
{
    const Faces faces(counts, indices, pointCount);
    if (element == kPoint) {
        std::vector<uint8_t> in(pointCount, 0), out;
        for (const int p : selected) {
            if (p >= 0 && size_t(p) < pointCount) {
                in[size_t(p)] = 1;
            }
        }
        out = in;
        faces.EachEdge([&](int a, int b) {
            if (shrink) {
                out[size_t(a)] &= in[size_t(b)];
                out[size_t(b)] &= in[size_t(a)];
            } else {
                out[size_t(a)] |= in[size_t(b)];
                out[size_t(b)] |= in[size_t(a)];
            }
        });
        return Listed(out);
    }
    if (element == kFace) {
        std::vector<uint8_t> in(faces.Count(), 0);
        for (const int f : selected) {
            if (f >= 0 && size_t(f) < faces.Count()) {
                in[size_t(f)] = 1;
            }
        }
        // A point is marked when a face of the kind that spreads is on
        // it: a selected one to grow, an unselected one to shrink.
        std::vector<uint8_t> marked(pointCount, 0), out = in;
        for (size_t f = 0; f < faces.Count(); ++f) {
            if (bool(in[f]) != shrink) {
                for (int k = faces.starts[f]; k < faces.starts[f + 1]; ++k) {
                    marked[size_t(faces.corners[size_t(k)])] = 1;
                }
            }
        }
        for (size_t f = 0; f < faces.Count(); ++f) {
            bool any = false;
            for (int k = faces.starts[f]; !any && k < faces.starts[f + 1];
                 ++k) {
                any = marked[size_t(faces.corners[size_t(k)])] != 0;
            }
            if (any) {
                out[f] = shrink ? 0 : 1;
            }
        }
        return Listed(out);
    }
    if (element != kEdge) {
        return selected;
    }
    const std::vector<Edge> all = faces.Edges();
    std::vector<Edge> in = Pairs(selected, pointCount);
    // Only the mesh's own edges are selected.
    std::vector<Edge> own;
    std::set_intersection(in.begin(), in.end(), all.begin(), all.end(),
                          std::back_inserter(own));
    std::vector<uint8_t> marked(pointCount, 0);
    for (const Edge &edge : all) {
        const bool chosen = std::binary_search(own.begin(), own.end(), edge);
        if (chosen != shrink) {
            marked[size_t(edge.first)] = marked[size_t(edge.second)] = 1;
        }
    }
    std::vector<int> out;
    for (const Edge &edge : all) {
        const bool chosen = std::binary_search(own.begin(), own.end(), edge);
        const bool touched =
            marked[size_t(edge.first)] || marked[size_t(edge.second)];
        if (shrink ? (chosen && !touched) : (chosen || touched)) {
            out.push_back(edge.first);
            out.push_back(edge.second);
        }
    }
    return out;
}

MirrorTable
BuildMirror(const VtVec3fArray &rest, const VtIntArray &counts,
            const VtIntArray &indices, int axis)
{
    MirrorTable table;
    axis = std::clamp(axis, 0, 2);
    const Faces faces(counts, indices, rest.size());
    table.edges = faces.Edges();
    table.faces.assign(faces.Count(), -1);
    if (rest.empty()) {
        return table;
    }
    GfVec3d low(rest[0]), high(rest[0]);
    for (const GfVec3f &p : rest) {
        for (int k = 0; k < 3; ++k) {
            low[k] = std::min(low[k], double(p[k]));
            high[k] = std::max(high[k], double(p[k]));
        }
    }
    table.tolerance = std::max((high - low).GetLength() * 1e-3, 1e-9);
    table.pointsUnmatched =
        PairPoints(rest, axis, 0.0, table.tolerance, low, &table.points);
    if (table.pointsUnmatched > 0) {
        const double middle = 0.5 * (low[axis] + high[axis]);
        std::vector<int> centred;
        const size_t unmatched =
            PairPoints(rest, axis, middle, table.tolerance, low, &centred);
        if (unmatched < table.pointsUnmatched) {
            table.plane = middle;
            table.pointsUnmatched = unmatched;
            table.points.swap(centred);
        }
    }
    // A face's image is the face on the images of its corners.
    std::unordered_map<std::vector<int>, int, CornersHash> byCorners;
    std::vector<int> corners;
    const auto sorted = [&](size_t f, bool image) {
        corners.clear();
        for (int k = faces.starts[f]; k < faces.starts[f + 1]; ++k) {
            const int c = faces.corners[size_t(k)];
            corners.push_back(image ? table.points[size_t(c)] : c);
        }
        std::sort(corners.begin(), corners.end());
        return !corners.empty() && corners.front() >= 0;
    };
    for (size_t f = 0; f < faces.Count(); ++f) {
        if (sorted(f, false)) {
            byCorners.emplace(corners, int(f));
        }
    }
    for (size_t f = 0; f < faces.Count(); ++f) {
        if (sorted(f, true)) {
            const auto it = byCorners.find(corners);
            table.faces[f] = it == byCorners.end() ? -1 : it->second;
        }
    }
    return table;
}

size_t
MirrorSelection(const MirrorTable &table, int element,
                const std::vector<int> &selected, std::vector<int> *out)
{
    out->clear();
    size_t unmatched = 0;
    const auto image = [](const std::vector<int> &of, int i) {
        return i >= 0 && size_t(i) < of.size() ? of[size_t(i)] : -1;
    };
    if (element == kEdge) {
        for (size_t i = 0; i + 1 < selected.size(); i += 2) {
            const int a = image(table.points, selected[i]);
            const int b = image(table.points, selected[i + 1]);
            const Edge edge(std::min(a, b), std::max(a, b));
            const bool found = a >= 0 && b >= 0 &&
                               std::binary_search(table.edges.begin(),
                                                  table.edges.end(), edge);
            out->push_back(found ? edge.first : -1);
            out->push_back(found ? edge.second : -1);
            unmatched += !found;
        }
        return unmatched;
    }
    const std::vector<int> &of = element == kFace ? table.faces : table.points;
    for (const int i : selected) {
        out->push_back(image(of, i));
        unmatched += out->back() < 0;
    }
    return unmatched;
}

} // namespace ovrig
