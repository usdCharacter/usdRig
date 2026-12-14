// Distance along a mesh's surface -- see surface.h.
#include "surface.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <utility>

namespace ovrig {
namespace {

const float kFar = std::numeric_limits<float>::infinity();
// A face with more corners than this joins its neighbours only: every
// pair would be quadratic.
const int kMaxJoinedFace = 8;

void
Rows(size_t count, std::vector<std::pair<uint32_t, uint32_t>> *pairs,
     std::vector<uint32_t> *starts, std::vector<uint32_t> *values)
{
    std::sort(pairs->begin(), pairs->end());
    pairs->erase(std::unique(pairs->begin(), pairs->end()), pairs->end());
    starts->assign(count + 1, 0);
    values->resize(pairs->size());
    for (const auto &pair : *pairs) {
        ++(*starts)[pair.first + 1];
    }
    for (size_t i = 0; i < count; ++i) {
        (*starts)[i + 1] += (*starts)[i];
    }
    for (size_t i = 0; i < pairs->size(); ++i) {
        (*values)[i] = (*pairs)[i].second;
    }
}

} // namespace

SurfaceGraph::SurfaceGraph(const VtIntArray &counts, const VtIntArray &indices,
                           const std::vector<int> &starts, size_t pointCount)
    : _pointCount(pointCount)
{
    std::vector<std::pair<uint32_t, uint32_t>> joined, faces;
    const int total = int(indices.size());
    for (size_t f = 0; f < starts.size() && f < counts.size(); ++f) {
        const int start = starts[f];
        const int n = counts[f];
        bool sound = n >= 2 && start >= 0 && start + n <= total;
        for (int k = 0; sound && k < n; ++k) {
            const int point = indices[start + k];
            sound = point >= 0 && size_t(point) < pointCount;
        }
        // An unsound face keeps its place, with no corners, so a face
        // index means the same here as on the mesh.
        _faceStarts.push_back(int(_faceIndices.size()));
        if (!sound) {
            continue;
        }
        for (int k = 0; k < n; ++k) {
            const uint32_t a = uint32_t(indices[start + k]);
            _faceIndices.push_back(int(a));
            faces.emplace_back(a, uint32_t(f));
            for (int j = 1; j < n; ++j) {
                const bool edge = j == 1 || j == n - 1;
                const uint32_t b = uint32_t(indices[start + (k + j) % n]);
                if ((edge || n <= kMaxJoinedFace) && a != b) {
                    joined.emplace_back(a, b);
                }
            }
        }
    }
    _faceStarts.push_back(int(_faceIndices.size()));
    Rows(pointCount, &joined, &_nearStarts, &_near);
    Rows(pointCount, &faces, &_faceOfStarts, &_faceOf);
    _distance.assign(pointCount, kFar);
    _world.resize(pointCount);
    _placed.assign(pointCount, 0);
    _faceSeen.assign(_faceStarts.size() - 1, 0);
}

const GfVec3d &
SurfaceGraph::_World(const VtVec3fArray &points, const GfMatrix4d &toWorld,
                     int point)
{
    if (!_placed[size_t(point)]) {
        _placed[size_t(point)] = 1;
        _placedList.push_back(uint32_t(point));
        _world[size_t(point)] = toWorld.Transform(GfVec3d(points[point]));
    }
    return _world[size_t(point)];
}

void
SurfaceGraph::_Offer(uint32_t point, float distance, float reach, _Open *open)
{
    if (distance <= reach && distance < _distance[point]) {
        if (_distance[point] == kFar) {
            _reached.push_back(point);
        }
        _distance[point] = distance;
        open->emplace(distance, point);
    }
}

void
SurfaceGraph::_Walk(const VtVec3fArray &points, const GfMatrix4d &toWorld,
                    float reach, _Open *open)
{
    while (!open->empty()) {
        const std::pair<float, uint32_t> next = open->top();
        open->pop();
        if (next.first > _distance[next.second]) {
            continue;
        }
        const GfVec3d from = _World(points, toWorld, int(next.second));
        for (uint32_t i = _nearStarts[next.second];
             i < _nearStarts[next.second + 1]; ++i) {
            const uint32_t to = _near[i];
            if (_distance[to] <= next.first) {
                continue;
            }
            _Offer(to,
                   next.first + float((_World(points, toWorld, int(to)) - from)
                                          .GetLength()),
                   reach, open);
        }
    }
    std::sort(_reached.begin(), _reached.end());
}

void
SurfaceGraph::_Forget()
{
    for (const uint32_t point : _reached) {
        _distance[point] = kFar;
    }
    for (const uint32_t point : _placedList) {
        _placed[point] = 0;
    }
    for (const uint32_t f : _faceList) {
        _faceSeen[f] = 0;
    }
    _reached.clear();
    _placedList.clear();
    _faceList.clear();
}

void
SurfaceGraph::ReachFrom(const VtVec3fArray &points, const GfMatrix4d &toWorld,
                        const std::vector<uint32_t> &sources, double radius,
                        SurfaceReach *out)
{
    out->points.clear();
    out->distances.clear();
    out->rim.clear();
    if (points.size() != _pointCount || !(radius >= 0.0)) {
        return;
    }
    _Open open;
    const float reach = float(radius);
    for (const uint32_t source : sources) {
        if (source < _pointCount) {
            _Offer(source, 0.0f, reach, &open);
        }
    }
    _Walk(points, toWorld, reach, &open);
    out->points = _reached;
    out->distances.reserve(_reached.size());
    for (const uint32_t point : _reached) {
        out->distances.push_back(_distance[point]);
    }
    _Forget();
}

void
SurfaceGraph::Reach(const VtVec3fArray &points, const GfMatrix4d &toWorld,
                    int face, const GfVec3d &world, double radius,
                    SurfaceReach *out)
{
    out->points.clear();
    out->distances.clear();
    out->rim.clear();
    if (points.size() != _pointCount || face < 0 ||
        size_t(face) + 1 >= _faceStarts.size() || !(radius >= 0.0)) {
        return;
    }
    _Open open;
    const float reach = float(radius);
    for (int i = _faceStarts[size_t(face)]; i < _faceStarts[size_t(face) + 1];
         ++i) {
        const int point = _faceIndices[size_t(i)];
        _Offer(uint32_t(point),
               float((_World(points, toWorld, point) - world).GetLength()),
               reach, &open);
    }
    _Walk(points, toWorld, reach, &open);
    out->points = _reached;
    out->distances.reserve(_reached.size());
    for (const uint32_t point : _reached) {
        out->distances.push_back(_distance[point]);
    }
    // The line at the radius: where each face's edges leave what was
    // reached, joined across the face.
    for (const uint32_t point : _reached) {
        for (uint32_t i = _faceOfStarts[point]; i < _faceOfStarts[point + 1];
             ++i) {
            const uint32_t f = _faceOf[i];
            if (_faceSeen[f]) {
                continue;
            }
            _faceSeen[f] = 1;
            _faceList.push_back(f);
            const int start = _faceStarts[f];
            const int n = _faceStarts[f + 1] - start;
            GfVec3f held(0.0f);
            bool holding = false;
            for (int k = 0; k < n; ++k) {
                int a = _faceIndices[size_t(start + k)];
                int b = _faceIndices[size_t(start + (k + 1) % n)];
                const bool aIn = _distance[size_t(a)] != kFar;
                if (aIn == (_distance[size_t(b)] != kFar)) {
                    continue;
                }
                if (!aIn) {
                    std::swap(a, b);
                }
                const GfVec3d pa = _World(points, toWorld, a);
                const GfVec3d pb = _World(points, toWorld, b);
                const double length = (pb - pa).GetLength();
                const double t =
                    length > 0.0
                        ? std::min((radius - _distance[size_t(a)]) / length,
                                   1.0)
                        : 0.0;
                const GfVec3f at(pa + (pb - pa) * t);
                if (holding) {
                    out->rim.push_back(held);
                    out->rim.push_back(at);
                }
                held = at;
                holding = !holding;
            }
        }
    }
    _Forget();
}

void
NearPoints(const VtVec3fArray &points, const GfMatrix4d &toWorld,
           const std::vector<uint32_t> &sources, double radius,
           SurfaceReach *out)
{
    out->points.clear();
    out->distances.clear();
    out->rim.clear();
    if (sources.empty() || !(radius >= 0.0)) {
        return;
    }
    // The sources go in a grid of cells a radius wide, so a point is
    // measured against those of its own cell and the ones around it.
    const double cell = std::max(radius, 1e-9);
    const auto key = [cell](const GfVec3d &p, int dx, int dy, int dz) {
        const int64_t x = int64_t(std::floor(p[0] / cell)) + dx;
        const int64_t y = int64_t(std::floor(p[1] / cell)) + dy;
        const int64_t z = int64_t(std::floor(p[2] / cell)) + dz;
        return uint64_t(x) * 73856093u ^ uint64_t(y) * 19349663u ^
               uint64_t(z) * 83492791u;
    };
    std::unordered_multimap<uint64_t, GfVec3d> cells;
    cells.reserve(sources.size());
    for (const uint32_t source : sources) {
        if (source < points.size()) {
            const GfVec3d at = toWorld.Transform(GfVec3d(points[source]));
            cells.emplace(key(at, 0, 0, 0), at);
        }
    }
    const double limit = radius * radius;
    for (size_t i = 0; i < points.size(); ++i) {
        const GfVec3d at = toWorld.Transform(GfVec3d(points[i]));
        double least = std::numeric_limits<double>::infinity();
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dz = -1; dz <= 1; ++dz) {
                    const auto range = cells.equal_range(key(at, dx, dy, dz));
                    for (auto it = range.first; it != range.second; ++it) {
                        least =
                            std::min(least, (it->second - at).GetLengthSq());
                    }
                }
            }
        }
        if (least <= limit) {
            out->points.push_back(uint32_t(i));
            out->distances.push_back(float(std::sqrt(least)));
        }
    }
}

} // namespace ovrig
