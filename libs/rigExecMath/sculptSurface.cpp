#include "rigExecMath/sculptSurface.h"

#include "rigExecMath/internal/sculptRegion.h"
#include "rigExecMath/sculptBrushKernel.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numeric>

namespace rigExec {

namespace {

using Node = spatialAccelDetail::BvhNode;
constexpr float kInfinity = std::numeric_limits<float>::infinity();

void
Empty(Node *node)
{
    for (int k = 0; k < 3; ++k) {
        node->lo[k] = kInfinity;
        node->hi[k] = -kInfinity;
    }
}

void
Include(Node *node, const RrVec3f &p)
{
    if (!RigExecFinitePointKernel(p))
        return;
    for (int k = 0; k < 3; ++k) {
        node->lo[k] = std::min(node->lo[k], p[k]);
        node->hi[k] = std::max(node->hi[k], p[k]);
    }
}

/// Where the ray enters the box, infinity when it misses.
double
BoxEntry(const Node &node, const RrVec3d &origin, const RrVec3d &inverse,
         double nearest)
{
    if (!(node.lo[0] <= node.hi[0]))
        return kInfinity;
    double enter = 0.0, leave = nearest;
    for (int k = 0; k < 3; ++k) {
        if (!std::isfinite(inverse[k])) {
            // Along the slab: in it all the way, or never.
            if (origin[k] < double(node.lo[k]) ||
                origin[k] > double(node.hi[k]))
                return kInfinity;
            continue;
        }
        double a = (double(node.lo[k]) - origin[k]) * inverse[k];
        double b = (double(node.hi[k]) - origin[k]) * inverse[k];
        if (a > b)
            std::swap(a, b);
        enter = std::max(enter, a);
        leave = std::min(leave, b);
    }
    return enter <= leave * (1.0 + 1e-12) ? enter : double(kInfinity);
}

} // namespace

RigExecSculptSurface::RigExecSculptSurface(RigExecSculptTopology::Ptr topology,
                                           const RrVec3f *points,
                                           RigExecRangeRunner ranges)
    : _topology(std::move(topology)), _ranges(std::move(ranges))
{
    if (!_topology)
        _topology = RigExecSculptTopology::Create(0, nullptr, 0, nullptr, 0);
    const size_t count = _topology->PointCount();
    if (points)
        _points.assign(points, points + count);
    else
        _points.assign(count, RrVec3f(0.0f));
    for (size_t p = 0; p < count; ++p)
        if (_topology->Faces(int(p)).empty())
            _loosePoints.push_back(int(p));
    _pointMark.assign(count, 0);
    Rebuild();
}

void
RigExecSculptSurface::Rebuild()
{
    const size_t faces = _topology->FaceCount();
    const size_t primitives = faces + _loosePoints.size();
    // The tree sorts by bounds, which must be numbers; a face without any
    // sorts at the origin.
    std::vector<float> bounds(primitives * 6, 0.0f);
    RigExecRunSculptRange(_ranges, primitives, 4096, [&](size_t b, size_t e) {
        for (size_t i = b; i < e; ++i) {
            Node box;
            Empty(&box);
            if (i < faces) {
                for (int p : _topology->Corners(int(i)))
                    Include(&box, _points[size_t(p)]);
            } else {
                Include(&box, _points[size_t(_LoosePointOf(int(i)))]);
            }
            if (!(box.lo[0] <= box.hi[0]))
                continue;
            std::copy_n(box.lo, 3, bounds.data() + 6 * i);
            std::copy_n(box.hi, 3, bounds.data() + 6 * i + 3);
        }
    });
    spatialAccelDetail::BuildBvh(primitives, bounds.data(), &_nodes, &_order,
                                 _kLeafSize);
    _nodes.shrink_to_fit();
    _parent.assign(_nodes.size(), 0);
    _nodeMark.assign(_nodes.size(), 0);
    _leafOf.assign(primitives, 0);
    _ownedStart.assign(_nodes.size() + 1, 0);
    _owned.clear();
    _owned.reserve(_points.size());
    const uint32_t mark = _NextMark();
    for (size_t n = 0; n < _nodes.size(); ++n) {
        const Node &node = _nodes[n];
        if (node.count == 0) {
            _parent[node.child] = _parent[node.child + 1] = uint32_t(n);
        }
        for (uint32_t k = 0; k < node.count; ++k) {
            const uint32_t primitive = _order[node.child + k];
            _leafOf[primitive] = uint32_t(n);
            if (primitive >= faces) {
                _owned.push_back(_LoosePointOf(int(primitive)));
                continue;
            }
            for (int p : _topology->Corners(int(primitive))) {
                if (_pointMark[size_t(p)] != mark) {
                    _pointMark[size_t(p)] = mark;
                    _owned.push_back(p);
                }
            }
        }
        _ownedStart[n + 1] = uint32_t(_owned.size());
    }
    _FitAll();
}

uint32_t
RigExecSculptSurface::_NextMark()
{
    if (++_mark == 0) {
        std::fill(_nodeMark.begin(), _nodeMark.end(), 0);
        std::fill(_pointMark.begin(), _pointMark.end(), 0);
        _mark = 1;
    }
    return _mark;
}

void
RigExecSculptSurface::_FitLeaf(Node *node) const
{
    Empty(node);
    const size_t faces = _topology->FaceCount();
    for (uint32_t k = 0; k < node->count; ++k) {
        const uint32_t primitive = _order[node->child + k];
        if (primitive >= faces) {
            Include(node, _points[size_t(_LoosePointOf(int(primitive)))]);
            continue;
        }
        for (int p : _topology->Corners(int(primitive)))
            Include(node, _points[size_t(p)]);
    }
}

void
RigExecSculptSurface::_FitParent(Node *node) const
{
    const Node &a = _nodes[node->child], &b = _nodes[node->child + 1];
    for (int k = 0; k < 3; ++k) {
        node->lo[k] = std::min(a.lo[k], b.lo[k]);
        node->hi[k] = std::max(a.hi[k], b.hi[k]);
    }
}

void
RigExecSculptSurface::_FitAll()
{
    RigExecRunSculptRange(_ranges, _nodes.size(), 64, [&](size_t b, size_t e) {
        for (size_t n = b; n < e; ++n)
            if (_nodes[n].count > 0)
                _FitLeaf(&_nodes[n]);
    });
    for (size_t n = _nodes.size(); n-- > 0;)
        if (_nodes[n].count == 0 && !_order.empty())
            _FitParent(&_nodes[n]);
}

void
RigExecSculptSurface::_Refit(const int *indices, size_t count)
{
    _looseness = 0.0;
    if (_nodes.empty())
        return;
    const uint32_t mark = _NextMark();
    _dirty.clear();
    const auto touch = [&](uint32_t node) {
        if (_nodeMark[node] != mark) {
            _nodeMark[node] = mark;
            _dirty.push_back(node);
        }
    };
    for (size_t i = 0; i < count; ++i) {
        const RigExecBorrowedSpan<int> faces = _topology->Faces(indices[i]);
        for (int face : faces)
            touch(_leafOf[size_t(face)]);
        if (faces.empty()) {
            const auto loose = std::lower_bound(_loosePoints.begin(),
                                                _loosePoints.end(), indices[i]);
            touch(_leafOf[_topology->FaceCount() +
                          size_t(loose - _loosePoints.begin())]);
        }
    }
    const size_t leaves = _dirty.size();
    RigExecRunSculptRange(_ranges, leaves, 64, [&](size_t b, size_t e) {
        for (size_t i = b; i < e; ++i)
            _FitLeaf(&_nodes[_dirty[i]]);
    });
    for (size_t i = 0; i < _dirty.size(); ++i)
        touch(_parent[_dirty[i]]);
    // Children before parents.
    std::sort(_dirty.begin() + ptrdiff_t(leaves), _dirty.end(),
              std::greater<>());
    for (size_t i = leaves; i < _dirty.size(); ++i)
        if (_nodes[_dirty[i]].count == 0)
            _FitParent(&_nodes[_dirty[i]]);
}

void
RigExecSculptSurface::SetPoints(const RrVec3f *points)
{
    if (!points)
        return;
    std::copy_n(points, _points.size(), _points.begin());
    _FitAll();
}

void
RigExecSculptSurface::MovePoints(const int *indices, const RrVec3f *points,
                                 size_t count)
{
    for (size_t i = 0; i < count; ++i)
        _points[size_t(indices[i])] = points[i];
    _Refit(indices, count);
}

void
RigExecSculptSurface::_MoveLoosely(const int *indices, const RrVec3f *points,
                                   size_t count)
{
    double furthest = 0.0;
    for (size_t i = 0; i < count; ++i) {
        RrVec3f &p = _points[size_t(indices[i])];
        const double far = (RrVec3d(points[i]) - RrVec3d(p)).GetLength();
        // From a place that is not finite: it was in no box.
        furthest = far >= 0.0 ? std::max(furthest, far) : double(kInfinity);
        p = points[i];
    }
    _looseness += furthest;
}

void
RigExecSculptSurface::SetMask(const float *mask)
{
    if (!mask) {
        _mask.clear();
        return;
    }
    _mask.resize(_points.size());
    for (size_t p = 0; p < _mask.size(); ++p)
        _mask[p] = RigExecSculptUnit(mask[p]);
}

void
RigExecSculptSurface::PointsInRadius(const RrVec3f &center, float radius,
                                     std::vector<int> *out) const
{
    _VisitInRadius(center, radius, [out](int p, float) { out->push_back(p); });
}

RigExecSculptHit
RigExecSculptSurface::Raycast(const RigExecSculptRay &ray) const
{
    RigExecSculptHit hit;
    const RrVec3d origin(ray.origin);
    RrVec3d direction(ray.direction);
    const double length = direction.GetLength();
    if (_order.empty() || !(length > 0.0) || !std::isfinite(length) ||
        !RigExecFinitePointKernel(ray.origin) || !(ray.maxDistance >= 0))
        return hit;
    direction /= length;
    const RrVec3d inverse(1.0 / direction[0], 1.0 / direction[1],
                          1.0 / direction[2]);
    double nearest = double(ray.maxDistance);
    RrVec3d normal(0.0);
    // Within the outline by a hair, so a ray never slips between two faces.
    constexpr double slack = 1e-9;
    const auto cast = [&](int face) {
        const RigExecBorrowedSpan<int> row = _topology->Corners(face);
        for (size_t k = 1; k + 1 < row.size(); ++k) {
            const RrVec3d a(_points[size_t(row[0])]);
            const RrVec3d ab = RrVec3d(_points[size_t(row[k])]) - a;
            const RrVec3d ac = RrVec3d(_points[size_t(row[k + 1])]) - a;
            const RrVec3d area = ab ^ ac;
            const double facing = -(area * direction);
            const bool back =
                _topology->IsLeftHanded() ? facing > 0.0 : facing < 0.0;
            if (facing == 0.0 || (ray.cullBackFaces && back))
                continue;
            const RrVec3d out = origin - a;
            const RrVec3d turn = out ^ direction;
            const double u = (ac * turn) / facing;
            const double v = -(ab * turn) / facing;
            const double t = (out * area) / facing;
            if (!(u >= -slack) || !(v >= -slack) || !(u + v <= 1 + slack) ||
                !(t >= 0.0))
                continue;
            // Equal distances keep the lower face, so the answer does not
            // depend on the tree.
            if (t < nearest || (t == nearest && (!hit || face < hit.face))) {
                nearest = t;
                hit.face = face;
                normal = area;
            }
        }
    };
    uint32_t stack[64];
    int top = 0;
    stack[top++] = 0;
    while (top > 0) {
        const Node &node = _nodes[stack[--top]];
        if (BoxEntry(node, origin, inverse, nearest) == double(kInfinity))
            continue;
        if (node.count == 0) {
            const bool leftFirst =
                BoxEntry(_nodes[node.child], origin, inverse, nearest) <=
                BoxEntry(_nodes[node.child + 1], origin, inverse, nearest);
            stack[top++] = node.child + (leftFirst ? 1 : 0);
            stack[top++] = node.child + (leftFirst ? 0 : 1);
            continue;
        }
        for (uint32_t k = 0; k < node.count; ++k)
            if (_order[node.child + k] < _topology->FaceCount())
                cast(int(_order[node.child + k]));
    }
    if (hit) {
        hit.distance = float(nearest);
        hit.position = RrVec3f(origin + direction * nearest);
        hit.normal = RrVec3f(normal.GetNormalized(0.0)) *
                     (_topology->IsLeftHanded() ? -1.0f : 1.0f);
        hit.point = _NearestCorner(hit.face, hit.position);
    }
    return hit;
}

int
RigExecSculptSurface::_NearestCorner(int face, const RrVec3f &position) const
{
    int nearest = -1;
    float best = kInfinity;
    for (int p : _topology->Corners(face)) {
        const float distance = (_points[size_t(p)] - position).GetLengthSq();
        if (distance < best) {
            best = distance;
            nearest = p;
        }
    }
    return nearest;
}

RigExecSculptHit
RigExecSculptSurface::ClosestPoint(const RrVec3f &position, float maxDistance,
                                   const RrVec3f &facing) const
{
    RigExecSculptHit hit;
    if (_order.empty() || !RigExecFinitePointKernel(position) ||
        !(maxDistance >= 0))
        return hit;
    const bool faces = facing.GetLengthSq() > 0.0f;
    const float side = _topology->IsLeftHanded() ? -1.0f : 1.0f;
    float best = maxDistance * maxDistance;
    // With points outside their boxes, a box may hold what is this much
    // nearer; with a hair more for the rounding.
    const double loose = _looseness * (1.0 + 1e-5);
    const auto within = [&](const Node &node) {
        const float distance = RigExecSculptBoxDistanceSq(node, position);
        if (distance <= best)
            return true;
        if (!(loose > 0.0))
            return false;
        const double reach = (std::sqrt(double(best)) + loose) * (1.0 + 1e-6);
        return double(distance) <= reach * reach;
    };
    const auto read = [this](int p) { return _points[size_t(p)]; };
    uint32_t stack[64];
    int top = 0;
    stack[top++] = 0;
    while (top > 0) {
        const Node &node = _nodes[stack[--top]];
        if (!within(node))
            continue;
        if (node.count == 0) {
            const bool leftFirst =
                RigExecSculptBoxDistanceSq(_nodes[node.child], position) <=
                RigExecSculptBoxDistanceSq(_nodes[node.child + 1], position);
            stack[top++] = node.child + (leftFirst ? 1 : 0);
            stack[top++] = node.child + (leftFirst ? 0 : 1);
            continue;
        }
        for (uint32_t k = 0; k < node.count; ++k) {
            const uint32_t face = _order[node.child + k];
            if (face >= _topology->FaceCount())
                continue;
            RrVec3f place, normal(0.0f);
            const float distance = RigExecClosestOnFaceKernel(
                position, _topology->Corners(int(face)), read, &place, &normal);
            if (!(distance <= best) || distance == kInfinity ||
                (distance == best && hit && int(face) > hit.face) ||
                (faces && normal * facing * side < 0.0f))
                continue;
            best = distance;
            hit.face = int(face);
            hit.position = place;
            hit.normal = normal;
        }
    }
    if (hit) {
        hit.distance = std::sqrt(best);
        const float length = hit.normal.GetLength();
        hit.normal =
            length > 0.0f ? hit.normal * (side / length) : RrVec3f(0.0f);
        hit.point = _NearestCorner(hit.face, hit.position);
    }
    return hit;
}

void
RigExecSculptSurface::PointsAlong(const RrVec3f &center, int face, float radius,
                                  std::vector<int> *out,
                                  std::vector<float> *distances)
{
    out->clear();
    distances->clear();
    if (face < 0 || size_t(face) >= _topology->FaceCount())
        face = ClosestPoint(center, radius).face;
    if (face < 0)
        return;
    _slotOf.resize(_points.size(), -1);
    RigExecMarchSurfaceDistanceKernel(
        *_topology, _points.data(),
        [&](const auto &offer) {
            for (int p : _topology->Corners(face))
                offer(p, (_points[size_t(p)] - center).GetLength());
        },
        radius, _slotOf.data(), out, distances, &_march);
    for (int p : *out)
        _slotOf[size_t(p)] = -1;
}

void
RigExecSculptSurface::PointsAlong(const int *sources, size_t count,
                                  float radius, std::vector<int> *out,
                                  std::vector<float> *distances)
{
    _slotOf.resize(_points.size(), -1);
    RigExecMarchSurfaceDistanceKernel(
        *_topology, _points.data(),
        [&](const auto &offer) {
            for (size_t i = 0; i < count; ++i)
                if (sources[i] >= 0 && size_t(sources[i]) < _points.size())
                    offer(sources[i], 0.0f);
        },
        radius, _slotOf.data(), out, distances, &_march);
    for (int p : *out)
        _slotOf[size_t(p)] = -1;
}

RrVec3f
RigExecSculptSurface::Normal(int point) const
{
    return RigExecPointNormalKernel<RrVec3f>(
        *_topology, point, [this](int p) { return _points[size_t(p)]; });
}

void
RigExecSculptSurface::PointsAround(const int *indices, size_t count,
                                   std::vector<int> *out)
{
    const uint32_t mark = _NextMark();
    out->clear();
    const auto add = [&](int p) {
        if (_pointMark[size_t(p)] != mark) {
            _pointMark[size_t(p)] = mark;
            out->push_back(p);
        }
    };
    for (size_t i = 0; i < count; ++i) {
        add(indices[i]);
        for (int face : _topology->Faces(indices[i]))
            for (int p : _topology->Corners(face))
                add(p);
    }
}

size_t
RigExecSculptSurface::Bytes() const
{
    return RigExecSculptBytes(_points, _mask, _nodes, _order, _parent,
                              _loosePoints, _leafOf, _ownedStart, _owned,
                              _nodeMark, _pointMark, _dirty, _slotOf,
                              _march.waiting, _march.passed);
}

} // namespace rigExec
