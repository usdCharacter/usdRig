// Meshes and small helpers the brush tests and the brush bench share.
#ifndef RIGEXEC_TESTS_SCULPT_MESHES_H
#define RIGEXEC_TESTS_SCULPT_MESHES_H

#include "rigExecMath/rangeRunner.h"
#include "rigExecMath/sculptBrush.h"
#include "rigExecMath/sculptTopology.h"

#include <atomic>
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <utility>
#include <vector>

namespace rigExecSculptMeshes {

using rigExec::RigExecSculptSample;
using rigExec::RigExecSculptTopology;
using rigExec::RrVec3f;

struct Mesh {
    std::vector<RrVec3f> points;
    std::vector<int> counts, indices;

    void Face(std::initializer_list<int> corners)
    {
        counts.push_back(int(corners.size()));
        indices.insert(indices.end(), corners);
    }
    RigExecSculptTopology::Ptr
    Topology(const rigExec::RigExecRangeRunner *ranges = nullptr) const
    {
        return RigExecSculptTopology::Create(
            points.size(), counts.data(), counts.size(), indices.data(),
            indices.size(), nullptr, false, ranges);
    }
};

/// A square of \p side by \p side points over [-1, 1], facing +z, at
/// height(x, y).
template <class Height>
Mesh
MakeGrid(int side, const Height &height)
{
    Mesh mesh;
    for (int j = 0; j < side; ++j)
        for (int i = 0; i < side; ++i) {
            // Symmetric to the last bit about the middle column.
            const float x = float(2 * i - (side - 1)) / float(side - 1);
            const float y = float(2 * j - (side - 1)) / float(side - 1);
            mesh.points.push_back(RrVec3f(x, y, height(x, y)));
        }
    for (int j = 0; j + 1 < side; ++j)
        for (int i = 0; i + 1 < side; ++i) {
            const int p = j * side + i;
            mesh.Face({p, p + 1, p + 1 + side, p + side});
        }
    return mesh;
}
inline Mesh
MakeGrid(int side)
{
    return MakeGrid(side, [](float, float) { return 0.0f; });
}

/// A cube's faces of \p side by \p side quads each, pushed onto the unit
/// sphere: closed, even, and symmetric about each axis to the last bit.
inline Mesh
MakeSphere(int side)
{
    Mesh mesh;
    const int n = side + 1;
    // The lattice's shell: two whole slabs, and the rim of those between.
    const size_t slab = size_t(n) * size_t(n);
    std::vector<int> low(slab, -1), high(slab, -1);
    std::vector<int> rim(size_t(n) * size_t(4 * side), -1);
    const auto rimSlot = [&](int x, int y) {
        if (y == 0)
            return x;
        if (x == side)
            return side + y;
        if (y == side)
            return 3 * side - x;
        return 4 * side - y;
    };
    const auto id = [&](int x, int y, int z) {
        int *slot;
        if (z == 0)
            slot = &low[size_t(y) * size_t(n) + size_t(x)];
        else if (z == side)
            slot = &high[size_t(y) * size_t(n) + size_t(x)];
        else
            slot = &rim[size_t(z) * size_t(4 * side) + size_t(rimSlot(x, y))];
        if (*slot < 0) {
            *slot = int(mesh.points.size());
            const auto place = [&](int k) {
                const float t = float(2 * k - side) / float(side);
                return std::tan(t * 0.785398163f);
            };
            const RrVec3f p(place(x), place(y), place(z));
            mesh.points.push_back(p / p.GetLength());
        }
        return *slot;
    };
    for (int a = 0; a < side; ++a)
        for (int b = 0; b < side; ++b) {
            mesh.Face({id(b, a, side), id(b + 1, a, side),
                       id(b + 1, a + 1, side), id(b, a + 1, side)});
            mesh.Face({id(b, a, 0), id(b, a + 1, 0), id(b + 1, a + 1, 0),
                       id(b + 1, a, 0)});
            mesh.Face({id(side, a, b), id(side, a + 1, b),
                       id(side, a + 1, b + 1), id(side, a, b + 1)});
            mesh.Face({id(0, a, b), id(0, a, b + 1), id(0, a + 1, b + 1),
                       id(0, a + 1, b)});
            mesh.Face({id(a, side, b), id(a, side, b + 1),
                       id(a + 1, side, b + 1), id(a + 1, side, b)});
            mesh.Face({id(a, 0, b), id(a + 1, 0, b), id(a + 1, 0, b + 1),
                       id(a, 0, b + 1)});
        }
    return mesh;
}

/// A fixed pseudo-random number in [-1, 1].
inline float
Noise(int i)
{
    uint32_t h = uint32_t(i) * 2654435761u;
    h ^= h >> 15;
    h *= 2246822519u;
    h ^= h >> 13;
    return float(h % 200001u) / 100000.0f - 1.0f;
}

/// \p ranges, counting in \p splits the loops that really are divided.
inline rigExec::RigExecRangeRunner
CountSplits(rigExec::RigExecRangeRunner ranges, std::atomic<size_t> *splits)
{
    return [ranges = std::move(ranges),
            splits](size_t count, size_t grain,
                    const rigExec::RigExecRangeBody &body) {
        *splits += count > 2 * grain ? 1 : 0;
        ranges(count, grain, body);
    };
}

/// A stroke over the sphere from \p from to \p to, \p count samples.
inline std::vector<RigExecSculptSample>
StrokeOnSphere(RrVec3f from, RrVec3f to, int count)
{
    std::vector<RigExecSculptSample> samples;
    for (int i = 0; i < count; ++i) {
        const float t = count > 1 ? float(i) / float(count - 1) : 0.0f;
        RrVec3f p = from * (1.0f - t) + to * t;
        p = p / p.GetLength();
        RigExecSculptSample s;
        s.position = p;
        s.normal = p;
        s.view = -p;
        s.time = 0.01 * double(i);
        s.amount = 0.5f * t;
        samples.push_back(s);
    }
    return samples;
}

/// A straight stroke over the grid.
inline std::vector<RigExecSculptSample>
StrokeOnGrid(RrVec3f from, RrVec3f to, int count)
{
    std::vector<RigExecSculptSample> samples;
    for (int i = 0; i < count; ++i) {
        const float t = count > 1 ? float(i) / float(count - 1) : 0.0f;
        RigExecSculptSample s;
        s.position = from * (1.0f - t) + to * t;
        s.normal = RrVec3f(0, 0, 1);
        s.view = RrVec3f(0, 0, -1);
        s.time = double(t);
        s.amount = 0.5f * t;
        samples.push_back(s);
    }
    return samples;
}

template <class T>
bool
SameBits(const std::vector<T> &a, const std::vector<T> &b)
{
    return a.size() == b.size() &&
           (a.empty() ||
            std::memcmp(a.data(), b.data(), a.size() * sizeof(T)) == 0);
}

} // namespace rigExecSculptMeshes

#endif
