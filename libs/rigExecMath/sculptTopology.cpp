#include "rigExecMath/sculptTopology.h"

#include <algorithm>
#include <limits>
#include <numeric>

namespace rigExec {

RigExecSculptTopology::Ptr
RigExecSculptTopology::Create(size_t pointCount, const int *faceCounts,
                              size_t faceCount, const int *faceIndices,
                              size_t indexCount, std::string *error,
                              bool leftHanded, const RigExecRangeRunner *ranges)
{
    const auto fail = [error](const char *why) {
        if (error)
            *error = why;
        return Ptr();
    };
    constexpr size_t most = size_t(std::numeric_limits<int>::max()) / 2;
    if (pointCount > most || indexCount > most || faceCount > most)
        return fail("the mesh has too many points or corners");
    if ((faceCount && !faceCounts) || (indexCount && !faceIndices))
        return fail("the topology arrays are missing");
    auto made = std::make_shared<RigExecSculptTopology>(_FactoryTag(0));
    RigExecSculptTopology &t = *made;
    t._leftHanded = leftHanded;
    t._faceStart.resize(faceCount + 1);
    size_t corners = 0;
    for (size_t f = 0; f < faceCount; ++f) {
        if (faceCounts[f] < 0)
            return fail("a face has a negative corner count");
        corners += size_t(faceCounts[f]);
        if (corners > indexCount)
            return fail("the face counts name more corners than there are");
        t._faceStart[f + 1] = uint32_t(corners);
    }
    if (corners != indexCount)
        return fail("the face counts name fewer corners than there are");
    for (size_t c = 0; c < indexCount; ++c)
        if (faceIndices[c] < 0 || size_t(faceIndices[c]) >= pointCount)
            return fail("a face names a point that does not exist");
    t._corners.assign(faceIndices, faceIndices + indexCount);
    t._flags.assign(pointCount, 0);

    // Each point's faces, a face that repeats a corner counted once.
    const auto eachUse = [&t, faceCount](auto &&use) {
        for (size_t f = 0; f < faceCount; ++f) {
            const RigExecBorrowedSpan<int> row = t.Corners(int(f));
            for (size_t k = 0; k < row.size(); ++k)
                if (std::find(row.begin(), row.begin() + k, row[k]) ==
                    row.begin() + k)
                    use(size_t(row[k]), int(f));
        }
    };
    t._pointFaceStart.assign(pointCount + 1, 0);
    eachUse([&t](size_t point, int) { ++t._pointFaceStart[point + 1]; });
    std::partial_sum(t._pointFaceStart.begin(), t._pointFaceStart.end(),
                     t._pointFaceStart.begin());
    t._pointFaces.resize(t._pointFaceStart.back());
    std::vector<uint32_t> next(t._pointFaceStart.begin(),
                               t._pointFaceStart.end() - 1);
    eachUse([&t, &next](size_t point, int face) {
        t._pointFaces[next[point]++] = face;
    });

    // The two edges at each corner, gathered per point into room for all of
    // them, then packed.
    std::vector<uint32_t> room(pointCount + 1, 0);
    for (size_t c = 0; c < indexCount; ++c)
        room[size_t(faceIndices[c]) + 1] += 2;
    std::partial_sum(room.begin(), room.end(), room.begin());
    std::vector<int> ends(room.back());
    t._neighborStart.assign(pointCount + 1, 0);
    RigExecRunRanges(ranges, pointCount, 4096, [&](size_t begin, size_t end) {
        for (size_t p = begin; p < end; ++p) {
            int *const ring = ends.data() + room[p];
            size_t count = 0;
            for (int face : t.Faces(int(p))) {
                const RigExecBorrowedSpan<int> row = t.Corners(face);
                const size_t n = row.size();
                for (size_t k = 0; k < n; ++k) {
                    if (row[k] != int(p))
                        continue;
                    ring[count++] = row[k ? k - 1 : n - 1];
                    ring[count++] = row[k + 1 < n ? k + 1 : 0];
                }
            }
            std::sort(ring, ring + count);
            size_t kept = 0;
            for (size_t i = 0; i < count;) {
                size_t j = i + 1;
                while (j < count && ring[j] == ring[i])
                    ++j;
                if (ring[i] != int(p)) {
                    if (j - i == 1)
                        t._flags[p] |= Boundary;
                    else if (j - i > 2)
                        t._flags[p] |= NonManifold;
                    ring[kept++] = ring[i];
                }
                i = j;
            }
            t._neighborStart[p + 1] = uint32_t(kept);
        }
    });
    std::partial_sum(t._neighborStart.begin(), t._neighborStart.end(),
                     t._neighborStart.begin());
    t._neighbors.resize(t._neighborStart.back());
    RigExecRunRanges(ranges, pointCount, 4096, [&](size_t begin, size_t end) {
        for (size_t p = begin; p < end; ++p)
            std::copy_n(ends.begin() + room[p],
                        t._neighborStart[p + 1] - t._neighborStart[p],
                        t._neighbors.begin() + t._neighborStart[p]);
    });
    return made;
}

bool
RigExecSculptTopology::IsBoundaryEdge(int a, int b) const
{
    int uses = 0;
    for (int face : Faces(a)) {
        const RigExecBorrowedSpan<int> row = Corners(face);
        const size_t n = row.size();
        for (size_t k = 0; k < n; ++k)
            if (row[k] == a)
                uses += int(row[k ? k - 1 : n - 1] == b) +
                        int(row[k + 1 < n ? k + 1 : 0] == b);
    }
    return uses == 1;
}

size_t
RigExecSculptTopology::Bytes() const
{
    return sizeof(uint32_t) *
               (_faceStart.capacity() + _pointFaceStart.capacity() +
                _neighborStart.capacity()) +
           sizeof(int) * (_corners.capacity() + _pointFaces.capacity() +
                          _neighbors.capacity()) +
           _flags.capacity();
}

} // namespace rigExec
