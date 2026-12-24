// The connectivity sculpting and weight brushes walk, built once per mesh
// topology and shared by every surface and stroke over it.
#ifndef RIGEXEC_MATH_SCULPT_TOPOLOGY_H
#define RIGEXEC_MATH_SCULPT_TOPOLOGY_H

#include "rigExecMath/borrowedSpan.h"
#include "rigExecMath/rangeRunner.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rigExec {

/// Immutable mesh connectivity: triangles, quads and n-gons, open or closed,
/// with loose points allowed. Every list is a compressed row table: row i of
/// a table is items[start[i]] up to items[start[i + 1]].
class RigExecSculptTopology {
public:
    using Ptr = std::shared_ptr<const RigExecSculptTopology>;

    /// Point flags.
    enum Flag : uint8_t {
        /// On an edge that one face uses.
        Boundary = 1,
        /// On an edge that more than two faces use.
        NonManifold = 2,
    };

    /// Builds the connectivity, or returns null and sets \p error when a
    /// count is negative, the counts do not add up to \p indexCount, or an
    /// index names no point. A face of fewer than three corners keeps its
    /// number and connects nothing. The arrays are copied. \p leftHanded is
    /// UsdGeomMesh's orientation: normals then point the other way round.
    static Ptr Create(size_t pointCount, const int *faceCounts,
                      size_t faceCount, const int *faceIndices,
                      size_t indexCount, std::string *error = nullptr,
                      bool leftHanded = false,
                      const RigExecRangeRunner *ranges = nullptr);

    size_t PointCount() const
    {
        return _flags.size();
    }
    size_t FaceCount() const
    {
        return _faceStart.size() - 1;
    }
    /// Points sharing an edge with \p point, ascending, without repeats.
    RigExecBorrowedSpan<int> Neighbors(int point) const
    {
        return _Row(_neighborStart, _neighbors, point);
    }
    /// Faces using \p point, ascending.
    RigExecBorrowedSpan<int> Faces(int point) const
    {
        return _Row(_pointFaceStart, _pointFaces, point);
    }
    /// The corners of \p face; empty for a face of fewer than three.
    RigExecBorrowedSpan<int> Corners(int face) const
    {
        const RigExecBorrowedSpan<int> row = _Row(_faceStart, _corners, face);
        return row.size() < 3 ? RigExecBorrowedSpan<int>() : row;
    }
    /// Whether exactly one face uses the edge between \p a and \p b.
    bool IsBoundaryEdge(int a, int b) const;
    bool IsLeftHanded() const
    {
        return _leftHanded;
    }
    /// The heap memory held.
    size_t Bytes() const;
    uint8_t Flags(int point) const
    {
        return _flags[size_t(point)];
    }
    bool IsBoundary(int point) const
    {
        return (Flags(point) & Boundary) != 0;
    }

private:
    /// Only Create makes one.
    struct _FactoryTag {
        explicit _FactoryTag(int)
        {
        }
    };

public:
    explicit RigExecSculptTopology(_FactoryTag)
    {
    }

private:
    template <class T>
    static RigExecBorrowedSpan<T> _Row(const std::vector<uint32_t> &start,
                                       const std::vector<T> &items, int i)
    {
        const uint32_t begin = start[size_t(i)];
        return {items.data() + begin, start[size_t(i) + 1] - begin};
    }

    std::vector<uint32_t> _faceStart{0}, _pointFaceStart, _neighborStart;
    std::vector<int> _corners, _pointFaces, _neighbors;
    std::vector<uint8_t> _flags;
    bool _leftHanded = false;
};

} // namespace rigExec

#endif
