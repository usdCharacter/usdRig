// Which point answers which across a mirror plane.
#ifndef RIGEXEC_MATH_SCULPT_MIRROR_MAP_H
#define RIGEXEC_MATH_SCULPT_MIRROR_MAP_H

#include "rigExecMath/runtimeMath.h"

#include <cstddef>
#include <memory>
#include <vector>

namespace rigExec {

/// Built from rest points, where the mesh is symmetric, and then used on any
/// pose or shape of it. Partners are mutual: partner[partner[i]] is i.
struct RigExecSculptMirrorMap {
    using Ptr = std::shared_ptr<const RigExecSculptMirrorMap>;

    /// 0, 1 or 2: the axis the plane is perpendicular to.
    int axis = 0;
    /// Where the plane crosses the axis.
    float plane = 0.0f;
    /// Per point: its partner, itself on the seam, or -1 with none.
    std::vector<int> partner;
    size_t seamCount = 0;
    size_t unmatchedCount = 0;

    /// Pairs each of \p pointCount points with the closest
    /// free point within \p tolerance of its reflection. A point within
    /// \p tolerance of the plane is on the seam. A tolerance of zero or less
    /// uses 1e-4 of the bounding box diagonal. Null for a bad axis.
    static Ptr Build(const RrVec3f *restPoints, size_t pointCount, int axis = 0,
                     float plane = 0.0f, float tolerance = 0.0f);
};

} // namespace rigExec

#endif
