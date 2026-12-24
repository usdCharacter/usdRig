// Which point, and which skin influence, answers which across a mirror plane.
#ifndef RIGEXEC_MATH_SCULPT_MIRROR_MAP_H
#define RIGEXEC_MATH_SCULPT_MIRROR_MAP_H

#include "rigExecMath/runtimeMath.h"

#include <cstddef>
#include <memory>
#include <string>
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

    /// Pairs each of \p pointCount points with the closest free point within
    /// \p tolerance of its reflection. One that is itself the closest is on
    /// the seam. Points in one place pair in order. A tolerance of zero or
    /// less uses a thousandth of the bounding box diagonal. Null for a bad
    /// axis.
    static Ptr Build(const RrVec3f *restPoints, size_t pointCount, int axis = 0,
                     float plane = 0.0f, float tolerance = 0.0f);
    /// With the plane through the origin, or through the middle of the
    /// points when that pairs more of them.
    static Ptr BuildCentred(const RrVec3f *restPoints, size_t pointCount,
                            int axis = 0, float tolerance = 0.0f);
};

/// Which skin influence answers which. Partners are mutual.
struct RigExecInfluencePairs {
    /// Per influence: its partner, itself when central, or -1 with none.
    std::vector<int> partner;
    size_t centralCount = 0;
    size_t unmatchedCount = 0;
};

/// Pairs influences by where they rest, never two on one side. Of several
/// within the tolerance, a name decides that is the same but for l and r, L
/// and R, or left and right as parts of it, "arm_l_twist" and "arm_r_twist";
/// then the closest. What is still tied stays without a partner, and so does
/// one whose namesake rests elsewhere. \p names, one each or null, may be
/// whole joint paths. \p tolerance is a share of the diagonal of the
/// positions' bounding box, a thousandth for zero or less. False, with no
/// pairs, for a bad axis or plane.
bool RigExecPairInfluences(const RrVec3f *restPositions,
                           const std::string *names, size_t count,
                           RigExecInfluencePairs *pairs, int axis = 0,
                           float plane = 0.0f, float tolerance = 0.0f);

} // namespace rigExec

#endif
