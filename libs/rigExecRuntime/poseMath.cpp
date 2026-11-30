// Runtime pose decomposition and frame blending; no USD dependencies.

#include "poseInternal.h"
#include "rigExecMath/dualQuatMath.h"
#include "rigExecMath/frameBlendKernel.h"
#include "rigExecMath/frameParamsKernel.h"
#include <algorithm>
#include <limits>
#include <utility>

namespace rigExec {

using namespace runtimePoseDetail;

namespace runtimePoseDetail {

RrPointFrame _RrBlendFrames(const RrPointFrame &a, const RrPointFrame &b,
                            const std::array<RrVec3d, 4> &restPoints,
                            double weight, bool logScale,
                            const std::array<RrVec3d, 4> *outRestPoints);

// RigExecBlendFrames (solvers.cpp), always shortest arc.
RrPointFrame
_RrBlendFrames(const RrPointFrame &a, const RrPointFrame &b,
               const std::array<RrVec3d, 4> &restPoints, double weight,
               bool logScale, const std::array<RrVec3d, 4> *outRestPoints)
{
    return RigExecBlendFramesKernel<RrVec3f, RrVec3d>(a, b, restPoints, weight,
                                                      logScale, outRestPoints);
}

RrPointFrame
_RrTransformFrame(const RrPointFrame &frame, const RrMat4d &space)
{
    RrPointFrame out = frame;
    for (RrVec3d &p : out.points) {
        p = space.Transform(p);
    }
    return out;
}

} // namespace runtimePoseDetail

} // namespace rigExec
