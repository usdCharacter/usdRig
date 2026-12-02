// Runtime pose decomposition and frame blending; no USD dependencies.

#include "poseInternal.h"
#include "rigExecMath/dualQuatMath.h"
#include "rigExecMath/frameBlendKernel.h"
#include "rigExecMath/frameParamsKernel.h"
#include "rigExecMath/realMath.h"
#include <algorithm>
#include <limits>
#include <utility>

namespace rigExec {

using namespace runtimePoseDetail;

namespace runtimePoseDetail {

RrPointFrame _RrBlendFrames(const RrPointFrame &a, const RrPointFrame &b,
                            const std::array<RrVec3r, 4> &restPoints,
                            RigExecReal weight, bool logScale,
                            const std::array<RrVec3r, 4> *outRestPoints);

// RigExecBlendFrames (solvers.cpp), always shortest arc.
RrPointFrame
_RrBlendFrames(const RrPointFrame &a, const RrPointFrame &b,
               const std::array<RrVec3r, 4> &restPoints, RigExecReal weight,
               bool logScale, const std::array<RrVec3r, 4> *outRestPoints)
{
    return RigExecBlendFramesKernel<RrVec3f, RrVec3r>(a, b, restPoints, weight,
                                                      logScale, outRestPoints);
}

RrPointFrame
_RrTransformFrame(const RrPointFrame &frame, const RrMat4r &space)
{
    RrPointFrame out = frame;
    out.points[0] = space.Transform(frame.points[0]);
    for (size_t i = 1; i < 4; ++i) {
        out.points[i] = space.TransformDir(frame.points[i]);
    }
    return out;
}

} // namespace runtimePoseDetail

} // namespace rigExec
