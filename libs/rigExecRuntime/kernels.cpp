// rigExecRuntime shared kernels (M2 framework).
// Bit-identical ports of the point-frame kernels every family reads,
// from libs/rigExecMath/pointFrame.cpp, libs/rigExec/internal/frameExtraction.h
// and libs/rigExec/solverKernels.cpp. Gf -> Rr, algorithm untouched.
#include "rigExecRuntime/store.h"

#include "rigExecMath/dualQuatMath.h"
#include "rigExecRuntime/rbfSolver.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/switchMathKernel.h"

#include <algorithm>
#include <cmath>

namespace rigExec {

RrPointFrame
RrFrameFromMatrix(const RrMat4r &m)
{
    RrPointFrame frame;
    frame.flags = RigExecMatrixLandmarksT(m, &frame.points)
                      ? RrPointFrameValid
                      : RrPointFrameDegenerate;
    return frame;
}

bool
RrPointsToMatrix(const std::array<RrVec3r, 4> &restPoints,
                 const std::array<RrVec3r, 4> &posePoints, RrMat4r *matrix)
{
    return RrDualQuatPointsToMatrix(restPoints, posePoints, matrix);
}

bool
RrPointsToMatrix(const std::array<RrVec3r, 4> &restPoints,
                 const RrPointFrame &frame, RrMat4r *matrix)
{
    return RrPointsToMatrix(restPoints, frame.points, matrix);
}

RrPointFrame
RrMatrixToPoints(const std::array<RrVec3r, 4> &restPoints,
                 const RrMat4r &matrix)
{
    RrPointFrame frame;
    bool reflected = false, degenerate = false;
    frame.points = RigExecMatrixToPointsT<RrMat3r>(restPoints, matrix,
                                                   &reflected, &degenerate);
    frame.flags = RrPointFrameValid;
    if (reflected)
        frame.flags |= RrPointFrameReflected;
    if (degenerate)
        frame.flags |= RrPointFrameDegenerate;
    return frame;
}

RrMat4r
RrElementOutSpace(const RrPointFrameArray *source, size_t index)
{
    RrMat4r m;
    m.SetIdentity();
    if (!source || index >= source->frames.size() ||
        !source->frames[index].IsValid()) {
        return m;
    }
    return RigExecElementOutSpaceT<RrMat4r, RrVec4r>(
        source->frames[index].points,
        index < source->rests.size() ? &source->rests[index] : nullptr);
}

RrPointFrame
RrExtractElementFrame(const RrPointFrameArray *source, size_t index)
{
    if (source && index < source->frames.size()) {
        const RrPointFrame &f = source->frames[index];
        if (f.IsValid() && !f.IsDegenerate()) {
            return RrFrameFromMatrix(RrElementOutSpace(source, index));
        }
    }
    RrPointFrame degenerate;
    degenerate.flags = RrPointFrameDegenerate;
    return degenerate;
}

} // namespace rigExec
