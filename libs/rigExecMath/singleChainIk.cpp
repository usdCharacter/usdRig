#include "rigExecMath/realMath.h"
#include "rigExecMath/singleChainIk.h"

#include "rigExecMath/dualQuatMath.h"
#include "rigExecMath/singleChainIkKernel.h"

namespace rigExec {

std::vector<RrPointFrame>
RigExecSolveSingleChainIk(const std::vector<RrPointFrame> &currentFrames,
                          const RrPointFrame &effectorFrame,
                          const RigExecSingleChainIkParams &params)
{
    RigExecSingleChainIkKernelParams<RrVec3r> p;
    p.mode = int(params.mode);
    p.pole = params.pole;
    p.twistDegrees = params.twistDegrees;
    p.weight = params.weight;
    p.preserveJointOrientation = params.preserveJointOrientation;
    p.stretch = params.stretch;
    return RigExecSolveSingleChainIkKernel<RrVec3f, RrVec3r>(currentFrames,
                                                             effectorFrame, p);
}

} // namespace rigExec
