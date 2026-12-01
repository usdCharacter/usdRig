#ifndef RIGEXEC_MATH_SINGLE_CHAIN_IK_H
#define RIGEXEC_MATH_SINGLE_CHAIN_IK_H

#include "rigExecMath/pointFrame.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"

#include <vector>

namespace rigExec {

enum class RigExecSingleChainIkMode {
    RotatePlane,
    SingleChain,
};

struct RigExecSingleChainIkParams {
    RigExecSingleChainIkMode mode = RigExecSingleChainIkMode::RotatePlane;

    RrVec3r pole{0.0, 1.0, 0.0};

    RigExecReal twistDegrees = 0.0;

    RigExecReal weight = 1.0;
    bool preserveJointOrientation = false;
    RigExecReal stretch = 0.0;
};

std::vector<RrPointFrame>
RigExecSolveSingleChainIk(const std::vector<RrPointFrame> &currentFrames,
                          const RrPointFrame &effectorFrame,
                          const RigExecSingleChainIkParams &params = {});

} // namespace rigExec

#endif
