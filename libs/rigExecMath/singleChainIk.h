#ifndef RIGEXEC_MATH_SINGLE_CHAIN_IK_H
#define RIGEXEC_MATH_SINGLE_CHAIN_IK_H

#include "rigExecMath/pointFrame.h"
#include "rigExecMath/runtimeMath.h"

#include <vector>

namespace rigExec {

enum class RigExecSingleChainIkMode {
    RotatePlane,
    SingleChain,
};

struct RigExecSingleChainIkParams {
    RigExecSingleChainIkMode mode = RigExecSingleChainIkMode::RotatePlane;

    RrVec3d pole{0.0, 1.0, 0.0};

    double twistDegrees = 0.0;

    double weight = 1.0;
    bool preserveJointOrientation = false;
    double stretch = 0.0;
};

std::vector<RrPointFrame>
RigExecSolveSingleChainIk(const std::vector<RrPointFrame> &currentFrames,
                          const RrPointFrame &effectorFrame,
                          const RigExecSingleChainIkParams &params = {});

} // namespace rigExec

#endif
