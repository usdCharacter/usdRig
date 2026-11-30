#ifndef RIGEXEC_API_GF_SINGLE_CHAIN_IK_H
#define RIGEXEC_API_GF_SINGLE_CHAIN_IK_H

#include "rigExec/api/gfMath.h"
#include "rigExecMath/singleChainIk.h"

#include <vector>

namespace rigExec {

inline std::vector<RigExecPointFrame>
RigExecSolveSingleChainIk(const std::vector<RigExecPointFrame> &currentFrames,
                          const RigExecPointFrame &effectorFrame,
                          const RigExecSingleChainIkParams &params = {})
{
    return RigExecToGf(RigExecSolveSingleChainIk(
        RigExecToRr(currentFrames), RigExecToRr(effectorFrame), params));
}

} // namespace rigExec

#endif
