#ifndef RIGEXEC_API_GF_SPLINE_IK_H
#define RIGEXEC_API_GF_SPLINE_IK_H

#include "rigExec/api/gfMath.h"
#include "rigExecMath/splineIk.h"

#include <vector>

namespace rigExec {

inline RigExecSplineIkRest
RigExecSplineIkMakeRest(
    const std::vector<RigExecPointFrame> &joints,
    const RigExecPointFrame &rootControl, const RigExecPointFrame &midControl,
    const RigExecPointFrame &endControl,
    const std::vector<double> &volumeWeights = {},
    RigExecSplineIkRestLength restLength = RigExecSplineIkRestLength::Curve)
{
    return RigExecSplineIkMakeRest(
        RigExecToRr(joints), RigExecToRr(rootControl), RigExecToRr(midControl),
        RigExecToRr(endControl), volumeWeights, restLength);
}

} // namespace rigExec

#endif
