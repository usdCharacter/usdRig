#include "rigExecMath/splineIk.h"

#include "rigExecMath/dualQuatMath.h"

namespace rigExec {

RigExecSplineIkRest
RigExecSplineIkMakeRest(const std::vector<RrPointFrame> &joints,
                        const RrPointFrame &rootControl,
                        const RrPointFrame &midControl,
                        const RrPointFrame &endControl,
                        const std::vector<double> &volumeWeights,
                        RigExecSplineIkRestLength restLength)
{
    RigExecSplineIkRest rest;
    RigExecSplineIkMakeRestKernel<RrVec3d>(
        joints, rootControl, midControl, endControl, volumeWeights,
        restLength == RigExecSplineIkRestLength::Chain, &rest);
    return rest;
}

bool
RigExecSplineIkPoseCvs(const RigExecSplineIkRest &rest,
                       const RigExecSplineIkControls &controls,
                       const RigExecSplineIkParams &params,
                       std::array<RrVec3d, 4> *cvs)
{
    return RigExecSplineIkPoseCvsKernel<RrVec3f, RrVec3d>(rest, controls,
                                                          params, cvs);
}

double
RigExecSplineIkTwistAboutAxis(const RrPointFrame &restFrame,
                              const RrPointFrame &posedFrame,
                              const RrVec3d &axis)
{
    return RigExecSplineIkTwistAboutAxisKernel<RrVec3f, RrVec3d>(
        restFrame, posedFrame, axis);
}

bool
RigExecSolveSplineIk(const RigExecSplineIkRest &rest,
                     const RigExecSplineIkControls &controls,
                     const RigExecSplineIkParams &params,
                     RigExecSplineIkResult *result)
{
    return RigExecSolveSplineIkKernel<RrVec3f, RrVec3d, RrPointFrame>(
        rest, controls, params, result);
}

} // namespace rigExec
