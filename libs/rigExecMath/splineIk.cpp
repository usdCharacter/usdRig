#include "rigExecMath/realMath.h"
#include "rigExecMath/splineIk.h"

#include "rigExecMath/dualQuatMath.h"

namespace rigExec {

RigExecSplineIkRest
RigExecSplineIkMakeRest(const std::vector<RrPointFrame> &joints,
                        const RrPointFrame &rootControl,
                        const RrPointFrame &midControl,
                        const RrPointFrame &endControl,
                        const std::vector<RigExecReal> &volumeWeights,
                        RigExecSplineIkRestLength restLength)
{
    RigExecSplineIkRest rest;
    RigExecSplineIkMakeRestKernel<RrVec3r>(
        joints, rootControl, midControl, endControl, volumeWeights,
        restLength == RigExecSplineIkRestLength::Chain, &rest);
    return rest;
}

bool
RigExecSplineIkPoseCvs(const RigExecSplineIkRest &rest,
                       const RigExecSplineIkControls &controls,
                       const RigExecSplineIkParams &params,
                       std::array<RrVec3r, 4> *cvs)
{
    return RigExecSplineIkPoseCvsKernel<RrVec3f, RrVec3r>(rest, controls,
                                                          params, cvs);
}

RigExecReal
RigExecSplineIkTwistAboutAxis(const RrPointFrame &restFrame,
                              const RrPointFrame &posedFrame,
                              const RrVec3r &axis)
{
    return RigExecSplineIkTwistAboutAxisKernel<RrVec3f, RrVec3r>(
        restFrame, posedFrame, axis);
}

bool
RigExecSolveSplineIk(const RigExecSplineIkRest &rest,
                     const RigExecSplineIkControls &controls,
                     const RigExecSplineIkParams &params,
                     RigExecSplineIkResult *result)
{
    return RigExecSolveSplineIkKernel<RrVec3f, RrVec3r, RrPointFrame>(
        rest, controls, params, result);
}

} // namespace rigExec
