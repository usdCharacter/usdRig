// How much of its samples a shape adds at an evaluated pose.
#ifndef RIGEXEC_BLEND_SHARES_H
#define RIGEXEC_BLEND_SHARES_H

#include "rigExec/api/poseQuery.h"

namespace rigExec {

/// The number \p property has at the evaluated pose: the override that stands
/// on it, what the rig made of it, what its connection carries, or its own
/// value. False when it is no number.
bool RigExecEvaluatedNumber(const UsdStagePtr &stage,
                            const RigExecRigPose &result,
                            const RigExecSculptPose &pose, SdfPath property,
                            double *number);

/// The share of each sample of \p shape at \p weight, by the blend mover's
/// rule; the samples that have none are left out.
std::vector<RigExecFiringSample>
RigExecSampleShares(const UsdPrim &shape, float weight, UsdTimeCode time);

} // namespace rigExec

#endif // RIGEXEC_BLEND_SHARES_H
