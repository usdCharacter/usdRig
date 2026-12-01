// The space switch's matrix primitives on Rr types, shared by the runtime's
// pose steps and the switch and match ops.
#ifndef RIGEXEC_RUNTIME_SPACE_SWITCH_MATH_H
#define RIGEXEC_RUNTIME_SPACE_SWITCH_MATH_H

#include "rigExecMath/realMath.h"
#include "rigExecMath/switchMathKernel.h"
#include "rigExecMath/runtimeMath.h"

namespace rigExec {

struct RrSlerpOp {
    RrQuatr operator()(RigExecReal alpha, const RrQuatr &q0,
                       const RrQuatr &q1) const
    {
        return RrSlerp(alpha, q0, q1);
    }
};

using RrSpaceSwitchMath =
    RigExecSpaceSwitchMathT<RrMat3r, RrVec3r, RrMat4r, RrSlerpOp>;

} // namespace rigExec

#endif // RIGEXEC_RUNTIME_SPACE_SWITCH_MATH_H
