#ifndef RIGEXEC_MATH_DUAL_QUAT_H
#define RIGEXEC_MATH_DUAL_QUAT_H

#include "rigExecMath/dualQuatKernel.h"
#include "rigExecMath/dualQuatMath.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"

#include <cstddef>

namespace rigExec {

RrDualQuat RigExecDualQuatFromRotationTranslation(const RrQuatr &rotation,
                                                  const RrVec3r &translation);

RrDualQuat RigExecDualQuatFromMatrix(const RrMat4r &matrix,
                                     bool *isRigid = nullptr);

RrMat4r RigExecDualQuatToMatrix(const RrDualQuat &dq);

RrVec3r RigExecDualQuatTranslation(const RrDualQuat &dq);

bool RigExecDualQuatIsUnit(const RrDualQuat &dq,
                           RigExecReal tolerance = RigExecDualQuatEpsilon);

bool RigExecDualQuatNormalize(RrDualQuat *dq);

bool RigExecBlendDualQuats(const RrDualQuat *dqs, const RigExecReal *weights,
                           size_t count, RrDualQuat *result);

bool RigExecBlendDualQuats(const RrDualQuat *palette, size_t paletteSize,
                           const int *jointIndices, const float *jointWeights,
                           size_t count, RrDualQuat *result);

RrVec3r RigExecDualQuatRotateVector(const RrDualQuat &dq,
                                    const RrVec3r &vector);

RrVec3r RigExecDualQuatTransformPoint(const RrDualQuat &dq,
                                      const RrVec3r &point);

RrScaledDualQuat RigExecScaledDualQuatFromMatrix(const RrMat4r &matrix);

RrMat4r RigExecScaledDualQuatToMatrix(const RrScaledDualQuat &sdq);

bool RigExecBlendScaledDualQuats(const RrScaledDualQuat *sdqs,
                                 const RigExecReal *weights, size_t count,
                                 RrScaledDualQuat *result);

bool RigExecBlendScaledDualQuats(const RrScaledDualQuat *palette,
                                 size_t paletteSize, const int *indices,
                                 const RigExecReal *weights, size_t count,
                                 RrScaledDualQuat *result);

RrVec3r RigExecScaledDualQuatTransformPoint(const RrScaledDualQuat &sdq,
                                            const RrVec3r &point);

} // namespace rigExec

#endif
