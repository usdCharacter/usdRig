#ifndef RIGEXEC_MATH_DUAL_QUAT_H
#define RIGEXEC_MATH_DUAL_QUAT_H

#include "rigExecMath/dualQuatKernel.h"
#include "rigExecMath/dualQuatMath.h"
#include "rigExecMath/runtimeMath.h"

#include <cstddef>

namespace rigExec {

RrDualQuat RigExecDualQuatFromRotationTranslation(const RrQuatd &rotation,
                                                  const RrVec3d &translation);

RrDualQuat RigExecDualQuatFromMatrix(const RrMat4d &matrix,
                                     bool *isRigid = nullptr);

RrMat4d RigExecDualQuatToMatrix(const RrDualQuat &dq);

RrVec3d RigExecDualQuatTranslation(const RrDualQuat &dq);

bool RigExecDualQuatIsUnit(const RrDualQuat &dq,
                           double tolerance = RigExecDualQuatEpsilon);

bool RigExecDualQuatNormalize(RrDualQuat *dq);

bool RigExecBlendDualQuats(const RrDualQuat *dqs, const double *weights,
                           size_t count, RrDualQuat *result);

bool RigExecBlendDualQuats(const RrDualQuat *palette, size_t paletteSize,
                           const int *jointIndices, const float *jointWeights,
                           size_t count, RrDualQuat *result);

RrVec3d RigExecDualQuatRotateVector(const RrDualQuat &dq,
                                    const RrVec3d &vector);

RrVec3d RigExecDualQuatTransformPoint(const RrDualQuat &dq,
                                      const RrVec3d &point);

RrScaledDualQuat RigExecScaledDualQuatFromMatrix(const RrMat4d &matrix);

RrMat4d RigExecScaledDualQuatToMatrix(const RrScaledDualQuat &sdq);

bool RigExecBlendScaledDualQuats(const RrScaledDualQuat *sdqs,
                                 const double *weights, size_t count,
                                 RrScaledDualQuat *result);

bool RigExecBlendScaledDualQuats(const RrScaledDualQuat *palette,
                                 size_t paletteSize, const int *indices,
                                 const double *weights, size_t count,
                                 RrScaledDualQuat *result);

RrVec3d RigExecScaledDualQuatTransformPoint(const RrScaledDualQuat &sdq,
                                            const RrVec3d &point);

} // namespace rigExec

#endif
