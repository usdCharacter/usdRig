#include "rigExecMath/dualQuat.h"

#include <cstddef>

namespace rigExec {

RrDualQuat
RigExecDualQuatFromRotationTranslation(const RrQuatd &rotation,
                                       const RrVec3d &translation)
{
    return RigExecDualQuatFromRotationTranslationKernel<RrVec3f, RrVec3d>(
        rotation, translation);
}

RrDualQuat
RigExecDualQuatFromMatrix(const RrMat4d &matrix, bool *isRigid)
{
    return RigExecDualQuatFromMatrixKernel<RrVec3f, RrVec3d>(matrix, isRigid);
}

RrScaledDualQuat
RigExecScaledDualQuatFromMatrix(const RrMat4d &matrix)
{
    return RigExecScaledDualQuatFromMatrixKernel<RrVec3f, RrVec3d>(matrix);
}

RrMat4d
RigExecDualQuatToMatrix(const RrDualQuat &dq)
{
    return RigExecDualQuatToMatrixKernel(dq);
}

RrMat4d
RigExecScaledDualQuatToMatrix(const RrScaledDualQuat &sdq)
{
    return RigExecScaledDualQuatToMatrixKernel(sdq);
}

RrVec3d
RigExecDualQuatTranslation(const RrDualQuat &dq)
{
    return RigExecDualQuatTranslationKernel(dq);
}

bool
RigExecDualQuatIsUnit(const RrDualQuat &dq, double tolerance)
{
    return RigExecDualQuatIsUnitKernel(dq, tolerance);
}

bool
RigExecDualQuatNormalize(RrDualQuat *dq)
{
    return RigExecDualQuatNormalizeKernel(dq);
}

bool
RigExecBlendDualQuats(const RrDualQuat *dqs, const double *weights,
                      size_t count, RrDualQuat *result)
{
    if (count > 0 && (!dqs || !weights)) {
        *result = RrDualQuat();
        return false;
    }
    return RigExecBlendDualQuatsKernel(
        count, [dqs](size_t i) { return &dqs[i]; },
        [weights](size_t i) { return weights[i]; }, result);
}

bool
RigExecBlendDualQuats(const RrDualQuat *palette, size_t paletteSize,
                      const int *jointIndices, const float *jointWeights,
                      size_t count, RrDualQuat *result)
{
    return RigExecBlendDualQuatsKernel(palette, paletteSize, jointIndices,
                                       jointWeights, count, result);
}

bool
RigExecBlendScaledDualQuats(const RrScaledDualQuat *sdqs, const double *weights,
                            size_t count, RrScaledDualQuat *result)
{
    if (count > 0 && (!sdqs || !weights)) {
        *result = RrScaledDualQuat();
        return false;
    }
    return RigExecBlendScaledDualQuatsKernel(
        count, [sdqs](size_t i) { return &sdqs[i]; },
        [weights](size_t i) { return weights[i]; }, result);
}

bool
RigExecBlendScaledDualQuats(const RrScaledDualQuat *palette, size_t paletteSize,
                            const int *indices, const double *weights,
                            size_t count, RrScaledDualQuat *result)
{
    return RigExecBlendScaledDualQuatsKernel(palette, paletteSize, indices,
                                             weights, count, result);
}

RrVec3d
RigExecDualQuatRotateVector(const RrDualQuat &dq, const RrVec3d &vector)
{
    return RigExecDualQuatRotateVectorKernel(dq, vector);
}

RrVec3d
RigExecDualQuatTransformPoint(const RrDualQuat &dq, const RrVec3d &point)
{
    return RigExecDualQuatTransformPointKernel(dq, point);
}

RrVec3d
RigExecScaledDualQuatTransformPoint(const RrScaledDualQuat &sdq,
                                    const RrVec3d &point)
{
    return RigExecScaledDualQuatTransformPointKernel(sdq, point);
}

} // namespace rigExec
