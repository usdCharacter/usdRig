#include "rigExecMath/dualQuat.h"
#include "rigExecMath/realMath.h"

#include <cstddef>

namespace rigExec {

RrDualQuat
RigExecDualQuatFromRotationTranslation(const RrQuatr &rotation,
                                       const RrVec3r &translation)
{
    return RigExecDualQuatFromRotationTranslationKernel<RrVec3f, RrVec3r>(
        rotation, translation);
}

RrDualQuat
RigExecDualQuatFromMatrix(const RrMat4r &matrix, bool *isRigid)
{
    return RigExecDualQuatFromMatrixKernel<RrVec3f, RrVec3r>(matrix, isRigid);
}

RrScaledDualQuat
RigExecScaledDualQuatFromMatrix(const RrMat4r &matrix)
{
    return RigExecScaledDualQuatFromMatrixKernel<RrVec3f, RrVec3r>(matrix);
}

RrMat4r
RigExecDualQuatToMatrix(const RrDualQuat &dq)
{
    return RigExecDualQuatToMatrixKernel(dq);
}

RrMat4r
RigExecScaledDualQuatToMatrix(const RrScaledDualQuat &sdq)
{
    return RigExecScaledDualQuatToMatrixKernel(sdq);
}

RrVec3r
RigExecDualQuatTranslation(const RrDualQuat &dq)
{
    return RigExecDualQuatTranslationKernel(dq);
}

bool
RigExecDualQuatIsUnit(const RrDualQuat &dq, RigExecReal tolerance)
{
    return RigExecDualQuatIsUnitKernel(dq, tolerance);
}

bool
RigExecDualQuatNormalize(RrDualQuat *dq)
{
    return RigExecDualQuatNormalizeKernel(dq);
}

bool
RigExecBlendDualQuats(const RrDualQuat *dqs, const RigExecReal *weights,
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
RigExecBlendScaledDualQuats(const RrScaledDualQuat *sdqs,
                            const RigExecReal *weights, size_t count,
                            RrScaledDualQuat *result)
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
                            const int *indices, const RigExecReal *weights,
                            size_t count, RrScaledDualQuat *result)
{
    return RigExecBlendScaledDualQuatsKernel(palette, paletteSize, indices,
                                             weights, count, result);
}

RrVec3r
RigExecDualQuatRotateVector(const RrDualQuat &dq, const RrVec3r &vector)
{
    return RigExecDualQuatRotateVectorKernel(dq, vector);
}

RrVec3r
RigExecDualQuatTransformPoint(const RrDualQuat &dq, const RrVec3r &point)
{
    return RigExecDualQuatTransformPointKernel(dq, point);
}

RrVec3r
RigExecScaledDualQuatTransformPoint(const RrScaledDualQuat &sdq,
                                    const RrVec3r &point)
{
    return RigExecScaledDualQuatTransformPointKernel(sdq, point);
}

} // namespace rigExec
