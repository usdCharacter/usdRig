#include "rigExecMath/propertyMath.h"
#include "rigExecMath/realMath.h"

namespace rigExec {

float
RigExecEvaluateLinearKeys(const RrVec2f *keys, size_t keyCount, float x)
{
    return RigExecEvaluateLinearKeysKernel(keys, keyCount, x);
}

float
RigExecEvaluateHermiteKeys(const RrVec2f *keys, const RrVec2f *tangents,
                           size_t keyCount, float x)
{
    return RigExecEvaluateHermiteKeysKernel(keys, tangents, keyCount, x);
}

bool
RigExecValidateLinearKeys(const RrVec2f *keys, size_t keyCount)
{
    return RigExecValidateLinearKeysKernel(keys, keyCount);
}

float
RigExecApplyFloatMath(float base,
                      const RigExecPropertyMathParams<float> &params)
{
    return RigExecApplyFloatMathKernel(base, params);
}

RrVec3f
RigExecApplyVec3fMath(const RrVec3f &base,
                      const RigExecPropertyMathParams<RrVec3f> &params)
{
    return RigExecApplyVec3fMathKernel(base, params);
}

bool
RigExecApplyMatrixMath(const RrMat4d &base, RigExecPropertyOp op,
                       const RrMat4d &value, float weight, RrMat4d *result)
{
    return RigExecApplyMatrixMathKernel(base, op, value, weight, result);
}

} // namespace rigExec
