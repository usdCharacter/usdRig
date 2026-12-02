#ifndef RIGEXEC_MATH_PROPERTY_MATH_H
#define RIGEXEC_MATH_PROPERTY_MATH_H

#include "rigExecMath/propertyMathKernel.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"

#include <cstddef>

namespace rigExec {

template <class T>
using RigExecPropertyMathParams = RigExecPropertyMathKernelParams<T, RrVec2f>;

float RigExecEvaluateLinearKeys(const RrVec2f *keys, size_t keyCount, float x);

float RigExecEvaluateHermiteKeys(const RrVec2f *keys, const RrVec2f *tangents,
                                 size_t keyCount, float x);

bool RigExecValidateLinearKeys(const RrVec2f *keys, size_t keyCount);

float RigExecApplyFloatMath(float base,
                            const RigExecPropertyMathParams<float> &params);

RrVec3f RigExecApplyVec3fMath(const RrVec3f &base,
                              const RigExecPropertyMathParams<RrVec3f> &params);

bool RigExecApplyMatrixMath(const RrMat4d &base, RigExecPropertyOp op,
                            const RrMat4d &value, float weight,
                            RrMat4d *result);

} // namespace rigExec

#endif
