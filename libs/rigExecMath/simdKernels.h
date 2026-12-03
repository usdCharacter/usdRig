// RigExec CPU SIMD kernels.
// Direct SIMD over the stock contiguous element storage; scalar reference
// kernels remain the correctness baseline and SIMD is accepted only under
// output parity (bulk float points within 1e-6 x character
// scale).
#ifndef RIGEXEC_MATH_SIMD_KERNELS_H
#define RIGEXEC_MATH_SIMD_KERNELS_H

#include "rigExecMath/realMath.h"
#include "rigExecMath/runtimeMath.h"
#include "rigExecMath/solverTypes.h"

#include <cstddef>

namespace rigExec {

void RigExecApplyWeightedMatrixSimd(const RrVec3f *in, RrVec3f *out,
                                    const float *weights, size_t count,
                                    const RrMat4r &transform);

void RigExecApplyWeightedMatrixSimd(const RrVec3f *in, RrVec3f *out,
                                    float weight, size_t count,
                                    const RrMat4r &transform);

void RigExecApplyLinearBlendSkinSimd(const RrVec3f *in, RrVec3f *out,
                                     const RrSkinLayout &layout);

void RigExecApplyLinearBlendSkinSimd(const RrVec3f *in, RrVec3f *out,
                                     const RrSkinLayout &layout,
                                     const float *rows);

void RigExecNarrowSkinRows(const RrMat4r &transform, float *rows);

inline constexpr size_t RigExecSkinRowStride = 16;

} // namespace rigExec

#endif
