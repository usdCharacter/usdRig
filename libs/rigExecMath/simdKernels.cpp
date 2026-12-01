#include "simdKernels.h"

#include "matrixKernel.h"
#include "skinKernel.h"
#include "solvers.h"

namespace rigExec {

void
RigExecNarrowSkinRows(const RrMat4d &transform, float *rows)
{
    RigExecNarrowSkinRowsKernel(transform, rows);
}

void
RigExecApplyWeightedMatrixSimd(const RrVec3f *in, RrVec3f *out,
                               const float *weights, size_t count,
                               const RrMat4d &transform)
{
    RigExecApplyWeightedMatrixSimdKernel<RrVec3f, RrVec3d>(in, out, weights,
                                                           count, transform);
}

void
RigExecApplyWeightedMatrixSimd(const RrVec3f *in, RrVec3f *out, float weight,
                               size_t count, const RrMat4d &transform)
{
    RigExecApplyWeightedMatrixSimdKernel<RrVec3f, RrVec3d>(in, out, weight,
                                                           count, transform);
}

void
RigExecApplyLinearBlendSkinSimd(const RrVec3f *in, RrVec3f *out,
                                const RrSkinLayout &layout, const float *rows)
{
    RigExecApplyLinearBlendSkinSimdKernel<RrVec3f, RrVec3d>(in, out, layout,
                                                            rows);
}

void
RigExecApplyLinearBlendSkinSimd(const RrVec3f *in, RrVec3f *out,
                                const RrSkinLayout &layout)
{
    RigExecApplyLinearBlendSkinSimd(in, out, layout, nullptr);
}

} // namespace rigExec
