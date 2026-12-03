#include "rigExecMath/realMath.h"
#include "simdKernels.h"

#include "matrixKernel.h"
#include "skinKernel.h"
#include "solvers.h"

namespace rigExec {

void
RigExecNarrowSkinRows(const RrMat4r &transform, float *rows)
{
    RigExecNarrowSkinRowsKernel(transform, rows);
}

void
RigExecApplyWeightedMatrixSimd(const RrVec3f *in, RrVec3f *out,
                               const float *weights, size_t count,
                               const RrMat4r &transform)
{
    RigExecApplyWeightedMatrixSimdKernel<RrVec3f, RrVec3r>(in, out, weights,
                                                           count, transform);
}

void
RigExecApplyWeightedMatrixSimd(const RrVec3f *in, RrVec3f *out, float weight,
                               size_t count, const RrMat4r &transform)
{
    RigExecApplyWeightedMatrixSimdKernel<RrVec3f, RrVec3r>(in, out, weight,
                                                           count, transform);
}

void
RigExecApplyLinearBlendSkinSimd(const RrVec3f *in, RrVec3f *out,
                                const RrSkinLayout &layout, const float *rows)
{
    RigExecApplyLinearBlendSkinSimdKernel<RrVec3f, RrVec3r>(in, out, layout,
                                                            rows);
}

void
RigExecApplyLinearBlendSkinSimd(const RrVec3f *in, RrVec3f *out,
                                const RrSkinLayout &layout)
{
    RigExecApplyLinearBlendSkinSimd(in, out, layout, nullptr);
}

} // namespace rigExec
