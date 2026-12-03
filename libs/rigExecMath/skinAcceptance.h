#ifndef RIGEXEC_MATH_SKIN_ACCEPTANCE_H
#define RIGEXEC_MATH_SKIN_ACCEPTANCE_H

#include "dualQuatKernel.h"
#include "rigExecMath/epsilons.h"
#include "rigExecMath/real.h"
#include "rigExecMath/realConvert.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace rigExec {

template <class Layout>
void
RigExecGatherDualQuatInfluences(const Layout &layout, size_t point,
                                std::vector<int> *indices,
                                std::vector<RigExecReal> *weights)
{
    RigExecGatherDualQuatInfluencesKernel(layout, point, indices, weights);
}

// Conservative certificate, not a change to the kernel's refusal threshold.
// Hemisphere correction bounds the real sum below by pivot - negative complement.
template <class Layout>
bool
RigExecDualQuatWeightsSafe(const Layout &layout)
{
    if (!layout.elementSize || layout.elementSize > 4096)
        return false;
    for (size_t point = 0; point < layout.pointCount; ++point) {
        RigExecReal total = 0, pivot = 0;
        for (size_t k = 0; k < layout.elementSize; ++k) {
            const RigExecReal weight = layout.Weight(point, k);
            if (!(weight >= 0) || !std::isfinite(weight))
                return false;
            total += weight;
            pivot = std::max(pivot, weight);
        }
        if (total == 0)
            continue;
        const RigExecReal absolute = total + std::abs(RigExecReal(1.0) - total);
        if (absolute > RigExecReal(1e6) ||
            !(pivot - std::max(RigExecReal(0.0), total - RigExecReal(1.0)) >
              RigExecReal(1e-6) * std::max(RigExecReal(1.0), absolute)))
            return false;
    }
    return true;
}

// The certificate allows rounding error and excludes arithmetic overflow;
// palettes outside these bounds use the exact blend predicates instead.
template <class Palette>
bool
RigExecDualQuatPaletteSafe(const Palette *palette, size_t count)
{
    for (size_t i = 0; i < count; ++i) {
        const auto &entry = palette[i];
        const RigExecReal norm = RigExecToReal(entry.rigid.real.GetLength());
        if (!(norm >= 1.0 - kRigExecUnitNormTolerance &&
              norm <= 1.0 + kRigExecUnitNormTolerance))
            return false;
        const auto &dual = entry.rigid.dual;
        if (!(std::abs(dual.GetReal()) <= 1e100))
            return false;
        for (int j = 0; j < 3; ++j) {
            if (!(std::abs(dual.GetImaginary()[j]) <= 1e100))
                return false;
            for (int k = 0; k < 3; ++k) {
                if (!(std::abs(entry.stretch[j][k]) <= 1e100))
                    return false;
            }
        }
    }
    return true;
}

template <class Layout, class Blend>
bool
RigExecDualQuatBlendsAccept(const Layout &layout, Blend blend)
{
    std::vector<int> indices;
    std::vector<RigExecReal> weights;
    indices.reserve(layout.elementSize + 1);
    weights.reserve(layout.elementSize + 1);
    for (size_t point = 0; point < layout.pointCount; ++point) {
        RigExecGatherDualQuatInfluences(layout, point, &indices, &weights);
        if (!blend(indices.data(), weights.data(), indices.size()))
            return false;
    }
    return true;
}

} // namespace rigExec

#endif
