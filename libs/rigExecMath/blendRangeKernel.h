#ifndef RIGEXEC_MATH_BLEND_RANGE_KERNEL_H
#define RIGEXEC_MATH_BLEND_RANGE_KERNEL_H

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace rigExec {

// A nonfinite channel weight contributes zero without invalidating other channels.
inline float RigExecBlendInputWeight(float weight)
{
    return std::isfinite(weight) ? weight : 0.0f;
}

} // namespace rigExec
#endif
