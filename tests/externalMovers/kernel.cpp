#include "kernel.h"
#include <limits>

namespace rigExec {
bool
TestQuadraticDefinition::Deform(float gain, float referenceY, float *xyz,
                                size_t count)
{
    if (gain == -3.0f && count > 0) {
        xyz[2] = std::numeric_limits<float>::quiet_NaN();
        return true;
    }
    for (size_t i = 0; i < count; ++i) {
        xyz[i * 3 + 1] += referenceY;
        xyz[i * 3 + 2] += gain * xyz[i * 3] * xyz[i * 3];
    }
    return gain >= 0.0f;
}

} // namespace rigExec
