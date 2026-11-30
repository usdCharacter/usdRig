#ifndef RIGEXEC_TEST_QUADRATIC_KERNEL_H
#define RIGEXEC_TEST_QUADRATIC_KERNEL_H
#include <cstddef>

namespace rigExec {
struct TestQuadraticDefinition {
    static bool Deform(float gain, float referenceY, float *xyz, size_t count);
};
} // namespace rigExec
#endif
