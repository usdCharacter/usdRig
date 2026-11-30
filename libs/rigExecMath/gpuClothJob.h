#ifndef RIGEXEC_MATH_GPU_CLOTH_JOB_H
#define RIGEXEC_MATH_GPU_CLOTH_JOB_H

#include "rigExecMath/clothKernel.h"

#include <cstddef>
#include <cstdint>

namespace rigExec {

struct RigExecGpuClothJob {
    uint64_t key = 0;
    uint64_t compiledRigSerial = 0;
    const RigExecClothMesh *mesh = nullptr;
    const RigExecClothColliders *colliders = nullptr;
    RigExecClothSettings settings;
    double frameSeconds = 1.0 / 24.0;
    const RigExecClothTick *ticks = nullptr;
    size_t tickCount = 0;
    float *out = nullptr;
    bool ok = false;
};

} // namespace rigExec

#endif
