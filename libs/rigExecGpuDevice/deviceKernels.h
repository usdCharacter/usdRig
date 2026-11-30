#ifndef RIGEXEC_GPU_DEVICE_DEVICE_KERNELS_H
#define RIGEXEC_GPU_DEVICE_DEVICE_KERNELS_H

#include "rigExec/api/gpuDevice.h"

#include <cstdint>

namespace rigExec {

enum RigExecGpuDeformBinding : uint32_t {
    kRigExecGpuDeformOps,
    kRigExecGpuDeformStaticF,
    kRigExecGpuDeformStaticI,
    kRigExecGpuDeformFrame,
    kRigExecGpuDeformBase,
    kRigExecGpuDeformOut,
    kRigExecGpuDeformStatus,
    kRigExecGpuDeformBindingCount
};

struct RigExecGpuDeformUniforms {
    int32_t pointCount = 0;
    int32_t opCount = 0;
};

RigExecGpuKernelDesc RigExecGpuDeformProgramKernel();

RigExecGpuKernelDesc RigExecGpuMatrixDeformKernel();

bool RigExecGpuHasVulkanKernels();

} // namespace rigExec

#endif
