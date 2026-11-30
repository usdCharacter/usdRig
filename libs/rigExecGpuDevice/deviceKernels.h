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

enum RigExecGpuClothBinding : uint32_t {
    kRigExecGpuClothMeshI,
    kRigExecGpuClothMeshF,
    kRigExecGpuClothTickP,
    kRigExecGpuClothParams,
    kRigExecGpuClothGrid,
    kRigExecGpuClothHead,
    kRigExecGpuClothState,
    kRigExecGpuClothOut,
    kRigExecGpuClothBindingCount
};

enum RigExecGpuClothPass : int32_t {
    kRigExecGpuClothInit = 0,
    kRigExecGpuClothColor = 1,
    kRigExecGpuClothParticle = 2,
    kRigExecGpuClothCollider = 3
};

struct RigExecGpuClothUniforms {
    int32_t N = 0;
    int32_t M = 0;
    int32_t C = 0;
    int32_t T = 0;
    int32_t tickCount = 0;
    int32_t substeps = 0;
    float frameSeconds = 0.0f;
    float tetherSlack = 0.0f;
    int32_t oEnds = 0;
    int32_t oColor = 0;
    int32_t oAnchor = 0;
    int32_t oTris = 0;
    int32_t oKind = 0;
    int32_t oRest = 0;
    int32_t oInv = 0;
    int32_t oPin = 0;
    int32_t oTether = 0;
    int32_t pass = 0;
    int32_t tick = 0;
    int32_t sub = 0;
    int32_t color = 0;
    int32_t firstIteration = 0;
    int32_t lastIteration = 0;
};

inline constexpr uint32_t kRigExecGpuClothWorkgroupSize = 64;

RigExecGpuKernelDesc RigExecGpuClothKernel();

RigExecGpuKernelDesc RigExecGpuMatrixDeformKernel();

bool RigExecGpuHasVulkanKernels();

} // namespace rigExec

#endif
