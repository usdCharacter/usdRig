#include "rigExecGpuDevice/deviceKernels.h"

#include "rigExecMath/gpuDeformProgram.h"
#include "rigExecOps/deform/matrixDeformDevice.h"

#include <cstring>

namespace rigExec {

namespace {

constexpr RigExecGpuAccess kDeformAccess[kRigExecGpuDeformBindingCount] = {
    RigExecGpuAccess::Read,     RigExecGpuAccess::Read, RigExecGpuAccess::Read,
    RigExecGpuAccess::Read,     RigExecGpuAccess::Read, RigExecGpuAccess::Write,
    RigExecGpuAccess::ReadWrite};

constexpr RigExecGpuAccess kClothAccess[kRigExecGpuClothBindingCount] = {
    RigExecGpuAccess::Read,      RigExecGpuAccess::Read, RigExecGpuAccess::Read,
    RigExecGpuAccess::Read,      RigExecGpuAccess::Read, RigExecGpuAccess::Read,
    RigExecGpuAccess::ReadWrite, RigExecGpuAccess::Write};

#ifdef RIGEXEC_GPU_WITH_VULKAN
const uint32_t kDeformSpirv[] = {
#include "gpuDeform.spv.inc"
};
const uint32_t kClothSpirv[] = {
#include "cloth.spv.inc"
};
const uint32_t kMatrixDeformSpirv[] = {
#include "matrixDeform.spv.inc"
};
const RigExecGpuKernelCode kDeformCode = {RigExecGpuBackend::Vulkan,
                                          kDeformSpirv, sizeof(kDeformSpirv)};
const RigExecGpuKernelCode kClothCode = {RigExecGpuBackend::Vulkan, kClothSpirv,
                                         sizeof(kClothSpirv)};
const RigExecGpuKernelCode kMatrixDeformCode = {
    RigExecGpuBackend::Vulkan, kMatrixDeformSpirv, sizeof(kMatrixDeformSpirv)};
constexpr uint32_t kVulkanCodeCount = 1;
constexpr const RigExecGpuKernelCode *kDeformCodeAt = &kDeformCode;
constexpr const RigExecGpuKernelCode *kClothCodeAt = &kClothCode;
constexpr const RigExecGpuKernelCode *kMatrixDeformCodeAt = &kMatrixDeformCode;
#else
constexpr uint32_t kVulkanCodeCount = 0;
constexpr const RigExecGpuKernelCode *kDeformCodeAt = nullptr;
constexpr const RigExecGpuKernelCode *kClothCodeAt = nullptr;
constexpr const RigExecGpuKernelCode *kMatrixDeformCodeAt = nullptr;
#endif

void
DeformHost(const RigExecGpuHostInvocation &invocation)
{
    RigExecGpuDeformUniforms u;
    std::memcpy(&u, invocation.uniforms, sizeof u);
    const RigExecGpuHostRange *b = invocation.bindings;
    RigExecGpuDeformView view;
    view.ops = reinterpret_cast<const int32_t *>(b[kRigExecGpuDeformOps].data);
    view.opCount = size_t(u.opCount);
    view.staticF =
        reinterpret_cast<const float *>(b[kRigExecGpuDeformStaticF].data);
    view.staticI =
        reinterpret_cast<const int32_t *>(b[kRigExecGpuDeformStaticI].data);
    view.frame =
        reinterpret_cast<const float *>(b[kRigExecGpuDeformFrame].data);
    const unsigned char *base = b[kRigExecGpuDeformBase].data;
    unsigned char *out = b[kRigExecGpuDeformOut].data;
    bool ok = true;
    for (uint32_t i = invocation.begin; i < invocation.end; ++i) {
        if (int32_t(i) >= u.pointCount)
            break;
        float p[3];
        std::memcpy(p, base + size_t(i) * sizeof p, sizeof p);
        ok = RigExecRunGpuDeformPoint(view, i, p) && ok;
        std::memcpy(out + size_t(i) * sizeof p, p, sizeof p);
    }
    if (!ok) {
        const int32_t failed = 1;
        std::memcpy(b[kRigExecGpuDeformStatus].data, &failed, sizeof failed);
    }
}

} // namespace

RigExecGpuKernelDesc
RigExecGpuDeformProgramKernel()
{
    RigExecGpuKernelDesc desc;
    desc.access = kDeformAccess;
    desc.bindingCount = kRigExecGpuDeformBindingCount;
    desc.uniformBytes = sizeof(RigExecGpuDeformUniforms);
    desc.workgroupSize = 64;
    desc.host = &DeformHost;
    desc.code = kDeformCodeAt;
    desc.codeCount = kVulkanCodeCount;
    desc.debugName = "GpuDeformProgram";
    return desc;
}

RigExecGpuKernelDesc
RigExecGpuClothKernel()
{
    RigExecGpuKernelDesc desc;
    desc.access = kClothAccess;
    desc.bindingCount = kRigExecGpuClothBindingCount;
    desc.uniformBytes = sizeof(RigExecGpuClothUniforms);
    desc.workgroupSize = kRigExecGpuClothWorkgroupSize;
    desc.code = kClothCodeAt;
    desc.codeCount = kVulkanCodeCount;
    desc.debugName = "GpuCloth";
    return desc;
}

RigExecGpuKernelDesc
RigExecGpuMatrixDeformKernel()
{
    RigExecGpuKernelDesc desc = rigExecOps::MatrixDeformDeviceKernel();
    desc.code = kMatrixDeformCodeAt;
    desc.codeCount = kVulkanCodeCount;
    return desc;
}

bool
RigExecGpuHasVulkanKernels()
{
    return kVulkanCodeCount != 0;
}

} // namespace rigExec
