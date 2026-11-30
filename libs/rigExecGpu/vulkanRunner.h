#ifndef RIGEXEC_GPU_VULKAN_RUNNER_H
#define RIGEXEC_GPU_VULKAN_RUNNER_H

#include "rigExecMath/gpuClothJob.h"
#include "rigExecMath/gpuDeformProgram.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rigExec {

bool RigExecGpuVulkanSelected();

bool RigExecGpuVulkanAvailable(std::string *description);

size_t RigExecGpuVulkanClothSolveCount();

bool RigExecGpuVulkanRunDeform(std::vector<RigExecGpuDeformJob> *jobs);

bool RigExecGpuVulkanRunCloth(std::vector<RigExecGpuClothJob> *jobs);

void RigExecGpuVulkanRelease(uint64_t key);

void RigExecGpuRegisterVulkanDeformRunner();

void RigExecGpuRegisterVulkanClothRunner();

} // namespace rigExec

#endif
