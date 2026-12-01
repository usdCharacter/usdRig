#ifndef RIGEXEC_GPU_DEVICE_VULKAN_DEVICE_H
#define RIGEXEC_GPU_DEVICE_VULKAN_DEVICE_H

#include "rigExec/api/gpuDevice.h"

#include <memory>
#include <string>

namespace rigExec {

std::unique_ptr<RigExecGpuDevice>
RigExecCreateVulkanGpuDevice(std::string *description, std::string *error);

} // namespace rigExec

#endif
