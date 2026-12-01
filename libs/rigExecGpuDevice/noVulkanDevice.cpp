#include "rigExecGpuDevice/vulkanDevice.h"

namespace rigExec {

std::unique_ptr<RigExecGpuDevice>
RigExecCreateVulkanGpuDevice(std::string *description, std::string *error)
{
    if (description)
        description->clear();
    if (error)
        *error = "built without Vulkan (RIGEXEC_WITH_VULKAN=OFF)";
    return nullptr;
}

} // namespace rigExec
