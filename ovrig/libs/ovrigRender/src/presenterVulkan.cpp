#include "presenter.h"

namespace ovrig::render {

std::unique_ptr<Presenter>
CreateVulkanPresenter(Backend &backend, const ovrig_present_desc_t &desc)
{
    (void)backend;
    (void)desc;
    SetLastError("Vulkan presenter: not built");
    return nullptr;
}

} // namespace ovrig::render
