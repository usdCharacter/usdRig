// The Metal backend where it cannot be built: on Windows and Linux, and on a
// macOS build without OpenUSD (RIGEXEC_WITH_USD), which the backend reads the
// stage with. The backend itself is metalBackend.mm; see
// ovrig/docs/architecture.md, "Metal backend".
#include "backend.h"
#include "presenter.h"

#include <memory>

namespace ovrig::render {

bool
MetalAvailable()
{
    return false;
}

std::unique_ptr<Backend>
CreateMetal(const ovrig_render_desc_t &)
{
#if defined(__APPLE__)
    SetLastError("metal backend: built without OpenUSD (RIGEXEC_WITH_USD), "
                 "which it reads the stage with");
#else
    SetLastError("metal backend: macOS only");
#endif
    return nullptr;
}

std::unique_ptr<Presenter>
CreateMetalPresenter(Backend &, const ovrig_present_desc_t &)
{
    SetLastError("metal presenter: built without the Metal backend");
    return nullptr;
}

} // namespace ovrig::render
