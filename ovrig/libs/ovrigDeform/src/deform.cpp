// ovrig/deform.h. Without OVRIG_HAVE_WARP every call reports the library
// unavailable. With it (milestone 3), create loads the AOT CUBIN modules
// that kernels/previewKernels.py compiles at build time, through the CUDA
// driver API and warp/native/aot.h, and run launches the kernel for the
// preview kind on the caller's stream. No Python runs at run time.
#include "ovrig/deform.h"

#include <string>
#include <utility>

namespace {

thread_local std::string tLastError;

ovrig_status_t
Fail(ovrig_status_t status, std::string message)
{
    tLastError = std::move(message);
    return status;
}

} // namespace

extern "C" {

ovrig_str_t
ovrig_deform_last_error(void)
{
    return ovrig_str_t{tLastError.data(), tLastError.size()};
}

bool
ovrig_deform_available(void)
{
    return false;
}

ovrig_status_t
ovrig_deform_create(const ovrig_deform_desc_t *desc,
                    ovrig_deform_t **out_deform)
{
    if (!desc || !out_deform) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_deform_create: null argument");
    }
    *out_deform = nullptr;
    if (desc->abi_version != OVRIG_ABI_VERSION) {
        return Fail(OVRIG_ABI_MISMATCH,
                    "ovrig_deform_create: ABI version mismatch");
    }
#if defined(OVRIG_HAVE_WARP)
    return Fail(OVRIG_UNIMPLEMENTED,
                "ovrig_deform_create: not implemented yet (milestone 3)");
#else
    return Fail(OVRIG_UNAVAILABLE,
                "ovrig_deform_create: built without Warp (OVRIG_WITH_WARP)");
#endif
}

void
ovrig_deform_destroy(ovrig_deform_t *)
{
}

ovrig_status_t
ovrig_deform_run(ovrig_deform_t *deform, const ovrig_preview_params_t *params,
                 const ovrig_buffer_view_t *, uint32_t, ovrig_buffer_view_t,
                 uint32_t, void *)
{
    if (!deform || !params) {
        return Fail(OVRIG_INVALID_ARGUMENT, "ovrig_deform_run: null argument");
    }
    return Fail(OVRIG_UNAVAILABLE,
                "ovrig_deform_run: no deform instance can exist yet");
}

} // extern "C"
