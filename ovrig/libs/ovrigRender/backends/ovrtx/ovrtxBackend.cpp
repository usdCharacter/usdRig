// The ovrtx backend (Windows, Linux): NVIDIA Omniverse RTX through its C API,
// with ovstage as the runtime scene store. See ovrig/docs/architecture.md,
// "ovrtx backend", for the call mapping.
//
// Milestone 1 implements it. This translation unit builds everywhere and
// reports the backend unavailable until OVRIG_HAVE_OVRTX is defined, which
// ovrig/CMakeLists.txt does when OVRIG_WITH_OVRTX finds the SDK. The SDK is
// optional, pre-release and NVIDIA-licensed; it is never vendored.
#include "backend.h"

#include <memory>

namespace ovrig::render {

#if defined(OVRIG_HAVE_OVRTX)
// Planned shape, one ovrtx renderer and one ovstage instance per ovRig
// renderer:
//   create          ovrtx_initialize, ovrtx_create_renderer, load the root
//                   layer into ovstage, ovrtx_attach_ovstage
//   PublishPose     ovstage_map_attribute (xform matrices: float64 x16,
//                   OVSTAGE_SEMANTIC_MATRIX; points: float32 x3),
//                   ovstage_fetch_map_next, write, ovstage_unmap_attribute,
//                   advance the write floor to the packet's generation
//   Frame           ovrtx_update_from_stage, ovrtx_step_with_stage,
//                   ovrtx_fetch_results, overlay composite, present
//   EnqueuePick     ovrtx_enqueue_pick_query; FetchPick reads
//                   OVRTX_RENDER_VAR_PICK_HIT via ovrtx_map_render_var_output
//   SetSelection    ovrtx_set_selection_outline_group(_strings),
//                   ovrtx_set_selection_group_styles
//   MapPoints       ovstage_map_attribute with a CUDA target; Unmap passes
//                   the caller's stream so ovrtx waits for the writes
#endif

bool
OvrtxAvailable()
{
    return false;
}

std::unique_ptr<Backend>
CreateOvrtx(const ovrig_render_desc_t &)
{
#if defined(OVRIG_HAVE_OVRTX)
    SetLastError("ovrtx backend: not implemented yet (milestone 1)");
#else
    SetLastError(
        "ovrtx backend: built without the ovrtx SDK (OVRIG_WITH_OVRTX)");
#endif
    return nullptr;
}

} // namespace ovrig::render
