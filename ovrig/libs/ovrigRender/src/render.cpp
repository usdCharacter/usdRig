// ovrig/render.h front end: argument checks, generation order, the overlay
// copy, pick tickets, and dispatch to the selected backend.
#include "ovrig/render.h"

#include "backend.h"

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

struct ovrig_renderer {
    std::unique_ptr<ovrig::render::Backend> backend;
    ovrig_generation_t generation = 0;
    bool published = false;
    uint32_t nextTicket = 1;
    ovrig::render::PathTable paths;
    std::vector<ovrig_pick_hit_t> pickHits;
    // The overlay draw list is copied so the caller's arrays can go away.
    std::vector<ovrig_overlay_prim_t> overlayPrims;
    std::vector<float> overlayPoints;
    std::string overlayText;
    std::vector<uint8_t> colorScratch;
};

namespace ovrig::render {
namespace {
thread_local std::string tLastError;

std::string
ToString(ovrig_str_t text)
{
    return text.data ? std::string(text.data, text.size) : std::string();
}

std::vector<std::string>
ToStrings(const ovrig_str_t *texts, uint32_t count)
{
    std::vector<std::string> out;
    out.reserve(count);
    for (uint32_t i = 0; i < count; ++i) {
        out.push_back(ToString(texts[i]));
    }
    return out;
}

ovrig_render_backend_t
ResolveAuto()
{
#if defined(__APPLE__)
    return OVRIG_RENDER_METAL;
#else
    return OVRIG_RENDER_OVRTX;
#endif
}
} // namespace

void
SetLastError(std::string message)
{
    tLastError = std::move(message);
}
} // namespace ovrig::render

using namespace ovrig::render;

extern "C" {

ovrig_str_t
ovrig_render_last_error(void)
{
    return ovrig_str_t{tLastError.data(), tLastError.size()};
}

bool
ovrig_render_backend_available(ovrig_render_backend_t backend)
{
    switch (backend == OVRIG_RENDER_AUTO ? ResolveAuto() : backend) {
    case OVRIG_RENDER_NULL:
        return NullAvailable();
    case OVRIG_RENDER_OVRTX:
        return OvrtxAvailable();
    case OVRIG_RENDER_METAL:
        return MetalAvailable();
    case OVRIG_RENDER_AUTO:
        break;
    }
    return false;
}

ovrig_status_t
ovrig_render_create(const ovrig_render_desc_t *desc,
                    ovrig_renderer_t **out_renderer)
{
    if (!desc || !out_renderer) {
        SetLastError("ovrig_render_create: null argument");
        return OVRIG_INVALID_ARGUMENT;
    }
    *out_renderer = nullptr;
    if (desc->abi_version != OVRIG_ABI_VERSION) {
        SetLastError("ovrig_render_create: ABI version mismatch");
        return OVRIG_ABI_MISMATCH;
    }
    std::unique_ptr<Backend> backend;
    switch (desc->backend == OVRIG_RENDER_AUTO ? ResolveAuto()
                                               : desc->backend) {
    case OVRIG_RENDER_NULL:
        backend = CreateNull(*desc);
        break;
    case OVRIG_RENDER_OVRTX:
        backend = CreateOvrtx(*desc);
        break;
    case OVRIG_RENDER_METAL:
        backend = CreateMetal(*desc);
        break;
    case OVRIG_RENDER_AUTO:
        break;
    }
    if (!backend) {
        return OVRIG_UNAVAILABLE;
    }
    auto renderer = std::make_unique<ovrig_renderer>();
    renderer->backend = std::move(backend);
    // Ownership passes to the caller until ovrig_render_destroy.
    *out_renderer = renderer.release();
    return OVRIG_OK;
}

void
ovrig_render_destroy(ovrig_renderer_t *renderer)
{
    std::unique_ptr<ovrig_renderer> owned(renderer);
}

ovrig_render_backend_t
ovrig_render_backend(const ovrig_renderer_t *renderer)
{
    return renderer ? renderer->backend->Kind() : OVRIG_RENDER_NULL;
}

ovrig_status_t
ovrig_render_resize(ovrig_renderer_t *renderer, uint32_t width, uint32_t height)
{
    if (!renderer || width == 0 || height == 0) {
        SetLastError("ovrig_render_resize: invalid argument");
        return OVRIG_INVALID_ARGUMENT;
    }
    return renderer->backend->Resize(width, height);
}

ovrig_status_t
ovrig_render_set_mode(ovrig_renderer_t *renderer, ovrig_render_mode_t mode)
{
    if (!renderer) {
        return OVRIG_INVALID_ARGUMENT;
    }
    return renderer->backend->SetMode(mode);
}

ovrig_status_t
ovrig_render_set_camera(ovrig_renderer_t *renderer,
                        const ovrig_camera_t *camera)
{
    if (!renderer || !camera || camera->near_clip <= 0.0 ||
        camera->far_clip <= camera->near_clip) {
        SetLastError("ovrig_render_set_camera: invalid camera");
        return OVRIG_INVALID_ARGUMENT;
    }
    return renderer->backend->SetCamera(*camera);
}

ovrig_status_t
ovrig_render_bind_paths(ovrig_renderer_t *renderer, const ovrig_path_id_t *ids,
                        const ovrig_str_t *prim_paths, uint32_t count)
{
    if (!renderer || (count && (!ids || !prim_paths))) {
        return OVRIG_INVALID_ARGUMENT;
    }
    for (uint32_t i = 0; i < count; ++i) {
        if (ids[i] == OVRIG_INVALID_PATH_ID || !prim_paths[i].data ||
            prim_paths[i].size == 0) {
            SetLastError("ovrig_render_bind_paths: invalid id or empty path");
            return OVRIG_INVALID_ARGUMENT;
        }
    }
    for (uint32_t i = 0; i < count; ++i) {
        renderer->paths[ids[i]].assign(prim_paths[i].data, prim_paths[i].size);
    }
    return OVRIG_OK;
}

ovrig_status_t
ovrig_render_publish_pose(ovrig_renderer_t *renderer,
                          const ovrig_pose_packet_t *packet)
{
    if (!renderer || !packet) {
        return OVRIG_INVALID_ARGUMENT;
    }
    if (renderer->published && packet->generation <= renderer->generation) {
        SetLastError("ovrig_render_publish_pose: generation did not increase");
        return OVRIG_INVALID_ARGUMENT;
    }
    if ((packet->xform_count &&
         (!packet->xform_prims || !packet->xform_matrices)) ||
        (packet->points_count && !packet->points) ||
        (packet->primvar_count && !packet->primvars)) {
        SetLastError("ovrig_render_publish_pose: counts without arrays");
        return OVRIG_INVALID_ARGUMENT;
    }
    const auto bound = [renderer](ovrig_path_id_t id) {
        return renderer->paths.count(id) != 0;
    };
    for (uint32_t i = 0; i < packet->xform_count; ++i) {
        if (!bound(packet->xform_prims[i])) {
            SetLastError(
                "ovrig_render_publish_pose: xform prim id is not bound");
            return OVRIG_NOT_FOUND;
        }
    }
    for (uint32_t i = 0; i < packet->points_count; ++i) {
        if (!bound(packet->points[i].prim)) {
            SetLastError(
                "ovrig_render_publish_pose: points prim id is not bound");
            return OVRIG_NOT_FOUND;
        }
    }
    for (uint32_t i = 0; i < packet->primvar_count; ++i) {
        if (!bound(packet->primvars[i].prim)) {
            SetLastError(
                "ovrig_render_publish_pose: primvar prim id is not bound");
            return OVRIG_NOT_FOUND;
        }
    }
    const ovrig_status_t status =
        renderer->backend->PublishPose(*packet, renderer->paths);
    if (status == OVRIG_OK) {
        renderer->generation = packet->generation;
        renderer->published = true;
    }
    return status;
}

ovrig_status_t
ovrig_render_published_generation(const ovrig_renderer_t *renderer,
                                  ovrig_generation_t *out_generation)
{
    if (!renderer || !out_generation) {
        return OVRIG_INVALID_ARGUMENT;
    }
    if (!renderer->published) {
        return OVRIG_NOT_FOUND;
    }
    *out_generation = renderer->generation;
    return OVRIG_OK;
}

ovrig_status_t
ovrig_render_notify_edits(ovrig_renderer_t *renderer,
                          const ovrig_str_t *prim_paths, uint32_t count,
                          bool structural)
{
    if (!renderer || (count && !prim_paths)) {
        return OVRIG_INVALID_ARGUMENT;
    }
    return renderer->backend->NotifyEdits(ToStrings(prim_paths, count),
                                          structural);
}

ovrig_status_t
ovrig_render_set_overlay(ovrig_renderer_t *renderer,
                         const ovrig_overlay_draw_list_t *overlay)
{
    if (!renderer || !overlay || (overlay->prim_count && !overlay->prims) ||
        (overlay->point_count && !overlay->points) ||
        (overlay->text_size && !overlay->text)) {
        return OVRIG_INVALID_ARGUMENT;
    }
    renderer->overlayPrims.assign(overlay->prims,
                                  overlay->prims + overlay->prim_count);
    renderer->overlayPoints.assign(overlay->points,
                                   overlay->points + overlay->point_count * 2);
    renderer->overlayText.assign(overlay->text ? overlay->text : "",
                                 overlay->text_size);
    ovrig_overlay_draw_list_t copy = *overlay;
    copy.prims = renderer->overlayPrims.data();
    copy.points = renderer->overlayPoints.data();
    copy.text = renderer->overlayText.data();
    return renderer->backend->SetOverlay(copy);
}

ovrig_status_t
ovrig_render_frame(ovrig_renderer_t *renderer)
{
    if (!renderer) {
        return OVRIG_INVALID_ARGUMENT;
    }
    return renderer->backend->Frame();
}

ovrig_status_t
ovrig_render_read_color(ovrig_renderer_t *renderer, uint8_t *out_pixels,
                        size_t capacity_bytes, uint32_t *out_width,
                        uint32_t *out_height)
{
    if (!renderer || !out_width || !out_height ||
        (!out_pixels && capacity_bytes != 0)) {
        return OVRIG_INVALID_ARGUMENT;
    }
    std::vector<uint8_t> &rgba = renderer->colorScratch;
    uint32_t width = 0;
    uint32_t height = 0;
    const ovrig_status_t status =
        renderer->backend->ReadColor(&rgba, &width, &height);
    if (status != OVRIG_OK) {
        return status;
    }
    *out_width = width;
    *out_height = height;
    const size_t needed = size_t(width) * height * 4;
    if (rgba.size() != needed) {
        SetLastError("read_color: the backend returned a short frame");
        return OVRIG_ERROR;
    }
    if (!out_pixels || capacity_bytes < needed) {
        return OVRIG_INVALID_ARGUMENT;
    }
    std::copy(rgba.begin(), rgba.end(), out_pixels);
    return OVRIG_OK;
}

ovrig_status_t
ovrig_render_enqueue_pick(ovrig_renderer_t *renderer, float left, float top,
                          float right, float bottom, uint32_t *out_ticket)
{
    if (!renderer || !out_ticket || left > right || bottom > top) {
        SetLastError("ovrig_render_enqueue_pick: invalid rectangle");
        return OVRIG_INVALID_ARGUMENT;
    }
    const uint32_t ticket = renderer->nextTicket++;
    const ovrig_status_t status =
        renderer->backend->EnqueuePick(left, top, right, bottom, ticket);
    if (status == OVRIG_OK) {
        *out_ticket = ticket;
    }
    return status;
}

ovrig_status_t
ovrig_render_fetch_pick(ovrig_renderer_t *renderer, uint32_t ticket,
                        ovrig_pick_hit_t *out_hits, uint32_t capacity,
                        uint32_t *out_count)
{
    if (!renderer || !out_count || (capacity && !out_hits)) {
        return OVRIG_INVALID_ARGUMENT;
    }
    renderer->pickHits.clear();
    const ovrig_status_t status =
        renderer->backend->FetchPick(ticket, &renderer->pickHits);
    if (status != OVRIG_OK) {
        return status;
    }
    *out_count = static_cast<uint32_t>(renderer->pickHits.size());
    for (uint32_t i = 0; i < capacity && i < *out_count; ++i) {
        out_hits[i] = renderer->pickHits[i];
    }
    return OVRIG_OK;
}

ovrig_status_t
ovrig_render_set_selection(ovrig_renderer_t *renderer, uint32_t group,
                           const ovrig_str_t *prim_paths, uint32_t count)
{
    if (!renderer || (count && !prim_paths)) {
        return OVRIG_INVALID_ARGUMENT;
    }
    return renderer->backend->SetSelection(group, ToStrings(prim_paths, count));
}

ovrig_status_t
ovrig_render_set_selection_style(ovrig_renderer_t *renderer, uint32_t group,
                                 ovrig_rgba_t outline, ovrig_rgba_t fill,
                                 float width_pixels)
{
    if (!renderer || group == 0 || width_pixels < 0.0f) {
        return OVRIG_INVALID_ARGUMENT;
    }
    return renderer->backend->SetSelectionStyle(group, outline, fill,
                                                width_pixels);
}

ovrig_status_t
ovrig_render_map_points(ovrig_renderer_t *renderer, ovrig_str_t prim_path,
                        ovrig_memory_t memory, ovrig_generation_t generation,
                        ovrig_mapped_points_t *out_mapped)
{
    if (!renderer || !out_mapped || !prim_path.data) {
        return OVRIG_INVALID_ARGUMENT;
    }
    return renderer->backend->MapPoints(ToString(prim_path), memory, generation,
                                        out_mapped);
}

ovrig_status_t
ovrig_render_unmap_points(ovrig_renderer_t *renderer, uint64_t handle,
                          void *stream)
{
    if (!renderer) {
        return OVRIG_INVALID_ARGUMENT;
    }
    return renderer->backend->UnmapPoints(handle, stream);
}

} // extern "C"
