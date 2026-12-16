// ovrigRender's backend interface. Private to ovrigRender: nothing outside
// this library includes it, and the public surface is ovrig/render.h.
#ifndef OVRIG_RENDER_BACKEND_H
#define OVRIG_RENDER_BACKEND_H

#include "ovrig/render.h"

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace ovrig::render {

// The application's path-id bindings (ovrig_render_bind_paths).
using PathTable = std::unordered_map<ovrig_path_id_t, std::string>;

// Records the message returned by ovrig_render_last_error on this thread.
void SetLastError(std::string message);

// One backend instance per ovrig_renderer_t. Every method runs on the
// application's owner thread; a backend may keep its own worker threads.
class Backend {
public:
    virtual ~Backend() = default;

    virtual ovrig_render_backend_t Kind() const = 0;
    virtual ovrig_status_t Resize(uint32_t width, uint32_t height) = 0;
    virtual ovrig_status_t SetMode(ovrig_render_mode_t mode) = 0;
    virtual ovrig_status_t SetCamera(const ovrig_camera_t &camera) = 0;
    // The front end checks the generation order and that every prim id in
    // the packet is in `paths` before this call.
    virtual ovrig_status_t PublishPose(const ovrig_pose_packet_t &packet,
                                       const PathTable &paths) = 0;
    virtual ovrig_status_t
    NotifyEdits(const std::vector<std::string> &primPaths, bool structural) = 0;
    // The application's stage flattened, for a backend with a USD of its
    // own (ovrig_render_reload_stage). The defaults are for a backend that
    // reads the application's stage itself.
    virtual bool ReadsOwnStage() const
    {
        return false;
    }
    virtual ovrig_status_t ReloadStage(const std::string &usda)
    {
        (void)usda;
        SetLastError("this backend reads the application's stage");
        return OVRIG_UNAVAILABLE;
    }
    // The onion skin's ghost layer (empty removes it), and points for bound
    // prims outside a pose. The defaults are for a backend that draws no
    // ghosts.
    virtual ovrig_status_t SetGhosts(const std::string &usda)
    {
        (void)usda;
        return OVRIG_OK;
    }
    virtual ovrig_status_t WritePoints(const ovrig_points_span_t *points,
                                       uint32_t count, const PathTable &paths)
    {
        (void)points;
        (void)count;
        (void)paths;
        return OVRIG_OK;
    }
    // The weight heat mesh's layer (empty removes it) and its colours, a
    // colour a point. The defaults are for a backend that draws no heat.
    virtual ovrig_status_t SetHeat(const std::string &usda)
    {
        (void)usda;
        return OVRIG_OK;
    }
    virtual ovrig_status_t WriteColors(const ovrig_points_span_t *colors,
                                       uint32_t count, const PathTable &paths)
    {
        (void)colors;
        (void)count;
        (void)paths;
        return OVRIG_OK;
    }
    virtual ovrig_status_t WriteXforms(const ovrig_path_id_t *prims,
                                       const double *matrices, uint32_t count,
                                       const PathTable &paths)
    {
        (void)prims;
        (void)matrices;
        (void)count;
        (void)paths;
        return OVRIG_OK;
    }
    // Called with the front end's own copy of the draw list.
    virtual ovrig_status_t
    SetOverlay(const ovrig_overlay_draw_list_t &overlay) = 0;
    virtual ovrig_status_t Frame() = 0;
    // The last frame's colour as 8-bit RGBA, top row first. The default
    // is for a backend that presents to its own surface.
    virtual ovrig_status_t ReadColor(std::vector<uint8_t> *rgba,
                                     uint32_t *width, uint32_t *height)
    {
        (void)rgba;
        (void)width;
        (void)height;
        return OVRIG_UNAVAILABLE;
    }
    // Device colour for a presenter (presenter.h). With a stream attached
    // (a CUstream in CUDA device 0's primary context), Frame leaves its
    // colour on the GPU, ready on that stream, until ReleaseDeviceColor.
    // read_color keeps working only with keepCpuColor. A null stream
    // detaches.
    virtual ovrig_status_t AttachDeviceColor(void *stream, bool keepCpuColor)
    {
        (void)stream;
        (void)keepCpuColor;
        SetLastError("this backend has no GPU colour to present");
        return OVRIG_UNAVAILABLE;
    }
    struct DeviceColor {
        // A CUarray or, from the metal backend, an id<MTLTexture>; 8-bit
        // RGBA, top row first
        void *array = nullptr;
        uint32_t width = 0;
        uint32_t height = 0;
    };
    // The newest frame's colour; OVRIG_PENDING when no frame has rendered
    // since the last release.
    virtual ovrig_status_t AcquireDeviceColor(DeviceColor *color)
    {
        (void)color;
        return OVRIG_UNAVAILABLE;
    }
    // Gives the colour back once work queued on `stream` has read it.
    virtual void ReleaseDeviceColor(void *stream)
    {
        (void)stream;
    }
    // The Metal backend's device and command queue (id<MTLDevice>,
    // id<MTLCommandQueue>, not retained), for a presenter that draws with
    // them; its DeviceColor::array is then an id<MTLTexture>. Null for the
    // other backends.
    virtual void *MetalDevice()
    {
        return nullptr;
    }
    virtual void *MetalCommandQueue()
    {
        return nullptr;
    }
    virtual ovrig_status_t EnqueuePick(float left, float top, float right,
                                       float bottom, uint32_t ticket) = 0;
    // Fills hits for a served ticket; OVRIG_PENDING until then.
    virtual ovrig_status_t FetchPick(uint32_t ticket,
                                     std::vector<ovrig_pick_hit_t> *hits) = 0;
    virtual ovrig_status_t
    SetSelection(uint32_t group, const std::vector<std::string> &primPaths) = 0;
    virtual ovrig_status_t SetSelectionStyle(uint32_t group,
                                             ovrig_rgba_t outline,
                                             ovrig_rgba_t fill,
                                             float widthPixels) = 0;
    virtual ovrig_status_t MapPoints(const std::string &primPath,
                                     ovrig_memory_t memory,
                                     ovrig_generation_t generation,
                                     ovrig_mapped_points_t *mapped) = 0;
    virtual ovrig_status_t UnmapPoints(uint64_t handle, void *stream) = 0;
};

// Backend factories. A factory returns null and sets the last error when the
// backend cannot run here.
bool NullAvailable();
std::unique_ptr<Backend> CreateNull(const ovrig_render_desc_t &desc);
bool OvrtxAvailable();
std::unique_ptr<Backend> CreateOvrtx(const ovrig_render_desc_t &desc);
bool MetalAvailable();
std::unique_ptr<Backend> CreateMetal(const ovrig_render_desc_t &desc);

} // namespace ovrig::render

#endif // OVRIG_RENDER_BACKEND_H
