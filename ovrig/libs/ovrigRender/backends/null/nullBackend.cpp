// The null backend: keeps the state a real backend would, draws nothing.
// Used by tests, headless runs and machines without a supported GPU.
#include "backend.h"

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace ovrig::render {
namespace {

class NullBackend final : public Backend {
public:
    explicit NullBackend(const ovrig_render_desc_t &desc)
        : _width(desc.width), _height(desc.height)
    {
    }

    ovrig_render_backend_t Kind() const override
    {
        return OVRIG_RENDER_NULL;
    }

    ovrig_status_t Resize(uint32_t width, uint32_t height) override
    {
        _width = width;
        _height = height;
        return OVRIG_OK;
    }

    ovrig_status_t SetMode(ovrig_render_mode_t) override
    {
        return OVRIG_OK;
    }

    ovrig_status_t SetCamera(const ovrig_camera_t &camera) override
    {
        _camera = camera;
        return OVRIG_OK;
    }

    ovrig_status_t PublishPose(const ovrig_pose_packet_t &packet,
                               const PathTable &) override
    {
        _pendingGeneration = packet.generation;
        return OVRIG_OK;
    }

    ovrig_status_t NotifyEdits(const std::vector<std::string> &, bool) override
    {
        return OVRIG_OK;
    }

    ovrig_status_t SetOverlay(const ovrig_overlay_draw_list_t &) override
    {
        return OVRIG_OK;
    }

    ovrig_status_t Frame() override
    {
        // A frame serves every queued pick. Nothing is drawn, so nothing is hit.
        for (auto &entry : _picks) {
            entry.second = true;
        }
        return OVRIG_OK;
    }

    ovrig_status_t EnqueuePick(float, float, float, float,
                               uint32_t ticket) override
    {
        _picks.emplace(ticket, false);
        return OVRIG_OK;
    }

    ovrig_status_t FetchPick(uint32_t ticket,
                             std::vector<ovrig_pick_hit_t> *) override
    {
        const auto it = _picks.find(ticket);
        if (it == _picks.end()) {
            SetLastError("null backend: unknown pick ticket");
            return OVRIG_NOT_FOUND;
        }
        if (!it->second) {
            return OVRIG_PENDING;
        }
        _picks.erase(it);
        return OVRIG_OK;
    }

    ovrig_status_t SetSelection(uint32_t group,
                                const std::vector<std::string> &paths) override
    {
        for (const std::string &path : paths) {
            if (group == 0) {
                _selection.erase(path);
            } else {
                _selection[path] = group;
            }
        }
        return OVRIG_OK;
    }

    ovrig_status_t SetSelectionStyle(uint32_t, ovrig_rgba_t, ovrig_rgba_t,
                                     float) override
    {
        return OVRIG_OK;
    }

    ovrig_status_t MapPoints(const std::string &, ovrig_memory_t,
                             ovrig_generation_t,
                             ovrig_mapped_points_t *) override
    {
        SetLastError("null backend: no scene store to map");
        return OVRIG_UNAVAILABLE;
    }

    ovrig_status_t UnmapPoints(uint64_t, void *) override
    {
        return OVRIG_NOT_FOUND;
    }

private:
    uint32_t _width;
    uint32_t _height;
    ovrig_camera_t _camera{};
    ovrig_generation_t _pendingGeneration = 0;
    std::map<uint32_t, bool> _picks;
    std::map<std::string, uint32_t> _selection;
};

} // namespace

bool
NullAvailable()
{
    return true;
}

std::unique_ptr<Backend>
CreateNull(const ovrig_render_desc_t &desc)
{
    return std::make_unique<NullBackend>(desc);
}

} // namespace ovrig::render
