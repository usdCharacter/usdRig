// ovrig/scene.h. The path table is real; the stage, RigExec and authoring
// calls answer OVRIG_UNIMPLEMENTED until milestone 2 brings the USD adapter
// (src/usd/, built only with RIGEXEC_WITH_USD) over RigExecRigEvaluator, the
// background scheduler and rigExecAuthoring. Evaluation will keep RigExec's
// rules: nothing is authored except through ovrig_edit_* transactions.
#include "ovrig/scene.h"

#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

struct ovrig_scene {
    std::string rootLayer;
    // Path table: id - 1 indexes texts; 0 stays invalid.
    std::vector<std::string> texts;
    std::unordered_map<std::string, ovrig_path_id_t> ids;
};

namespace {

thread_local std::string tLastError;

ovrig_status_t Fail(ovrig_status_t status, std::string message)
{
    tLastError = std::move(message);
    return status;
}

ovrig_status_t Unimplemented(const char *call)
{
    return Fail(OVRIG_UNIMPLEMENTED, std::string(call) + ": not implemented yet (milestone 2)");
}

}  // namespace

extern "C" {

ovrig_str_t ovrig_scene_last_error(void)
{
    return ovrig_str_t{tLastError.data(), tLastError.size()};
}

ovrig_status_t ovrig_scene_open(const ovrig_scene_desc_t *desc, ovrig_scene_t **out_scene)
{
    if (!desc || !out_scene || !desc->root_layer.data || desc->root_layer.size == 0) {
        return Fail(OVRIG_INVALID_ARGUMENT, "ovrig_scene_open: missing root layer");
    }
    *out_scene = nullptr;
    if (desc->abi_version != OVRIG_ABI_VERSION) {
        return Fail(OVRIG_ABI_MISMATCH, "ovrig_scene_open: ABI version mismatch");
    }
    auto scene = std::make_unique<ovrig_scene>();
    scene->rootLayer.assign(desc->root_layer.data, desc->root_layer.size);
    // Ownership passes to the caller until ovrig_scene_close.
    *out_scene = scene.release();
    return OVRIG_OK;
}

void ovrig_scene_close(ovrig_scene_t *scene)
{
    std::unique_ptr<ovrig_scene> owned(scene);
}

ovrig_status_t ovrig_scene_path_id(ovrig_scene_t *scene, ovrig_str_t path_text,
                                   ovrig_path_id_t *out_id)
{
    if (!scene || !out_id || !path_text.data || path_text.size == 0 || path_text.data[0] != '/') {
        return Fail(OVRIG_INVALID_ARGUMENT, "ovrig_scene_path_id: not an absolute path");
    }
    std::string text(path_text.data, path_text.size);
    const auto it = scene->ids.find(text);
    if (it != scene->ids.end()) {
        *out_id = it->second;
        return OVRIG_OK;
    }
    scene->texts.push_back(text);
    const ovrig_path_id_t id = scene->texts.size();
    scene->ids.emplace(std::move(text), id);
    *out_id = id;
    return OVRIG_OK;
}

ovrig_status_t ovrig_scene_path_text(ovrig_scene_t *scene, ovrig_path_id_t id,
                                     ovrig_str_t *out_text)
{
    if (!scene || !out_text) {
        return OVRIG_INVALID_ARGUMENT;
    }
    if (id == OVRIG_INVALID_PATH_ID || id > scene->texts.size()) {
        return Fail(OVRIG_NOT_FOUND, "ovrig_scene_path_text: unknown id");
    }
    const std::string &text = scene->texts[id - 1];
    *out_text = ovrig_str_t{text.data(), text.size()};
    return OVRIG_OK;
}

ovrig_status_t ovrig_scene_time_range(ovrig_scene_t *, ovrig_time_range_t *)
{
    return Unimplemented("ovrig_scene_time_range");
}

ovrig_status_t ovrig_scene_set_time(ovrig_scene_t *, double)
{
    return Unimplemented("ovrig_scene_set_time");
}

ovrig_status_t ovrig_scene_acquire_pose(ovrig_scene_t *, ovrig_pose_packet_t *)
{
    return Unimplemented("ovrig_scene_acquire_pose");
}

void ovrig_scene_release_pose(ovrig_scene_t *, const ovrig_pose_packet_t *) {}

ovrig_status_t ovrig_scene_set_overrides(ovrig_scene_t *, const ovrig_value_override_t *,
                                         uint32_t)
{
    return Unimplemented("ovrig_scene_set_overrides");
}

ovrig_status_t ovrig_scene_frame_states(ovrig_scene_t *, double, double, ovrig_frame_state_t *,
                                        uint32_t)
{
    return Unimplemented("ovrig_scene_frame_states");
}

ovrig_status_t ovrig_scene_rig_count(ovrig_scene_t *, uint32_t *)
{
    return Unimplemented("ovrig_scene_rig_count");
}

ovrig_status_t ovrig_scene_rig_root(ovrig_scene_t *, uint32_t, ovrig_path_id_t *)
{
    return Unimplemented("ovrig_scene_rig_root");
}

ovrig_status_t ovrig_scene_mover_count(ovrig_scene_t *, ovrig_path_id_t, uint32_t *)
{
    return Unimplemented("ovrig_scene_mover_count");
}

ovrig_status_t ovrig_scene_mover_info(ovrig_scene_t *, ovrig_path_id_t, uint32_t,
                                      ovrig_mover_info_t *)
{
    return Unimplemented("ovrig_scene_mover_info");
}

ovrig_status_t ovrig_scene_layer_count(ovrig_scene_t *, uint32_t *)
{
    return Unimplemented("ovrig_scene_layer_count");
}

ovrig_status_t ovrig_scene_layer_identifier(ovrig_scene_t *, uint32_t, ovrig_str_t *)
{
    return Unimplemented("ovrig_scene_layer_identifier");
}

ovrig_status_t ovrig_scene_set_edit_target(ovrig_scene_t *, uint32_t)
{
    return Unimplemented("ovrig_scene_set_edit_target");
}

ovrig_status_t ovrig_scene_set_layer_muted(ovrig_scene_t *, uint32_t, bool)
{
    return Unimplemented("ovrig_scene_set_layer_muted");
}

ovrig_status_t ovrig_scene_begin_edit(ovrig_scene_t *, ovrig_str_t, ovrig_edit_t **out_edit)
{
    if (out_edit) {
        *out_edit = nullptr;
    }
    return Unimplemented("ovrig_scene_begin_edit");
}

ovrig_status_t ovrig_edit_set_doubles(ovrig_edit_t *, ovrig_path_id_t, double, const double *,
                                      uint32_t)
{
    return Unimplemented("ovrig_edit_set_doubles");
}

ovrig_status_t ovrig_edit_set_string(ovrig_edit_t *, ovrig_path_id_t, ovrig_str_t)
{
    return Unimplemented("ovrig_edit_set_string");
}

ovrig_status_t ovrig_edit_set_targets(ovrig_edit_t *, ovrig_path_id_t, const ovrig_path_id_t *,
                                      uint32_t)
{
    return Unimplemented("ovrig_edit_set_targets");
}

ovrig_status_t ovrig_edit_define_prim(ovrig_edit_t *, ovrig_str_t, ovrig_str_t)
{
    return Unimplemented("ovrig_edit_define_prim");
}

ovrig_status_t ovrig_edit_remove_prim(ovrig_edit_t *, ovrig_path_id_t)
{
    return Unimplemented("ovrig_edit_remove_prim");
}

ovrig_status_t ovrig_edit_commit(ovrig_edit_t *)
{
    return Unimplemented("ovrig_edit_commit");
}

void ovrig_edit_cancel(ovrig_edit_t *) {}

ovrig_status_t ovrig_scene_undo(ovrig_scene_t *)
{
    return Unimplemented("ovrig_scene_undo");
}

ovrig_status_t ovrig_scene_redo(ovrig_scene_t *)
{
    return Unimplemented("ovrig_scene_redo");
}

ovrig_status_t ovrig_scene_poll_changes(ovrig_scene_t *scene, ovrig_change_t *, uint32_t,
                                        uint32_t *out_count)
{
    if (!scene || !out_count) {
        return OVRIG_INVALID_ARGUMENT;
    }
    *out_count = 0;
    return OVRIG_OK;
}

}  // extern "C"
