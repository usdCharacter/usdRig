// The scene library's contract on examples/ArmRig.usda, through its C header
// only: rigs and movers, pose packets and their generations, overrides and
// the control frame's convention, keys, edits with undo and redo, layers and
// change notices. With docs/examples/picker.usda as a second argument it also
// reads that stage's control picker, and with examples/biped/Biped_stack.usda
// as a third it switches a limb between IK and FK, matched.
#include "ovrig/scene.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

// The Rust mirror in ovrig-sys asserts the same sizes.
static_assert(sizeof(void *) != 8 || sizeof(ovrig_stack_opinion_t) == 168,
              "ovrig_stack_opinion_t layout");
static_assert(sizeof(void *) != 8 || sizeof(ovrig_text_layer_t) == 56,
              "ovrig_text_layer_t layout");
static_assert(sizeof(void *) != 8 || sizeof(ovrig_text_result_t) == 32,
              "ovrig_text_result_t layout");
static_assert(sizeof(void *) != 8 || sizeof(ovrig_arc_t) == 104,
              "ovrig_arc_t layout");
static_assert(sizeof(void *) != 8 || sizeof(ovrig_new_arc_t) == 80,
              "ovrig_new_arc_t layout");
static_assert(sizeof(void *) != 8 || sizeof(ovrig_channel_t) == 80,
              "ovrig_channel_t layout");
static_assert(sizeof(ovrig_touch_region_t) == 80,
              "ovrig_touch_region_t layout");
static_assert(sizeof(ovrig_touch_mesh_t) == 56, "ovrig_touch_mesh_t layout");
static_assert(sizeof(ovrig_touch_hit_t) == 24, "ovrig_touch_hit_t layout");
static_assert(sizeof(ovrig_mesh_hit_t) == 56, "ovrig_mesh_hit_t layout");
static_assert(sizeof(void *) != 8 || sizeof(ovrig_subset_t) == 88,
              "ovrig_subset_t layout");
static_assert(sizeof(void *) != 8 || sizeof(ovrig_deformer_t) == 48,
              "ovrig_deformer_t layout");
static_assert(sizeof(void *) != 8 || sizeof(ovrig_operator_type_t) == 56,
              "ovrig_operator_type_t layout");
static_assert(sizeof(ovrig_touch_face_t) == 24, "ovrig_touch_face_t layout");
static_assert(sizeof(ovrig_pose_interpolator_t) == 32,
              "ovrig_pose_interpolator_t layout");
static_assert(sizeof(ovrig_pose_t) == 32, "ovrig_pose_t layout");
static_assert(sizeof(ovrig_pose_reader_t) == 72, "ovrig_pose_reader_t layout");
static_assert(sizeof(ovrig_anim_layer_t) == 56, "ovrig_anim_layer_t layout");
static_assert(sizeof(ovrig_curve_info_t) == 24, "ovrig_curve_info_t layout");
static_assert(sizeof(ovrig_key_t) == 64, "ovrig_key_t layout");
static_assert(sizeof(void *) != 8 || sizeof(ovrig_curve_op_t) == 96,
              "ovrig_curve_op_t layout");

namespace {

int gFailures = 0;

// The last check reached, so a crash says where it happened.
const char *volatile gLastCheck = "none yet";

extern "C" void
OnCrash(int signal)
{
    std::fputs("CRASH after the check: ", stderr);
    std::fputs(gLastCheck, stderr);
    std::fputs("\n", stderr);
    std::signal(signal, SIG_DFL);
    std::raise(signal);
}

// A prim path's parent, as text.
std::string
ParentOf(const std::string &path)
{
    return path.substr(0, path.rfind('/'));
}

void
Check(bool ok, const char *what)
{
    gLastCheck = what;
    if (!ok) {
        std::fprintf(stderr, "FAIL: %s\n", what);
        const ovrig_str_t error = ovrig_scene_last_error();
        if (error.size) {
            std::fprintf(stderr, "  last error: %.*s\n", int(error.size),
                         error.data);
        }
        ++gFailures;
    }
}

ovrig_str_t
Str(const char *text)
{
    return ovrig_str_t{text, std::strlen(text)};
}

ovrig_path_id_t
Id(ovrig_scene_t *scene, const char *path)
{
    ovrig_path_id_t id = OVRIG_INVALID_PATH_ID;
    ovrig_scene_path_id(scene, Str(path), &id);
    return id;
}

std::string
Text(ovrig_scene_t *scene, ovrig_path_id_t id)
{
    ovrig_str_t text{nullptr, 0};
    if (ovrig_scene_path_text(scene, id, &text) != OVRIG_OK) {
        return std::string();
    }
    return std::string(text.data, text.size);
}

bool
Near(const double *a, const double *b, int n, double tolerance = 1e-6)
{
    for (int i = 0; i < n; ++i) {
        if (!(std::abs(a[i] - b[i]) <= tolerance)) {
            return false;
        }
    }
    return true;
}

// The world matrix the packet holds for one prim, or false.
bool
PacketMatrix(const ovrig_pose_packet_t &packet, ovrig_path_id_t prim,
             double out[16])
{
    for (uint32_t i = 0; i < packet.xform_count; ++i) {
        if (packet.xform_prims[i] == prim) {
            std::memcpy(out, packet.xform_matrices + 16 * i,
                        16 * sizeof(double));
            return true;
        }
    }
    return false;
}

std::vector<double>
Keys(ovrig_scene_t *scene, ovrig_path_id_t prim)
{
    uint32_t count = 0;
    ovrig_scene_key_times(scene, &prim, 1, nullptr, 0, &count);
    std::vector<double> times(count);
    ovrig_scene_key_times(scene, &prim, 1, times.data(), count, &count);
    return times;
}

bool
Has(const std::vector<double> &times, double t)
{
    for (double v : times) {
        if (v == t) {
            return true;
        }
    }
    return false;
}

bool
EndsWith(const std::string &text, const char *suffix)
{
    const size_t n = std::strlen(suffix);
    return text.size() >= n && text.compare(text.size() - n, n, suffix) == 0;
}

std::string
Of(ovrig_str_t s)
{
    return std::string(s.data ? s.data : "", s.size);
}

ovrig_curve_info_t
Curve(ovrig_scene_t *scene, ovrig_path_id_t attribute)
{
    ovrig_curve_info_t info{};
    ovrig_scene_curve(scene, attribute, &info);
    return info;
}

std::vector<ovrig_key_t>
CurveKeys(ovrig_scene_t *scene, ovrig_path_id_t attribute)
{
    uint32_t count = 0;
    ovrig_scene_curve_keys(scene, attribute, nullptr, 0, &count);
    std::vector<ovrig_key_t> keys(count);
    ovrig_scene_curve_keys(scene, attribute, keys.data(), count, &count);
    keys.resize(count);
    return keys;
}

// One curve edit, committed on its own.
ovrig_status_t
EditCurve(ovrig_scene_t *scene, ovrig_path_id_t attribute,
          const ovrig_curve_op_t &op)
{
    ovrig_edit_t *edit = nullptr;
    if (ovrig_scene_begin_edit(scene, Str("Curve"), &edit) != OVRIG_OK) {
        return OVRIG_ERROR;
    }
    const ovrig_status_t queued = ovrig_edit_curve(edit, attribute, &op);
    if (queued != OVRIG_OK) {
        ovrig_edit_cancel(edit);
        return queued;
    }
    return ovrig_edit_commit(edit);
}

ovrig_curve_op_t
CurveOp(ovrig_curve_op_kind_t kind, const double *times = nullptr,
        uint32_t count = 0)
{
    ovrig_curve_op_t op{};
    op.kind = kind;
    op.times = times;
    op.time_count = count;
    op.pre_extrapolation = OVRIG_EXTRAP_OTHER;
    op.post_extrapolation = OVRIG_EXTRAP_OTHER;
    return op;
}

// The graph editor's edits on examples/ArmRig.usda: a spline made from
// nothing and keyed, moved, shaped and cleared; time samples that stay
// samples.
// The stage's frame range is typed on the timeline: authored in the root
// layer whatever the edit target, one undo step.
void
CheckTimeRange(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the arm rig opens for its range");
        return;
    }
    auto range = [&] {
        ovrig_time_range_t out{};
        ovrig_scene_time_range(scene, &out);
        return std::pair{out.start, out.end};
    };
    auto set = [&](double start, double end) {
        ovrig_edit_t *edit = nullptr;
        if (ovrig_scene_begin_edit(scene, Str("Frame range"), &edit) !=
            OVRIG_OK) {
            return OVRIG_ERROR;
        }
        const ovrig_status_t queued =
            ovrig_edit_set_time_range(edit, start, end);
        if (queued != OVRIG_OK) {
            ovrig_edit_cancel(edit);
            return queued;
        }
        return ovrig_edit_commit(edit);
    };
    const auto before = range();
    Check(set(5.0, 150.0) == OVRIG_OK && range() == std::pair{5.0, 150.0},
          "the range is authored");
    Check(ovrig_scene_undo(scene) == OVRIG_OK && range() == before,
          "the range undoes as one step");
    Check(set(20.0, 10.0) == OVRIG_INVALID_ARGUMENT && range() == before,
          "a start after the end is refused");
    ovrig_scene_close(scene);
}

void
CheckCurves(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the arm rig opens for curves");
        return;
    }
    ovrig_path_id_t shoulder = Id(scene, "/ArmAsset/Rig/Controls/ShoulderFK");
    const ovrig_path_id_t rz =
        Id(scene, "/ArmAsset/Rig/Controls/ShoulderFK.avars:rz");
    ovrig_path_id_t ty =
        Id(scene, "/ArmAsset/Rig/Controls/ShoulderFK.avars:ty");

    ovrig_curve_info_t info = Curve(scene, rz);
    Check(info.editable && info.source == OVRIG_CURVE_NONE &&
              info.key_count == 0,
          "an unanimated avar has an editable, empty curve");

    // A spline from nothing: the insert keys the avar's own value.
    ovrig_curve_op_t op = CurveOp(OVRIG_CURVE_INSERT_KEY);
    op.time = 1.0;
    Check(EditCurve(scene, rz, op) == OVRIG_OK, "a key inserts");
    info = Curve(scene, rz);
    Check(info.source == OVRIG_CURVE_SPLINE && info.key_count == 1 &&
              info.tangents,
          "the insert makes a spline");
    const double twenty = 20.0;
    ovrig_edit_t *edit = nullptr;
    ovrig_scene_begin_edit(scene, Str("Key rz"), &edit);
    ovrig_edit_set_doubles(edit, rz, 10.0, &twenty, 1);
    Check(ovrig_edit_commit(edit) == OVRIG_OK, "a timed set commits");
    Check(Keys(scene, rz) == std::vector<double>{1.0, 10.0},
          "a timed set keys the spline");
    Check(Curve(scene, rz).source == OVRIG_CURVE_SPLINE,
          "the spline stays a spline");
    std::vector<ovrig_key_t> keys = CurveKeys(scene, rz);
    Check(keys.size() == 2 && keys[0].value == 0.0 && keys[1].value == 20.0 &&
              keys[1].pre_auto && keys[1].post_auto &&
              keys[0].next_interp == OVRIG_INTERP_CURVE && !keys[1].broken,
          "new keys ease into a curved segment");
    double values[10];
    Check(ovrig_scene_curve_values(scene, rz, 1.0, 10.0, 10, values) ==
              OVRIG_OK,
          "the curve samples");
    bool rising = values[0] == 0.0 && std::abs(values[9] - 20.0) < 1e-9;
    for (int i = 1; i < 10; ++i) {
        rising = rising && values[i] >= values[i - 1];
    }
    Check(rising, "the curve rises from the first key to the second");
    Check(ovrig_scene_curve_values(scene, rz, 1.0, 10.0, 1, values) ==
              OVRIG_INVALID_ARGUMENT,
          "one value is not a curve");

    // A previewed edit at other frames: held as it is, or keyed where the
    // playhead is so the curve carries it there.
    {
        const auto at = [&](double time, double keyTime) {
            ovrig_pose_packet_t packet{};
            Check(ovrig_scene_pose_keyed(scene, time, keyTime, &packet) ==
                      OVRIG_OK,
                  "a keyed pose evaluates");
            return std::vector<double>(packet.xform_matrices,
                                       packet.xform_matrices +
                                           packet.xform_count * 16);
        };
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const auto differ = [](const std::vector<double> &a,
                               const std::vector<double> &b) {
            return a.size() == b.size() && !a.empty() &&
                   !Near(a.data(), b.data(), a.size(), 1e-6);
        };
        ovrig_scene_set_time(scene, 10.0);
        ovrig_pose_packet_t shown{};
        ovrig_scene_acquire_pose(scene, &shown);
        ovrig_scene_release_pose(scene, &shown);
        const std::vector<double> first = at(1.0, nan);
        const std::vector<double> middle = at(5.0, nan);
        const double sixty = 60.0;
        const ovrig_value_override_t over{rz, &sixty, 1};
        Check(ovrig_scene_set_overrides(scene, &over, 1) == OVRIG_OK &&
                  ovrig_scene_acquire_pose(scene, &shown) == OVRIG_OK,
              "the drag previews");
        ovrig_scene_release_pose(scene, &shown);
        Check(differ(at(1.0, nan), first),
              "a held override shows at every frame");
        const std::vector<double> keyedFirst = at(1.0, 10.0);
        Check(keyedFirst.size() == first.size() &&
                  Near(keyedFirst.data(), first.data(), first.size(), 1e-9),
              "keyed at 10 it leaves the key at 1 alone");
        const std::vector<double> keyedMiddle = at(5.0, 10.0);
        Check(differ(keyedMiddle, middle) && differ(keyedMiddle, at(5.0, nan)),
              "between the keys the curve carries part of it");
        Check(ovrig_scene_acquire_pose(scene, &shown) == OVRIG_PENDING,
              "the displayed preview is not disturbed");
        // The same key previewed from another frame: the pose there, the
        // one being looked at, is held as it is.
        ovrig_scene_set_overrides(scene, nullptr, 0);
        ovrig_scene_set_time(scene, 5.0);
        Check(ovrig_scene_set_overrides_keyed(scene, &over, 1, 10.0) ==
                      OVRIG_OK &&
                  ovrig_scene_acquire_pose(scene, &shown) == OVRIG_OK &&
                  shown.xform_count * 16 == middle.size() &&
                  Near(shown.xform_matrices, middle.data(), int(middle.size()),
                       1e-9),
              "overrides keyed at 10 leave the pose at 5, the scene's time");
        ovrig_scene_release_pose(scene, &shown);
        const std::vector<double> farFirst = at(1.0, nan);
        Check(Near(farFirst.data(), first.data(), int(first.size()), 1e-9),
              "and another frame is read under the same key");
        ovrig_scene_set_time(scene, 10.0);
        ovrig_scene_set_overrides(scene, nullptr, 0);
        const std::vector<double> after = at(5.0, 10.0);
        Check(Near(after.data(), middle.data(), middle.size(), 1e-9) &&
                  Keys(scene, rz) == std::vector<double>{1.0, 10.0},
              "nothing was authored");
    }

    // A move stops short of a key that stays.
    const double ten = 10.0;
    const double one_frame = 1.0;
    op = CurveOp(OVRIG_CURVE_MOVE_KEYS, &ten, 1);
    op.dt = -12.0;
    op.snap = true;
    Check(EditCurve(scene, rz, op) == OVRIG_OK, "the key moves");
    Check(Keys(scene, rz) == std::vector<double>{1.0, 2.0},
          "the moved key stops a frame after its neighbour");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              Keys(scene, rz) == std::vector<double>{1.0, 10.0},
          "the move undoes");
    const double nowhere = 5.0;
    op = CurveOp(OVRIG_CURVE_DELETE_KEYS, &nowhere, 1);
    Check(EditCurve(scene, rz, op) == OVRIG_INVALID_ARGUMENT,
          "a time with no key is refused");

    // A dragged handle: one side's slope and length. The preview shows it
    // without authoring; the edit authors the same thing.
    const std::vector<ovrig_key_t> eased = CurveKeys(scene, rz);
    op = CurveOp(OVRIG_CURVE_SET_TANGENT, &one_frame, 1);
    op.side = OVRIG_SIDE_OUT;
    op.value = 5.0;
    op.width = 2.0;
    double shown[10];
    ovrig_key_t previewed[4];
    uint32_t previewed_count = 0;
    Check(ovrig_scene_curve_preview(scene, rz, &op, 1.0, 10.0, 10, shown,
                                    previewed, 4,
                                    &previewed_count) == OVRIG_OK &&
              previewed_count == 2 && previewed[0].post_slope == 5.0 &&
              previewed[0].post_width == 2.0 && !previewed[0].post_auto,
          "a preview gives the keys the edit would make");
    Check(CurveKeys(scene, rz)[0].post_auto &&
              ovrig_scene_curve_values(scene, rz, 1.0, 10.0, 10, values) ==
                  OVRIG_OK &&
              shown[0] == values[0] && std::abs(shown[1] - values[1]) > 1e-6,
          "a preview authors nothing, and its curve differs");
    // The same edit shown in the pose: every frame reads the edited curve.
    {
        const auto at = [&](double time) {
            ovrig_pose_packet_t packet{};
            Check(ovrig_scene_pose_at(scene, time, &packet) == OVRIG_OK,
                  "a pose evaluates under a curve preview");
            return std::vector<double>(packet.xform_matrices,
                                       packet.xform_matrices +
                                           packet.xform_count * 16);
        };
        const auto same = [](const std::vector<double> &a,
                             const std::vector<double> &b) {
            return a.size() == b.size() && !a.empty() &&
                   Near(a.data(), b.data(), a.size(), 1e-9);
        };
        const std::vector<double> key = at(1.0);
        const std::vector<double> between = at(3.0);
        Check(ovrig_scene_preview_curves(scene, &rz, &op, 1) == OVRIG_OK,
              "a curve edit previews");
        Check(same(at(1.0), key) && !same(at(3.0), between),
              "the previewed tangent moves the pose between the keys only");
        ovrig_scene_set_time(scene, 3.0);
        ovrig_pose_packet_t shown{};
        Check(ovrig_scene_acquire_pose(scene, &shown) == OVRIG_OK &&
                  shown.xform_count * 16 == between.size() &&
                  !Near(shown.xform_matrices, between.data(),
                        int(between.size()), 1e-9),
              "the displayed pose follows the preview to another time");
        ovrig_scene_release_pose(scene, &shown);
        Check(ovrig_scene_preview_curves(scene, nullptr, nullptr, 0) ==
                      OVRIG_OK &&
                  same(at(3.0), between) && CurveKeys(scene, rz)[0].post_auto,
              "ending the preview leaves the curve as it was");
        ovrig_scene_set_time(scene, 10.0);
    }
    Check(EditCurve(scene, rz, op) == OVRIG_OK, "a tangent sets");
    keys = CurveKeys(scene, rz);
    Check(keys[0].post_slope == 5.0 && keys[0].post_width == 2.0 &&
              !keys[0].post_auto && keys[0].pre_slope == 5.0 &&
              !keys[0].pre_auto && !keys[0].broken,
          "a unified key's other side takes the slope");
    Check(ovrig_scene_curve_values(scene, rz, 1.0, 10.0, 10, values) ==
                  OVRIG_OK &&
              std::abs(values[1] - shown[1]) < 1e-9 &&
              std::abs(values[5] - shown[5]) < 1e-9,
          "the edit draws what the preview drew");
    op.value = 3.0;
    op.width = std::numeric_limits<double>::quiet_NaN();
    Check(EditCurve(scene, rz, op) == OVRIG_OK &&
              CurveKeys(scene, rz)[0].post_slope == 3.0 &&
              CurveKeys(scene, rz)[0].post_width == 2.0,
          "a slope alone keeps the length");
    op = CurveOp(OVRIG_CURVE_BREAK, &one_frame, 1);
    Check(EditCurve(scene, rz, op) == OVRIG_OK, "the key breaks");
    op = CurveOp(OVRIG_CURVE_SET_TANGENT, &one_frame, 1);
    op.side = OVRIG_SIDE_IN;
    op.value = -1.0;
    op.width = 0.5;
    Check(EditCurve(scene, rz, op) == OVRIG_OK, "the in side sets");
    keys = CurveKeys(scene, rz);
    Check(keys[0].pre_slope == -1.0 && keys[0].pre_width == 0.5 &&
              keys[0].post_slope == 3.0 && keys[0].post_width == 2.0 &&
              keys[0].broken,
          "a broken key's sides move apart");
    op.side = OVRIG_SIDE_BOTH;
    Check(EditCurve(scene, rz, op) == OVRIG_INVALID_ARGUMENT,
          "a handle is one side's");

    // The curve type: Hermite drops the handle lengths, Bezier keeps them.
    Check(!Curve(scene, rz).hermite, "a new spline is Bezier");
    double bezier[10];
    ovrig_scene_curve_values(scene, rz, 1.0, 10.0, 10, bezier);
    op = CurveOp(OVRIG_CURVE_SET_TYPE);
    op.hermite = true;
    Check(EditCurve(scene, rz, op) == OVRIG_OK && Curve(scene, rz).hermite,
          "the curve turns Hermite");
    Check(ovrig_scene_curve_values(scene, rz, 1.0, 10.0, 10, values) ==
                  OVRIG_OK &&
              values[0] == bezier[0] && std::abs(values[1] - bezier[1]) > 1e-6,
          "a Hermite curve ignores the handle lengths");
    Check(CurveKeys(scene, rz).size() == 2 &&
              CurveKeys(scene, rz)[0].post_slope == 3.0,
          "the keys and slopes stay");
    Check(ovrig_scene_undo(scene) == OVRIG_OK && !Curve(scene, rz).hermite &&
              ovrig_scene_curve_values(scene, rz, 1.0, 10.0, 10, values) ==
                  OVRIG_OK &&
              std::abs(values[1] - bezier[1]) < 1e-9,
          "the type undoes");

    // Dual-valued keys: arrive at one value, leave at another.
    op = CurveOp(OVRIG_CURVE_SET_PRE_VALUE, &ten, 1);
    op.value = 7.0;
    Check(EditCurve(scene, rz, op) == OVRIG_OK, "a pre-value sets");
    keys = CurveKeys(scene, rz);
    Check(keys[1].dual && keys[1].pre_value == 7.0 && keys[1].value == 20.0,
          "the key arrives at 7 and leaves at 20");
    Check(ovrig_scene_curve_values(scene, rz, 9.999, 10.0, 2, values) ==
                  OVRIG_OK &&
              std::abs(values[0] - 7.0) < 0.1 && values[1] == 20.0,
          "the curve arrives at the pre-value");
    op = CurveOp(OVRIG_CURVE_MOVE_PRE, &ten, 1);
    op.dv = 1.5;
    Check(EditCurve(scene, rz, op) == OVRIG_OK, "the pre-value moves");
    keys = CurveKeys(scene, rz);
    Check(keys[1].pre_value == 8.5 && keys[1].value == 20.0 &&
              keys[1].time == 10.0,
          "only the arriving value moved");
    op = CurveOp(OVRIG_CURVE_SINGLE, &ten, 1);
    Check(EditCurve(scene, rz, op) == OVRIG_OK &&
              !CurveKeys(scene, rz)[1].dual &&
              CurveKeys(scene, rz)[1].pre_value == 20.0,
          "single makes it one value again");

    // Replace puts a whole curve back, as swapping a buffer curve does.
    op = CurveOp(OVRIG_CURVE_REPLACE);
    op.keys = eased.data();
    op.key_count = uint32_t(eased.size());
    Check(EditCurve(scene, rz, op) == OVRIG_OK, "the curve is replaced");
    keys = CurveKeys(scene, rz);
    Check(keys.size() == 2 && keys[0].post_auto && keys[0].pre_auto &&
              !keys[0].broken && keys[1].value == 20.0 && !keys[1].dual &&
              keys[0].next_interp == OVRIG_INTERP_CURVE,
          "the replaced curve is the one that was kept");
    ovrig_key_t unordered[2] = {eased[1], eased[0]};
    op.keys = unordered;
    Check(EditCurve(scene, rz, op) == OVRIG_INVALID_ARGUMENT,
          "keys out of order are refused");

    // Tangents: flat, broken and unified again.
    op = CurveOp(OVRIG_CURVE_TANGENTS, &ten, 1);
    op.tangent = OVRIG_TANGENT_FLAT;
    Check(EditCurve(scene, rz, op) == OVRIG_OK, "the tangents flatten");
    keys = CurveKeys(scene, rz);
    Check(keys.size() == 2 && keys[1].pre_slope == 0.0 &&
              keys[1].post_slope == 0.0 && !keys[1].pre_auto && !keys[1].broken,
          "a flat key has zero, locked slopes");
    op = CurveOp(OVRIG_CURVE_BREAK, &ten, 1);
    Check(EditCurve(scene, rz, op) == OVRIG_OK &&
              CurveKeys(scene, rz)[1].broken,
          "break unlocks the tangents");
    op = CurveOp(OVRIG_CURVE_UNIFY, &ten, 1);
    Check(EditCurve(scene, rz, op) == OVRIG_OK &&
              !CurveKeys(scene, rz)[1].broken,
          "unify locks them again");
    op = CurveOp(OVRIG_CURVE_TANGENTS, &ten, 1);
    op.tangent = OVRIG_TANGENT_STEP;
    op.side = OVRIG_SIDE_IN;
    Check(EditCurve(scene, rz, op) == OVRIG_OK &&
              CurveKeys(scene, rz)[0].next_interp == OVRIG_INTERP_HELD,
          "a stepped in side holds the segment before the key");
    op = CurveOp(OVRIG_CURVE_EXTRAPOLATE);
    op.pre_extrapolation = OVRIG_EXTRAP_CYCLE;
    op.post_extrapolation = OVRIG_EXTRAP_LINEAR;
    Check(EditCurve(scene, rz, op) == OVRIG_OK, "the ends extrapolate");
    info = Curve(scene, rz);
    Check(info.pre_extrapolation == OVRIG_EXTRAP_CYCLE &&
              info.post_extrapolation == OVRIG_EXTRAP_LINEAR,
          "the extrapolation reads back");

    // Deleting every key gives the avar its own value back.
    const double both[2] = {1.0, 10.0};
    op = CurveOp(OVRIG_CURVE_DELETE_KEYS, both, 2);
    Check(EditCurve(scene, rz, op) == OVRIG_OK, "every key deletes");
    info = Curve(scene, rz);
    Check(info.source == OVRIG_CURVE_NONE && info.key_count == 0 &&
              Keys(scene, rz).empty(),
          "no keys leaves no animation");
    Check(ovrig_scene_undo(scene) == OVRIG_OK && Keys(scene, rz).size() == 2,
          "the delete undoes");

    // A value set at a time on a channel with no key is a spline knot.
    const double one = 1.0;
    edit = nullptr;
    ovrig_scene_begin_edit(scene, Str("Key ty"), &edit);
    ovrig_edit_set_doubles(edit, ty, 1.0, &one, 1);
    Check(ovrig_edit_commit(edit) == OVRIG_OK, "a first key commits");
    info = Curve(scene, ty);
    keys = CurveKeys(scene, ty);
    Check(info.source == OVRIG_CURVE_SPLINE && info.tangents &&
              keys.size() == 1 && keys[0].time == 1.0 && keys[0].value == 1.0 &&
              keys[0].next_interp == OVRIG_INTERP_CURVE,
          "a first key is a spline knot");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              Curve(scene, ty).source == OVRIG_CURVE_NONE,
          "and undoes to no animation");

    // A key set on a straight segment curves through it; the segment's old
    // ends still leave and arrive along the lines to the new key.
    const double nine = 9.0, seven = 7.0, at1 = 1.0, at5 = 5.0;
    edit = nullptr;
    ovrig_scene_begin_edit(scene, Str("Key ty"), &edit);
    ovrig_edit_set_doubles(edit, ty, 1.0, &one, 1);
    ovrig_edit_set_doubles(edit, ty, 9.0, &nine, 1);
    Check(ovrig_edit_commit(edit) == OVRIG_OK, "two keys commit");
    op = CurveOp(OVRIG_CURVE_TANGENTS, &at1, 1);
    op.tangent = OVRIG_TANGENT_LINEAR;
    op.side = OVRIG_SIDE_OUT;
    Check(EditCurve(scene, ty, op) == OVRIG_OK &&
              CurveKeys(scene, ty)[0].next_interp == OVRIG_INTERP_LINEAR,
          "the segment is made straight");
    edit = nullptr;
    ovrig_scene_begin_edit(scene, Str("Key ty"), &edit);
    ovrig_edit_set_doubles(edit, ty, 5.0, &seven, 1);
    Check(ovrig_edit_commit(edit) == OVRIG_OK, "a key between commits");
    keys = CurveKeys(scene, ty);
    Check(keys.size() == 3 && keys[0].next_interp == OVRIG_INTERP_CURVE &&
              keys[1].next_interp == OVRIG_INTERP_CURVE &&
              std::abs(keys[0].post_slope - 1.5) < 1e-9 &&
              std::abs(keys[2].pre_slope - 0.5) < 1e-9 && keys[1].pre_auto &&
              keys[1].post_auto,
          "a key on a straight segment curves through it");
    // A slope set on a straight side makes that side's segment a curve.
    op = CurveOp(OVRIG_CURVE_TANGENTS, &at5, 1);
    op.tangent = OVRIG_TANGENT_LINEAR;
    op.side = OVRIG_SIDE_OUT;
    EditCurve(scene, ty, op);
    op = CurveOp(OVRIG_CURVE_SET_TANGENT, &at5, 1);
    op.side = OVRIG_SIDE_OUT;
    op.value = 2.0;
    op.width = std::numeric_limits<double>::quiet_NaN();
    Check(EditCurve(scene, ty, op) == OVRIG_OK, "a slope sets on a line");
    keys = CurveKeys(scene, ty);
    Check(keys[1].next_interp == OVRIG_INTERP_CURVE &&
              keys[1].post_slope == 2.0 &&
              std::abs(keys[2].pre_slope - 0.5) < 1e-9,
          "and the line becomes a curve, straight at its far end");
    ovrig_scene_close(scene);
    scene = nullptr;

    // Time samples stay samples: the same rig under a layer that samples ty.
    const char *sampled = "testOvrigScene_samples.usda";
    std::string under(layer);
    std::replace(under.begin(), under.end(), '\\', '/');
    if (FILE *file = std::fopen(sampled, "wb")) {
        std::fprintf(file,
                     "#usda 1.0\n(\n    subLayers = [\n        @%s@\n    ]\n)\n"
                     "over \"ArmAsset\"\n{\nover \"Rig\"\n{\n"
                     "over \"Controls\"\n{\nover \"ShoulderFK\"\n{\n"
                     "double avars:ty.timeSamples = {\n1: 1,\n5: 3,\n}\n"
                     "}\n}\n}\n}\n",
                     under.c_str());
        std::fclose(file);
    }
    desc.root_layer = Str(sampled);
    const bool opened =
        ovrig_scene_open(&desc, &scene) == OVRIG_OK && scene != nullptr;
    if (!opened) {
        std::remove(sampled);
        Check(false, "the sampled arm rig opens");
        return;
    }
    shoulder = Id(scene, "/ArmAsset/Rig/Controls/ShoulderFK");
    ty = Id(scene, "/ArmAsset/Rig/Controls/ShoulderFK.avars:ty");
    info = Curve(scene, ty);
    Check(info.source == OVRIG_CURVE_SAMPLES && info.key_count == 2 &&
              !info.tangents,
          "samples read as a curve without tangents");
    const double five = 5.0;
    op = CurveOp(OVRIG_CURVE_TANGENTS, &five, 1);
    Check(EditCurve(scene, ty, op) == OVRIG_INVALID_ARGUMENT,
          "samples take no tangents");
    op = CurveOp(OVRIG_CURVE_SET_TYPE);
    op.hermite = true;
    Check(EditCurve(scene, ty, op) == OVRIG_INVALID_ARGUMENT,
          "samples have no curve type");
    op = CurveOp(OVRIG_CURVE_SET_PRE_VALUE, &five, 1);
    op.value = 2.0;
    Check(EditCurve(scene, ty, op) == OVRIG_INVALID_ARGUMENT,
          "samples arrive and leave at one value");
    op = CurveOp(OVRIG_CURVE_MOVE_KEYS, &five, 1);
    op.dt = 2.0;
    op.dv = 1.0;
    Check(EditCurve(scene, ty, op) == OVRIG_OK, "a sample moves");
    keys = CurveKeys(scene, ty);
    Check(Curve(scene, ty).source == OVRIG_CURVE_SAMPLES && keys.size() == 2 &&
              keys[1].time == 7.0 && keys[1].value == 4.0 &&
              keys[0].next_interp == OVRIG_INTERP_LINEAR,
          "the moved sample is still a sample");
    Check(Has(Keys(scene, shoulder), 7.0), "the control's keys follow");

    op = CurveOp(OVRIG_CURVE_INSERT_KEY);
    op.time = 1.0;
    Check(ovrig_scene_begin_edit(scene, Str("Prim"), &edit) == OVRIG_OK &&
              ovrig_edit_curve(edit, shoulder, &op) == OVRIG_INVALID_ARGUMENT,
          "a prim has no curve");
    ovrig_edit_cancel(edit);
    ovrig_scene_close(scene);
    std::remove(sampled);
}

// docs/examples/picker.usda: one picker, one panel, nine buttons.
void
CheckPicker(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the picker example opens");
        return;
    }
    uint32_t pickers = 0;
    Check(ovrig_scene_picker_count(scene, &pickers) == OVRIG_OK && pickers == 1,
          "one picker, found by schema");
    ovrig_picker_info_t info;
    Check(ovrig_scene_picker_info(scene, 0, &info) == OVRIG_OK &&
              Of(info.label) == "Arm" &&
              Text(scene, info.rig) == "/PickerAsset/Rig" &&
              info.panel_count == 1 && info.button_count == 9,
          "the picker names its rig, one panel and nine buttons");
    ovrig_picker_panel_t panel;
    Check(ovrig_scene_picker_panel(scene, 0, 0, &panel) == OVRIG_OK &&
              Of(panel.label) == "Body" && panel.size[0] == 200.0f &&
              panel.size[1] == 260.0f,
          "the panel's label and size");
    Check(ovrig_scene_picker_panel(scene, 0, 1, &panel) == OVRIG_NOT_FOUND,
          "no second panel");

    int select = 0, live = 0;
    bool sawSwitch = false, sawCommand = false, sawDecoration = false;
    bool sawMode = false;
    const ovrig_path_id_t dialId =
        Id(scene, "/PickerAsset/Rig/Controls/ArmParams.avars:ikfk");
    for (uint32_t i = 0; i < info.button_count; ++i) {
        ovrig_picker_button_t b;
        if (ovrig_scene_picker_button(scene, 0, i, &b) != OVRIG_OK) {
            Check(false, "every button reads");
            continue;
        }
        const std::string name = Text(scene, b.prim);
        select += b.kind == OVRIG_PICKER_SELECT;
        live += b.kind == OVRIG_PICKER_SELECT && b.live;
        if (b.kind == OVRIG_PICKER_SWITCH) {
            sawSwitch = true;
            Check(b.live && b.attribute == dialId &&
                      b.attribute_label_count == 2 &&
                      Of(b.attribute_labels[0]) == "FK" &&
                      Of(b.attribute_labels[1]) == "IK",
                  "the IK/FK switch edits the dial, labelled FK then IK");
        }
        if (b.kind == OVRIG_PICKER_COMMAND) {
            sawCommand = Of(b.command) == "zero_ctrls" && b.text.size == 0;
        }
        if (b.kind == OVRIG_PICKER_DECORATION) {
            sawDecoration = EndsWith(name, "/backdrop") && b.depth == -1.0f &&
                            Of(b.shape) == "roundedRectangle";
        }
        if (EndsWith(name, "/b_Elbow")) {
            sawMode = Of(b.mode) == "fk" && b.mode_dial == dialId &&
                      b.control_count == 1 &&
                      Text(scene, b.controls[0]) ==
                          "/PickerAsset/Rig/Controls/ElbowFK" &&
                      b.position[0] == 84.0f && b.size[1] == 22.0f;
        }
    }
    Check(select == 6 && live == 6, "six select buttons, all live");
    Check(sawSwitch, "a switch button");
    Check(sawCommand, "a command button with no text of its own");
    Check(sawDecoration, "the backdrop is a decoration");
    Check(sawMode, "the FK elbow button: its control, mode and dial");

    double value = -1.0;
    uint32_t count = 0;
    Check(ovrig_scene_attribute_value(scene, dialId, &value, 1, &count) ==
                  OVRIG_OK &&
              count == 1 && value == 0.0,
          "the dial reads 0 (FK)");
    Check(ovrig_scene_attribute_value(scene,
                                      Id(scene, "/PickerAsset/Rig/Controls"),
                                      &value, 1, &count) == OVRIG_NOT_FOUND,
          "a prim has no value");

    // The picker's commands: the rig's controls, their pose channels,
    // zeroing by clearing, and the controls' visibility.
    const ovrig_path_id_t rig = Id(scene, "/PickerAsset/Rig");
    ovrig_path_id_t controls[16];
    Check(ovrig_scene_controls(scene, rig, controls, 16, &count) == OVRIG_OK &&
              count == 6 &&
              Text(scene, controls[0]) == "/PickerAsset/Rig/Controls/ArmParams",
          "six controls under the rig, in stage order");
    Check(ovrig_scene_controls(scene, OVRIG_INVALID_PATH_ID, nullptr, 0,
                               &count) == OVRIG_OK &&
              count == 6,
          "the same six on the whole stage, counted without a buffer");
    const ovrig_path_id_t elbow =
        Id(scene, "/PickerAsset/Rig/Controls/ElbowFK");
    const ovrig_path_id_t rz =
        Id(scene, "/PickerAsset/Rig/Controls/ElbowFK.avars:rz");
    ovrig_path_id_t channels[64];
    Check(ovrig_scene_pose_channels(scene, elbow, true, channels, 64, &count) ==
                  OVRIG_OK &&
              count == 1 && channels[0] == rz,
          "the FK elbow's one authored pose channel is avars:rz");
    uint32_t all = 0;
    Check(ovrig_scene_pose_channels(scene, elbow, false, channels, 64, &all) ==
                  OVRIG_OK &&
              all > count,
          "its schema avars are pose channels too");
    bool config = false;
    for (uint32_t i = 0; i < std::min<uint32_t>(all, 64); ++i) {
        config = config ||
                 EndsWith(Text(scene, channels[i]), ".avars:rotationOrder");
    }
    Check(!config, "config channels are not pose channels");

    ovrig_channel_t listed[64];
    uint32_t listedCount = 0;
    Check(ovrig_scene_channels(scene, elbow, listed, 64, &listedCount) ==
                  OVRIG_OK &&
              listedCount >= 10 && listedCount <= 64,
          "the elbow lists its rig channels");
    bool ordered = true;
    const ovrig_channel_t *rzChannel = nullptr;
    const ovrig_channel_t *sxChannel = nullptr;
    const ovrig_channel_t *orderChannel = nullptr;
    for (uint32_t i = 0; i < listedCount; ++i) {
        ordered = ordered && (i == 0 || listed[i - 1].kind <= listed[i].kind);
        const std::string name(listed[i].name.data, listed[i].name.size);
        rzChannel = name == "avars:rz" ? &listed[i] : rzChannel;
        sxChannel = name == "avars:sx" ? &listed[i] : sxChannel;
        orderChannel =
            name == "avars:rotationOrder" ? &listed[i] : orderChannel;
    }
    Check(ordered && std::string(listed[0].name.data, listed[0].name.size) ==
                         "avars:tx",
          "channels come translate first, in schema order");
    Check(rzChannel && rzChannel->attribute == rz &&
              rzChannel->kind == OVRIG_CHANNEL_ROTATE &&
              rzChannel->type == OVRIG_CHANNEL_FLOAT && rzChannel->editable &&
              !rzChannel->config && !rzChannel->driven &&
              rzChannel->minimum == -180.0 && rzChannel->maximum == 180.0 &&
              rzChannel->fallback == 0.0 &&
              std::string(rzChannel->unit.data, rzChannel->unit.size) == "deg",
          "avars:rz is an editable rotate channel in degrees");
    Check(sxChannel && sxChannel->kind == OVRIG_CHANNEL_SCALE &&
              sxChannel->fallback == 1.0 && sxChannel->maximum == 2.0,
          "avars:sx resets to 1");
    Check(orderChannel && orderChannel->config &&
              orderChannel->kind == OVRIG_CHANNEL_OTHER,
          "avars:rotationOrder is listed as config");

    ovrig_edit_t *edit = nullptr;
    Check(ovrig_scene_begin_edit(scene, Str("Zero controls"), &edit) ==
                  OVRIG_OK &&
              ovrig_edit_clear(edit, rz) == OVRIG_OK &&
              ovrig_edit_clear(edit, dialId) == OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_OK,
          "clearing two channels commits as one edit");
    value = -1.0;
    const ovrig_status_t cleared =
        ovrig_scene_attribute_value(scene, rz, &value, 1, &count);
    Check(cleared == OVRIG_NOT_FOUND || (cleared == OVRIG_OK && value == 0.0),
          "the cleared elbow reads its schema value");
    Check(ovrig_scene_pose_channels(scene, elbow, true, channels, 64, &count) ==
                  OVRIG_OK &&
              count == 0,
          "nothing is authored on the elbow after the clear");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              ovrig_scene_attribute_value(scene, rz, &value, 1, &count) ==
                  OVRIG_OK &&
              value == 40.0,
          "undo brings the elbow back to 40");

    bool visible = false;
    Check(ovrig_scene_controls_visible(scene, rig, &visible) == OVRIG_OK &&
              visible,
          "the controls start visible");
    Check(ovrig_scene_set_controls_visible(scene, rig, false) == OVRIG_OK &&
              ovrig_scene_controls_visible(scene, rig, &visible) == OVRIG_OK &&
              !visible,
          "hiding the controls");
    Check(ovrig_scene_set_controls_visible(scene, rig, true) == OVRIG_OK &&
              ovrig_scene_controls_visible(scene, rig, &visible) == OVRIG_OK &&
              visible,
          "showing them again");
    ovrig_scene_close(scene);
}

// The values a match constraint published for one property, or none.
std::vector<double>
Published(ovrig_scene_t *scene, ovrig_path_id_t property)
{
    uint32_t count = 0;
    if (ovrig_scene_published_values(scene, property, nullptr, 0, &count) !=
        OVRIG_OK) {
        return {};
    }
    std::vector<double> values(count);
    ovrig_scene_published_values(scene, property, values.data(), count, &count);
    return values;
}

// examples/biped/Biped_stack.usda: four limbs, each found from its IK/FK
// match constraint, and a matched switch that leaves the joints in place.
void
CheckLimbs(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.load_payloads = true;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the biped opens");
        return;
    }
    uint32_t count = 0;
    Check(ovrig_scene_limbs(scene, nullptr, 0, &count) == OVRIG_OK &&
              count == 4,
          "four limbs, one per match constraint");
    std::vector<ovrig_limb_t> limbs(count);
    ovrig_scene_limbs(scene, limbs.data(), count, &count);
    const std::string controls = "/Biped/Rig/Main/Shot/Aux/Controls/";
    const ovrig_limb_t *arm = nullptr;
    for (const ovrig_limb_t &limb : limbs) {
        if (Text(scene, limb.match) == "/Biped/Rig/IkFkMatch/arm_l_match") {
            arm = &limb;
        }
    }
    Check(arm != nullptr, "the left arm is a limb");
    if (!arm) {
        ovrig_scene_close(scene);
        return;
    }
    Check(Text(scene, arm->switch_attribute) == controls + "L_Arm.avars:ikfk" &&
              Text(scene, arm->switch_control) == controls + "L_Arm" &&
              arm->ik_value == 1.0,
          "the arm switches on L_Arm.avars:ikfk, IK at 1");
    Check(Text(scene, arm->ik_control) == controls + "L_ArmIK" &&
              EndsWith(Text(scene, arm->fk_controls[2]), "/L_Hand") &&
              EndsWith(Text(scene, arm->joints[2]), "/wrist_l_def") &&
              Text(scene, arm->rig_root) == "/Biped/Rig",
          "the arm names its controls, joints and rig");
    Check(Text(scene, arm->fk_channels[5]) ==
              Text(scene, arm->fk_controls[0]) + ".avars:rz",
          "the upper arm's rz is writable");
    Check(arm->ik_channels[0] != OVRIG_INVALID_PATH_ID &&
              arm->ik_channels[9] == arm->fk_channels[18] &&
              Text(scene, arm->ik_channels[9]) ==
                  controls + "L_Arm.avars:stretchTop",
          "the IK control moves and the stretch is shared by both halves");
    Check(Text(scene, arm->pin) == controls + "L_Arm.avars:pvPin",
          "a switch to FK can zero the pin");

    const ovrig_path_id_t ikValues =
        Id(scene, "/Biped/Rig/IkFkMatch/arm_l_match.outputs:ikValues");
    const ovrig_path_id_t fkValues =
        Id(scene, "/Biped/Rig/IkFkMatch/arm_l_match.outputs:fkValues");
    const std::vector<double> ik = Published(scene, ikValues);
    const std::vector<double> fk = Published(scene, fkValues);
    Check(ik.size() == 11 && fk.size() == 20,
          "the match publishes 11 IK and 20 FK values");
    Check(std::all_of(ik.begin(), ik.end(),
                      [](double v) { return std::isfinite(v); }) &&
              std::all_of(fk.begin(), fk.end(),
                          [](double v) { return std::isfinite(v); }),
          "the published values are finite");
    Check(ovrig_scene_published_values(scene, arm->switch_attribute, nullptr, 0,
                                       &count) == OVRIG_NOT_FOUND,
          "a switch is not a published value");
    if (ik.size() != 11 || fk.size() != 20) {
        ovrig_scene_close(scene);
        return;
    }

    // Switch to the half not driving, matched: the joints hold.
    ovrig_pose_packet_t packet;
    double before[16];
    const bool posed = ovrig_scene_acquire_pose(scene, &packet) == OVRIG_OK &&
                       PacketMatrix(packet, arm->joints[2], before);
    Check(posed, "the wrist is posed");
    const double time = packet.time;
    ovrig_scene_release_pose(scene, &packet);
    double now = 0.0;
    uint32_t n = 0;
    ovrig_scene_attribute_value(scene, arm->switch_attribute, &now, 1, &n);
    const bool toIk =
        std::abs(now - arm->ik_value) > std::abs(now - (1.0 - arm->ik_value));
    ovrig_edit_t *edit = nullptr;
    Check(ovrig_scene_begin_edit(scene, Str("Switch L_Arm"), &edit) == OVRIG_OK,
          "a switch edit begins");
    const ovrig_path_id_t *channels =
        toIk ? arm->ik_channels : arm->fk_channels;
    const std::vector<double> &values = toIk ? ik : fk;
    for (size_t i = 0; i < values.size(); ++i) {
        if (channels[i] != OVRIG_INVALID_PATH_ID) {
            ovrig_edit_set_doubles(edit, channels[i], time, &values[i], 1);
        }
    }
    const double zero = 0.0;
    if (!toIk) {
        for (const ovrig_path_id_t solve : {arm->pin, arm->twist}) {
            if (solve != OVRIG_INVALID_PATH_ID) {
                ovrig_edit_set_doubles(edit, solve, time, &zero, 1);
            }
        }
    }
    const double target = toIk ? arm->ik_value : 1.0 - arm->ik_value;
    ovrig_edit_set_doubles(edit, arm->switch_attribute, time, &target, 1);
    Check(ovrig_edit_commit(edit) == OVRIG_OK, "the switch commits");
    double after[16];
    Check(ovrig_scene_acquire_pose(scene, &packet) == OVRIG_OK &&
              PacketMatrix(packet, arm->joints[2], after),
          "the switched pose evaluates");
    ovrig_scene_release_pose(scene, &packet);
    Check(posed && Near(before, after, 12, 1e-3) &&
              Near(before + 12, after + 12, 3, 1e-2),
          "a matched switch leaves the wrist where it was");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              ovrig_scene_attribute_value(scene, arm->switch_attribute, &now, 1,
                                          &n) == OVRIG_OK &&
              std::abs(now - (1.0 - target)) < std::abs(now - target),
          "undo hands the limb back");
    ovrig_scene_close(scene);
}

// examples/ArmRig.usda: the movers that write points, toggled, soloed and
// reset in the session layer without touching the asset.
void
CheckDeformers(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.load_payloads = true;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the arm rig opens for its deformers");
        return;
    }
    std::vector<ovrig_deformer_t> deformers;
    auto read = [&]() {
        uint32_t count = 0;
        deformers.clear();
        if (ovrig_scene_deformers(scene, nullptr, 0, &count) != OVRIG_OK) {
            return false;
        }
        deformers.resize(count);
        return ovrig_scene_deformers(scene, deformers.data(), count, &count) ==
               OVRIG_OK;
    };
    auto name = [&](size_t i) {
        const std::string path = Text(scene, deformers[i].mover);
        return path.substr(path.rfind('/') + 1);
    };
    Check(read() && deformers.size() == 7,
          "seven movers write points; plumbing movers are left out");
    if (deformers.size() != 7) {
        ovrig_scene_close(scene);
        return;
    }
    const char *const expected[] = {
        "BicepFlex",     "ElbowMatrix", "RibbonWrap",     "ShoulderMatrix",
        "VolumeCorrect", "WristMatrix", "GuideFromRibbon"};
    bool ordered = true;
    for (size_t i = 0; i < 7; ++i) {
        ordered = ordered && name(i) == expected[i];
    }
    Check(ordered, "grouped by mesh, each group by mover name");
    Check(Text(scene, deformers[0].mesh) == "/ArmAsset/Geom/ArmBody" &&
              Text(scene, deformers[6].mesh) == "/ArmAsset/Geom/RibbonGuides",
          "each deformer names the prim it writes");
    Check(Of(deformers[0].type_name) == "RigExecBlendShapeMover",
          "a deformer carries its type");
    bool allOn = true;
    for (const ovrig_deformer_t &d : deformers) {
        allOn = allOn && d.enabled && !d.toggled;
    }
    Check(allOn, "the film variant leaves every deformer on");

    // Solo the elbow: every other deformer on the arm goes off.
    std::vector<ovrig_path_id_t> movers;
    std::vector<char> flags;
    for (size_t i = 0; i < 6; ++i) {
        movers.push_back(deformers[i].mover);
        flags.push_back(i == 1);
    }
    const bool *enabled = reinterpret_cast<const bool *>(flags.data());
    static_assert(sizeof(bool) == sizeof(char), "bool is a byte");
    Check(ovrig_scene_set_deformers_enabled(scene, movers.data(), enabled,
                                            uint32_t(movers.size())) ==
              OVRIG_OK,
          "soloing a deformer");
    Check(read(), "the deformers read again");
    bool solo =
        deformers.size() == 7 && deformers[6].enabled && !deformers[6].toggled;
    for (size_t i = 0; solo && i < 6; ++i) {
        solo = deformers[i].toggled && deformers[i].enabled == (i == 1);
    }
    Check(solo, "only the elbow stays on, and the guides are untouched");
    Check(ovrig_scene_undo(scene) == OVRIG_NOT_FOUND,
          "a toggle is not an undo step");

    const ovrig_path_id_t control =
        Id(scene, "/ArmAsset/Rig/Controls/ShoulderFK");
    const bool off = false;
    Check(ovrig_scene_set_deformers_enabled(scene, &control, &off, 1) ==
              OVRIG_NOT_FOUND,
          "a control is not a deformer");

    Check(ovrig_scene_reset_deformers(scene) == OVRIG_OK, "reset");
    Check(read(), "the deformers read after the reset");
    allOn = deformers.size() == 7;
    for (const ovrig_deformer_t &d : deformers) {
        allOn = allOn && d.enabled && !d.toggled;
    }
    Check(allOn, "reset puts every deformer back as the asset has it");
    ovrig_scene_close(scene);
}

// examples/biped/Biped_stack.usda: the sublayer tree, muting the face rig
// and the edit target moving off it.
void
CheckLayers(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the biped opens for its layers");
        return;
    }
    auto tree = [&]() {
        uint32_t count = 0;
        ovrig_scene_layers(scene, nullptr, 0, &count);
        std::vector<ovrig_layer_info_t> layers(count);
        ovrig_scene_layers(scene, layers.data(), count, &count);
        return layers;
    };
    auto find = [](const std::vector<ovrig_layer_info_t> &layers,
                   const char *name) {
        for (uint32_t i = 0; i < layers.size(); ++i) {
            if (Of(layers[i].name) == name) {
                return i;
            }
        }
        return UINT32_MAX;
    };
    std::vector<ovrig_layer_info_t> layers = tree();
    Check(!layers.empty() && Of(layers[0].name) == "Biped_stack.usda" &&
              layers[0].parent == UINT32_MAX && layers[0].edit_target,
          "the root layer leads the tree and takes edits");
    const uint32_t face = find(layers, "Biped_face_rig.usda");
    const uint32_t lashes = find(layers, "Biped_lashes.usda");
    Check(face != UINT32_MAX && lashes == face + 1 &&
              layers[face].parent == 0 && layers[face].depth == 1 &&
              layers[lashes].parent == face && layers[lashes].depth == 2,
          "the face rig's sublayers sit under it");
    uint32_t count = 0;
    Check(ovrig_scene_layer_count(scene, &count) == OVRIG_OK &&
              count == layers.size(),
          "the layer count is the tree's");
    if (face == UINT32_MAX || lashes == UINT32_MAX) {
        ovrig_scene_close(scene);
        return;
    }

    Check(ovrig_scene_set_edit_target(scene, lashes) == OVRIG_OK &&
              tree()[lashes].edit_target,
          "edits go to the lashes");
    Check(ovrig_scene_set_layer_muted(scene, face, true) == OVRIG_OK,
          "the face rig mutes");
    layers = tree();
    Check(layers.size() == count && layers[face].muted &&
              !layers[face].hidden && layers[lashes].hidden &&
              !layers[lashes].muted,
          "muting keeps the tree and hides what the face rig sublayers");
    Check(layers[0].edit_target && !layers[lashes].edit_target,
          "the edit target moves to the root layer");
    Check(ovrig_scene_set_edit_target(scene, lashes) == OVRIG_INVALID_ARGUMENT,
          "a hidden layer takes no edits");
    Check(ovrig_scene_set_layer_muted(scene, face, false) == OVRIG_OK &&
              !tree()[face].muted && !tree()[lashes].hidden,
          "unmuting brings the face rig back");
    ovrig_scene_close(scene);
}

// libs/tests/proxy_avars.usda: Arm's avars:rz and avars:ikfk are proxies of
// Main's, Relay's avars:rz a proxy of Arm's, and Driven's avars:tx reads a
// math output, which is rig wiring and no proxy.
void
CheckProxyAvars(const std::string &layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(layer.c_str());
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the proxy avar rig opens");
        return;
    }
    const std::string controls = "/ProxyAsset/Rig/Controls/";
    const auto id = [&](const char *path) {
        return Id(scene, (controls + path).c_str());
    };
    const ovrig_path_id_t mainRz = id("Main.avars:rz");
    const ovrig_path_id_t armRz = id("Arm.avars:rz");
    const ovrig_path_id_t relayRz = id("Relay.avars:rz");
    const ovrig_path_id_t drivenTx = id("Driven.avars:tx");
    const auto source = [&](ovrig_path_id_t attribute) {
        ovrig_path_id_t out = OVRIG_INVALID_PATH_ID;
        ovrig_scene_avar_source(scene, attribute, &out);
        return out;
    };
    Check(
        source(armRz) == mainRz && source(relayRz) == mainRz,
        "a proxy, and a proxy of a proxy, name the avar that holds the value");
    Check(source(mainRz) == mainRz && source(drivenTx) == drivenTx,
          "the source and an avar wired to an operator are their own");
    const auto value = [&](ovrig_path_id_t attribute) {
        double v = -1.0;
        uint32_t n = 0;
        ovrig_scene_attribute_value(scene, attribute, &v, 1, &n);
        return n == 1 ? v : -1.0;
    };
    ovrig_edit_t *edit = nullptr;
    const double turned = 30.0;
    Check(ovrig_scene_begin_edit(scene, Str("Turn"), &edit) == OVRIG_OK &&
              ovrig_edit_set_doubles(edit, armRz, std::nan(""), &turned, 1) ==
                  OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_OK,
          "a value set on the proxy commits");
    Check(value(mainRz) == 30.0 && value(armRz) == 30.0 &&
              value(relayRz) == 30.0,
          "it lands on the source, and every proxy shows it");
    Check(ovrig_scene_begin_edit(scene, Str("Reset"), &edit) == OVRIG_OK &&
              ovrig_edit_clear(edit, armRz) == OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_OK && value(mainRz) == 0.0 &&
              value(armRz) == 0.0,
          "clearing the proxy clears the source");
    const double at = 5.0;
    const double keyed = 12.0;
    Check(ovrig_scene_begin_edit(scene, Str("Key"), &edit) == OVRIG_OK &&
              ovrig_edit_set_doubles(edit, relayRz, at, &keyed, 1) ==
                  OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_OK &&
              CurveKeys(scene, mainRz).size() == 1 &&
              CurveKeys(scene, relayRz).size() == 1,
          "a key on a proxy of a proxy keys the source, and the proxy shows "
          "its curve");
    ovrig_scene_close(scene);
}

// Deleting every key of a curve another layer animates (the graph editor):
// under a weaker layer's curve the channel holds the value it shows; under
// a stronger layer's nothing is deleted.
void
CheckWeakerKeys(const char *scratchArg)
{
    namespace fs = std::filesystem;
    const fs::path dir = fs::u8path(scratchArg) / "weaker_keys";
    std::error_code ignored;
    fs::create_directories(dir, ignored);
    const auto write = [](const fs::path &path, const char *text) {
        std::ofstream(path) << text;
    };
    write(dir / "strong.usda",
          "#usda 1.0\n"
          "over \"A\"\n{\n"
          "    double avars:ty.timeSamples = {1: 0, 10: 9}\n"
          "}\n");
    write(dir / "weak.usda", "#usda 1.0\n"
                             "def Xform \"A\"\n{\n"
                             "    double avars:tx.timeSamples = {1: 0, 10: 9}\n"
                             "    double avars:ty = 0\n"
                             "}\n");
    write(dir / "root.usda",
          "#usda 1.0\n"
          "(\n    subLayers = [@strong.usda@, @weak.usda@]\n)\n");
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    const std::string root = (dir / "root.usda").u8string();
    desc.root_layer = Str(root.c_str());
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the layered stage opens");
        return;
    }
    const ovrig_path_id_t tx = Id(scene, "/A.avars:tx");
    const ovrig_path_id_t ty = Id(scene, "/A.avars:ty");
    const auto value = [&](ovrig_path_id_t attribute) {
        double v = -1.0;
        uint32_t n = 0;
        ovrig_scene_attribute_value(scene, attribute, &v, 1, &n);
        return n == 1 ? v : -1.0;
    };
    const double both[2] = {1.0, 10.0};
    ovrig_scene_set_time(scene, 5.0);
    Check(EditCurve(scene, tx, CurveOp(OVRIG_CURVE_DELETE_KEYS, both, 2)) ==
                  OVRIG_OK &&
              CurveKeys(scene, tx).empty() && value(tx) == 4.0,
          "every key of a weaker layer's curve deleted leaves the channel "
          "unanimated at the value it showed");
    ovrig_scene_set_time(scene, 9.0);
    Check(value(tx) == 4.0, "and it holds there at every time");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              CurveKeys(scene, tx).size() == 2 && value(tx) == 8.0,
          "one undo brings the weaker curve back");

    uint32_t count = 0;
    ovrig_scene_layers(scene, nullptr, 0, &count);
    std::vector<ovrig_layer_info_t> layers(count);
    ovrig_scene_layers(scene, layers.data(), count, &count);
    uint32_t weak = UINT32_MAX;
    for (uint32_t i = 0; i < count; ++i) {
        weak = Of(layers[i].name) == "weak.usda" ? i : weak;
    }
    Check(weak != UINT32_MAX &&
              ovrig_scene_set_edit_target(scene, weak) == OVRIG_OK,
          "edits go to the weak layer");
    Check(EditCurve(scene, ty, CurveOp(OVRIG_CURVE_DELETE_KEYS, both, 2)) ==
                  OVRIG_NOT_FOUND &&
              CurveKeys(scene, ty).size() == 2,
          "a stronger layer's keys are not deleted from a weaker one");
    ovrig_scene_close(scene);
}

// examples/biped/Biped_stack.usda: the root layer hides the solvers with an
// over, and Biped_body_center.usda, two sublayers down, defines them.
void
CheckOpinions(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the biped opens for its opinions");
        return;
    }
    const ovrig_path_id_t solvers = Id(scene, "/Biped/Rig/Solvers");
    std::vector<ovrig_opinion_t> opinions;
    auto read = [&]() {
        uint32_t count = 0;
        opinions.clear();
        if (ovrig_scene_opinions(scene, solvers, nullptr, 0, &count) !=
            OVRIG_OK) {
            return false;
        }
        opinions.resize(count);
        return ovrig_scene_opinions(scene, solvers, opinions.data(), count,
                                    &count) == OVRIG_OK;
    };
    auto find = [&](const char *layerName, ovrig_opinion_kind_t kind,
                    const char *key) -> const ovrig_opinion_t * {
        for (const ovrig_opinion_t &o : opinions) {
            if (Of(o.layer_name) == layerName && o.kind == kind &&
                Of(o.key) == key) {
                return &o;
            }
        }
        return nullptr;
    };

    Check(read() && !opinions.empty() && opinions[0].layer == 0 &&
              Of(opinions[0].layer_name) == "Biped_stack.usda",
          "the root layer's opinions come first");
    const ovrig_opinion_t *hidden =
        find("Biped_stack.usda", OVRIG_OPINION_ATTRIBUTE, "visibility");
    Check(hidden && hidden->winning && Of(hidden->value) == "\"invisible\"",
          "the root layer's visibility wins");
    const ovrig_opinion_t *over =
        find("Biped_stack.usda", OVRIG_OPINION_METADATA, "specifier");
    Check(over && !over->winning && Of(over->value) == "over",
          "an over is no specifier opinion");
    const ovrig_opinion_t *def =
        find("Biped_body_center.usda", OVRIG_OPINION_METADATA, "specifier");
    const ovrig_opinion_t *type =
        find("Biped_body_center.usda", OVRIG_OPINION_METADATA, "typeName");
    Check(def && def->winning && Of(def->value) == "def" &&
              def->layer != UINT32_MAX && def->layer > 0,
          "the body's center layer defines the solvers");
    Check(type && type->winning && Of(type->value) == "\"Scope\"",
          "as a Scope");
    uint32_t none = 0;
    Check(ovrig_scene_opinions(scene, Id(scene, "/Biped/NoSuchPrim"), nullptr,
                               0, &none) == OVRIG_NOT_FOUND,
          "a prim that is not there has no opinions");

    ovrig_edit_t *edit = nullptr;
    Check(ovrig_scene_begin_edit(scene, Str("Clear visibility"), &edit) ==
                  OVRIG_OK &&
              ovrig_edit_clear_opinion(edit, 0, solvers,
                                       OVRIG_OPINION_ATTRIBUTE,
                                       Str("visibility")) == OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_OK,
          "the root layer's visibility clears");
    Check(read() &&
              !find("Biped_stack.usda", OVRIG_OPINION_ATTRIBUTE, "visibility"),
          "and is gone from its opinions");
    Check(ovrig_scene_undo(scene) == OVRIG_OK && read() &&
              find("Biped_stack.usda", OVRIG_OPINION_ATTRIBUTE, "visibility"),
          "undo brings it back");

    edit = nullptr;
    Check(ovrig_scene_begin_edit(scene, Str("Clear"), &edit) == OVRIG_OK,
          "an edit begins");
    if (edit) {
        Check(ovrig_edit_clear_opinion(edit, 0, solvers, OVRIG_OPINION_METADATA,
                                       Str("specifier")) ==
                  OVRIG_INVALID_ARGUMENT,
              "a prim spec keeps its specifier");
        Check(ovrig_edit_clear_opinion(edit, 0, solvers, OVRIG_OPINION_METADATA,
                                       Str("kind")) == OVRIG_OK &&
                  ovrig_edit_commit(edit) == OVRIG_NOT_FOUND,
              "clearing an opinion the layer lacks fails the commit");
    }
    Check(read() &&
              find("Biped_stack.usda", OVRIG_OPINION_ATTRIBUTE, "visibility"),
          "a failed commit leaves the layer as it was");
    ovrig_scene_close(scene);
}

// examples/biped/Biped_stack.usda as an outliner and a node graph read it:
// the prim tree, a prim's properties, and the two edits they make.
void
CheckPrims(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the biped opens for its prims");
        return;
    }
    auto children = [&](ovrig_path_id_t parent) {
        std::vector<std::pair<std::string, ovrig_prim_info_t>> out;
        uint32_t count = 0;
        if (ovrig_scene_prim_children(scene, parent, nullptr, 0, &count) !=
            OVRIG_OK) {
            return out;
        }
        std::vector<ovrig_prim_info_t> raw(count);
        ovrig_scene_prim_children(scene, parent, raw.data(), count, &count);
        for (const ovrig_prim_info_t &prim : raw) {
            out.emplace_back(Of(prim.name), prim);
        }
        return out;
    };
    struct Property {
        std::string name, type, value;
        ovrig_property_info_t raw;
    };
    auto properties = [&](ovrig_path_id_t prim) {
        std::vector<Property> out;
        uint32_t count = 0;
        if (ovrig_scene_properties(scene, prim, nullptr, 0, &count) !=
            OVRIG_OK) {
            return out;
        }
        std::vector<ovrig_property_info_t> raw(count);
        ovrig_scene_properties(scene, prim, raw.data(), count, &count);
        for (const ovrig_property_info_t &p : raw) {
            out.push_back({Of(p.name), Of(p.type_name), Of(p.value), p});
        }
        return out;
    };
    auto find = [](const std::vector<Property> &all, const char *name) {
        for (const Property &p : all) {
            if (p.name == name) {
                return &p;
            }
        }
        return static_cast<const Property *>(nullptr);
    };

    const auto roots = children(OVRIG_INVALID_PATH_ID);
    Check(roots.size() == 1 && roots[0].first == "Biped" &&
              roots[0].second.rig && roots[0].second.active &&
              roots[0].second.child_count > 0,
          "the stage's root prim holds the rig");
    const ovrig_path_id_t rig = Id(scene, "/Biped/Rig");
    ovrig_prim_info_t info;
    Check(ovrig_scene_prim_info(scene, rig, &info) == OVRIG_OK && info.rig &&
              Of(info.type_name) == "RigExecRoot" && Of(info.name) == "Rig",
          "the rig root is a rig");
    Check(ovrig_scene_prim_info(scene, Id(scene, "/Biped/NoSuchPrim"), &info) ==
              OVRIG_NOT_FOUND,
          "a prim that is not there has no info");
    bool solversListed = false;
    for (const auto &[name, prim] : children(rig)) {
        solversListed = solversListed ||
                        (name == "Solvers" && Of(prim.type_name) == "Scope");
    }
    Check(solversListed, "the rig's children are listed with their types");

    const ovrig_path_id_t solvers = Id(scene, "/Biped/Rig/Solvers");
    const auto before = properties(solvers);
    const Property *hidden = find(before, "visibility");
    Check(hidden && hidden->value == "\"invisible\"" &&
              hidden->type == "token" &&
              hidden->raw.source == OVRIG_VALUE_DEFAULT && hidden->raw.authored,
          "a property reads with its value and where it comes from");

    // A graph node's place: declared, set and connected in one step.
    const ovrig_path_id_t pos =
        Id(scene, "/Biped/Rig/Solvers.ui:nodegraph:node:pos");
    const ovrig_path_id_t other = Id(scene, "/Biped/Rig/Solvers.ovrig:probe");
    const double place[2] = {1.5, -2.0};
    ovrig_edit_t *edit = nullptr;
    Check(ovrig_scene_begin_edit(scene, Str("Place"), &edit) == OVRIG_OK &&
              ovrig_edit_create_attribute(edit, solvers,
                                          Str("ui:nodegraph:node:pos"),
                                          Str("float2")) == OVRIG_OK &&
              ovrig_edit_create_attribute(edit, solvers, Str("ovrig:probe"),
                                          Str("float2")) == OVRIG_OK &&
              ovrig_edit_set_doubles(edit, pos,
                                     std::numeric_limits<double>::quiet_NaN(),
                                     place, 2) == OVRIG_OK &&
              ovrig_edit_set_targets(edit, other, &pos, 1) == OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_OK,
          "an attribute is declared, set and connected");
    auto after = properties(solvers);
    const Property *placed = find(after, "ui:nodegraph:node:pos");
    const Property *probe = find(after, "ovrig:probe");
    Check(placed && placed->value == "(1.5, -2)" &&
              placed->raw.components == 2 && placed->type == "float2",
          "the declared attribute reads back");
    ovrig_path_id_t link = OVRIG_INVALID_PATH_ID;
    uint32_t links = 0;
    Check(probe && probe->raw.link_count == 1 &&
              ovrig_scene_property_links(scene, other, &link, 1, &links) ==
                  OVRIG_OK &&
              links == 1 && link == pos,
          "and its connection is listed");
    {
        // What the schema declares is listed apart from what is authored.
        std::vector<ovrig_path_id_t> declared(256);
        uint32_t count = 0;
        const bool ok = ovrig_scene_schema_properties(
                            scene, solvers, declared.data(),
                            uint32_t(declared.size()), &count) == OVRIG_OK &&
                        count <= declared.size();
        declared.resize(ok ? count : 0);
        Check(ok &&
                  std::find(declared.begin(), declared.end(), pos) ==
                      declared.end() &&
                  count < after.size(),
              "schema properties leave the authored ones out");
    }
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              !find(properties(solvers), "ui:nodegraph:node:pos") &&
              !find(properties(solvers), "ovrig:probe"),
          "undo takes the declared attributes away");
    Check(ovrig_scene_redo(scene) == OVRIG_OK &&
              find(properties(solvers), "ui:nodegraph:node:pos"),
          "redo brings them back");

    edit = nullptr;
    Check(ovrig_scene_begin_edit(scene, Str("Deactivate"), &edit) == OVRIG_OK &&
              ovrig_edit_set_active(edit, solvers, false) == OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_OK &&
              ovrig_scene_prim_info(scene, solvers, &info) == OVRIG_OK &&
              !info.active,
          "a prim deactivates");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              ovrig_scene_prim_info(scene, solvers, &info) == OVRIG_OK &&
              info.active,
          "and undo activates it again");

    const ovrig_path_id_t rigPrim = Id(scene, "/Biped/Rig");
    auto order = [&] {
        std::vector<std::string> names;
        for (const auto &child : children(rigPrim)) {
            names.push_back(child.first);
        }
        return names;
    };
    const std::vector<std::string> stood = order();
    if (stood.size() >= 3) {
        const ovrig_path_id_t first =
            Id(scene, ("/Biped/Rig/" + stood[0]).c_str());
        const ovrig_path_id_t last =
            Id(scene, ("/Biped/Rig/" + stood.back()).c_str());
        std::vector<std::string> want(stood.begin(), stood.end() - 1);
        want.insert(want.begin(), stood.back());
        edit = nullptr;
        Check(ovrig_scene_begin_edit(scene, Str("Move"), &edit) == OVRIG_OK &&
                  ovrig_edit_move_child(edit, last, first, false) == OVRIG_OK &&
                  ovrig_edit_commit(edit) == OVRIG_OK && order() == want,
              "a prim moves before a sibling");
        Check(ovrig_scene_undo(scene) == OVRIG_OK && order() == stood,
              "undo puts it back");
        Check(ovrig_scene_redo(scene) == OVRIG_OK && order() == want,
              "and redo moves it again");
        edit = nullptr;
        Check(ovrig_scene_begin_edit(scene, Str("Move"), &edit) == OVRIG_OK &&
                  ovrig_edit_move_child(edit, last, OVRIG_INVALID_PATH_ID,
                                        false) == OVRIG_OK &&
                  ovrig_edit_commit(edit) == OVRIG_OK && order() == stood,
              "with no sibling it moves to the end");
        edit = nullptr;
        Check(ovrig_scene_begin_edit(scene, Str("Move"), &edit) == OVRIG_OK &&
                  ovrig_edit_move_child(edit, last, rigPrim, false) ==
                      OVRIG_INVALID_ARGUMENT &&
                  ovrig_edit_move_child(edit, last, last, false) ==
                      OVRIG_INVALID_ARGUMENT,
              "only beside a sibling");
        ovrig_edit_cancel(edit);
        edit = nullptr;
        Check(ovrig_scene_set_edit_target(scene, 1) == OVRIG_OK &&
                  ovrig_scene_begin_edit(scene, Str("Move"), &edit) ==
                      OVRIG_OK &&
                  ovrig_edit_move_child(edit, last, first, false) == OVRIG_OK &&
                  ovrig_edit_commit(edit) == OVRIG_ERROR && order() == stood,
              "an order a stronger layer masks is refused");
        ovrig_scene_set_edit_target(scene, 0);
    } else {
        Check(false, "the rig has three children to reorder");
    }

    uint32_t typeCount = 0;
    ovrig_scene_prim_types(scene, nullptr, 0, &typeCount);
    std::vector<ovrig_str_t> types(typeCount);
    ovrig_scene_prim_types(scene, types.data(), typeCount, &typeCount);
    bool scope = false, mesh = false;
    for (const ovrig_str_t &type : types) {
        scope = scope || Of(type) == "Scope";
        mesh = mesh || Of(type) == "Mesh";
    }
    Check(scope && mesh, "the concrete prim types are listed");
    ovrig_scene_close(scene);
}

// examples/ArmShotAnim.usda: the arm animated over 1001 to 1048. Its frames
// warm on background workers without the owner waiting, a warmed frame is
// the frame a scene with no workers evaluates, and an edit voids them.
struct ShownFrame {
    std::vector<double> xforms;
    std::vector<float> points;
};

ShownFrame
Shown(ovrig_scene_t *scene, double time)
{
    ShownFrame out;
    ovrig_pose_packet_t packet;
    if (ovrig_scene_set_time(scene, time) != OVRIG_OK ||
        ovrig_scene_acquire_pose(scene, &packet) != OVRIG_OK) {
        return out;
    }
    out.xforms.assign(packet.xform_matrices,
                      packet.xform_matrices + size_t(packet.xform_count) * 16);
    for (uint32_t i = 0; i < packet.points_count; ++i) {
        out.points.insert(out.points.end(), packet.points[i].points,
                          packet.points[i].points +
                              size_t(packet.points[i].point_count) * 3);
    }
    ovrig_scene_release_pose(scene, &packet);
    return out;
}

void
CheckWarming(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the arm shot opens for warming");
        return;
    }
    ovrig_time_range_t range;
    ovrig_scene_time_range(scene, &range);
    const uint32_t count = uint32_t(range.end - range.start) + 1;
    std::vector<ovrig_frame_state_t> states(count);
    const auto ready = [&] {
        ovrig_scene_frame_states(scene, range.start, 1.0, states.data(), count);
        return size_t(
            std::count(states.begin(), states.end(), OVRIG_FRAME_READY));
    };
    uint64_t warmed = 0;
    // Until every frame is ready, or half a minute.
    const auto warm = [&] {
        const auto began = std::chrono::steady_clock::now();
        while (ready() < count && std::chrono::steady_clock::now() - began <
                                      std::chrono::seconds(30)) {
            ovrig_scene_warm(scene, range.start, range.end, 4.0, &warmed);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    };

    Check(count == 48 &&
              ovrig_scene_warm(scene, range.start, range.end, 4.0, &warmed) ==
                  OVRIG_OK &&
              warmed == 0 && ready() == 0,
          "nothing warms before the displayed pose is evaluated");
    const double first = range.start, mid = range.start + 23.0,
                 last = range.end;
    Shown(scene, first);
    Check(ready() == 1, "the displayed frame is ready");
    warm();
    Check(ready() == count && warmed >= count - 1,
          "the workers warm every other frame");
    const uint64_t delivered = warmed;
    const ShownFrame warmMid = Shown(scene, mid), warmLast = Shown(scene, last);
    ovrig_scene_warm(scene, range.start, range.end, 4.0, &warmed);
    Check(warmed == delivered && !warmMid.points.empty(),
          "a warmed frame is shown and nothing is asked of the workers again");

    // An edit voids the kept frames; they warm again as the stage now is.
    const ovrig_path_id_t ty =
        Id(scene, "/Shot/HeroArm/Rig/Controls/HandIK.avars:ty");
    ovrig_edit_t *edit = nullptr;
    const double raised = 2.5;
    Check(ovrig_scene_begin_edit(scene, Str("Raise"), &edit) == OVRIG_OK &&
              ovrig_edit_set_doubles(edit, ty, mid + 1.0, &raised, 1) ==
                  OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_OK,
          "a key lands");
    Check(ready() == 0 &&
              std::count(states.begin(), states.end(), OVRIG_FRAME_STALE) >= 1,
          "the edit leaves no frame ready");
    const ShownFrame editedMid = Shown(scene, mid);
    warm();
    Check(ready() == count && warmed > delivered, "and they warm again");
    const ShownFrame editedNext = Shown(scene, mid + 1.0);
    Check(ovrig_scene_undo(scene) == OVRIG_OK, "the key is undone");
    Shown(scene, first);
    warm();
    const ShownFrame againMid = Shown(scene, mid),
                     againLast = Shown(scene, last);
    Check(againMid.points == warmMid.points &&
              againMid.xforms == warmMid.xforms &&
              againLast.points == warmLast.points,
          "undone, the warmed frames are what they were");
    ovrig_scene_close(scene);

    // Playing forward, every frame asked for is ahead of the playhead.
    scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the arm shot opens to play");
        return;
    }
    size_t asked = 0, behind = 0;
    for (int f = 0; f < 32 && asked == 0; ++f) {
        const double now = first + f;
        Shown(scene, now);
        ovrig_scene_warm(scene, range.start, range.end, 4.0, &warmed);
        ovrig_scene_frame_states(scene, range.start, 1.0, states.data(), count);
        for (uint32_t i = 0; i < count; ++i) {
            if (states[i] == OVRIG_FRAME_WARMING) {
                ++asked;
                behind += range.start + i < now ? 1 : 0;
            }
        }
    }
    Check(asked > 0 && behind == 0,
          "playing forward, the frames ahead are warmed first");
    ovrig_scene_close(scene);

    // With no workers every frame is evaluated when it is shown.
#ifdef _WIN32
    _putenv_s("OVRIG_WARM_WORKERS", "0");
#else
    setenv("OVRIG_WARM_WORKERS", "0", 1);
#endif
    scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the arm shot opens again");
        return;
    }
    Shown(scene, first);
    warmed = 7;
    ovrig_scene_warm(scene, range.start, range.end, 4.0, &warmed);
    Check(warmed == 0 && ready() == 1, "no workers, nothing warms");
    const ShownFrame liveMid = Shown(scene, mid), liveLast = Shown(scene, last);
    Check(liveMid.points == warmMid.points &&
              liveMid.xforms == warmMid.xforms &&
              liveLast.points == warmLast.points &&
              liveLast.xforms == warmLast.xforms,
          "a warmed frame is the frame evaluated live, bit for bit");
    Check(liveMid.points != liveLast.points &&
              (editedMid.points != liveMid.points ||
               editedNext.points != Shown(scene, mid + 1.0).points),
          "the frames differ over time and the edit moved the pose");
    ovrig_scene_close(scene);
#ifdef _WIN32
    _putenv_s("OVRIG_WARM_WORKERS", "");
#else
    unsetenv("OVRIG_WARM_WORKERS");
#endif
}

// docs/examples/space_switch.usda: the hand switches between world and the
// cart. At 1012 the cart has driven 2.4 away with the hand left in world;
// the cart row of the published match keeps the hand still in cart space.
void
CheckSpaces(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the space switch example opens");
        return;
    }
    uint32_t count = 0;
    Check(ovrig_scene_space_switches(scene, nullptr, 0, &count) == OVRIG_OK &&
              count == 1,
          "one space switch");
    std::vector<ovrig_space_switch_t> switches(count);
    ovrig_scene_space_switches(scene, switches.data(), count, &count);
    if (count != 1) {
        ovrig_scene_close(scene);
        return;
    }
    const ovrig_space_switch_t &hand = switches[0];
    const std::string controls = "/SpaceSwitchAsset/Rig/Controls/";
    Check(Text(scene, hand.prim) == "/SpaceSwitchAsset/Rig/Spaces/HandSpaces" &&
              Text(scene, hand.rig_root) == "/SpaceSwitchAsset/Rig" &&
              Text(scene, hand.control) == controls + "Hand" &&
              Text(scene, hand.active) == controls + "Hand.avars:space",
          "the switch names its control, selector and rig");
    Check(hand.label_count == 2 && Of(hand.labels[0]) == "world" &&
              Of(hand.labels[1]) == "cart",
          "the spaces are labelled world and cart");
    Check(Text(scene, hand.channels[0]) == controls + "Hand.avars:tx" &&
              Text(scene, hand.channels[5]) == controls + "Hand.avars:rz",
          "every translate and rotate channel is writable");

    Check(ovrig_scene_set_time(scene, 1012.0) == OVRIG_OK, "time moves");
    ovrig_control_frame_t before;
    Check(ovrig_scene_control_frame(scene, hand.control, &before) == OVRIG_OK,
          "the hand is posed");
    const ovrig_path_id_t matchValues =
        Id(scene, (controls + "Hand.spaces:matchValues").c_str());
    const std::vector<double> rows = Published(scene, matchValues);
    Check(rows.size() == 12 &&
              std::all_of(rows.begin(), rows.end(),
                          [](double v) { return std::isfinite(v); }),
          "the hand publishes a finite six-value row per space");
    if (rows.size() != 12) {
        ovrig_scene_close(scene);
        return;
    }
    Check(std::abs(rows[0] - before.translate[0]) < 1e-6,
          "the world row is the hand's current pose");
    Check(std::abs(rows[6] - rows[0] + 2.4) < 1e-3,
          "the cart row offsets the hand by the cart's travel");

    // Hold the cart row over the switch, as a switch authors it.
    const double space = 1.0;
    std::vector<ovrig_value_override_t> overrides;
    overrides.push_back({hand.active, &space, 1});
    for (int i = 0; i < 6; ++i) {
        if (hand.channels[i] != OVRIG_INVALID_PATH_ID) {
            overrides.push_back({hand.channels[i], &rows[6 + i], 1});
        }
    }
    Check(ovrig_scene_set_overrides(scene, overrides.data(),
                                    uint32_t(overrides.size())) == OVRIG_OK,
          "the matched switch previews");
    ovrig_control_frame_t after;
    Check(ovrig_scene_control_frame(scene, hand.control, &after) == OVRIG_OK &&
              Near(before.world, after.world, 16, 1e-4),
          "a matched switch leaves the hand where it was");
    ovrig_scene_set_overrides(scene, nullptr, 0);
    ovrig_scene_close(scene);
}

// libs/tests/arcs.usda: a shot whose hand references an asset.
void
CheckArcs(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the shot opens for its arcs");
        return;
    }
    const char *asset = "../../../examples/arcTestAsset.usda";
    std::vector<ovrig_arc_t> arcs;
    auto read = [&](const char *path) {
        const ovrig_path_id_t prim = Id(scene, path);
        uint32_t count = 0;
        arcs.clear();
        if (ovrig_scene_arcs(scene, prim, nullptr, 0, &count) != OVRIG_OK) {
            return false;
        }
        arcs.resize(count);
        return ovrig_scene_arcs(scene, prim, arcs.data(), count, &count) ==
               OVRIG_OK;
    };
    auto count = [&](ovrig_arc_kind_t kind) {
        int n = 0;
        for (const ovrig_arc_t &arc : arcs) {
            n += arc.kind == kind ? 1 : 0;
        }
        return n;
    };
    auto targets = [&](const char *from, bool classOnly,
                       std::vector<std::string> *out) {
        uint32_t n = 0;
        out->clear();
        ovrig_status_t status = ovrig_scene_arc_targets(
            scene, Str(from), classOnly, nullptr, 0, &n);
        if (status != OVRIG_OK) {
            return status;
        }
        std::vector<ovrig_str_t> views(n);
        status = ovrig_scene_arc_targets(scene, Str(from), classOnly,
                                         views.data(), n, &n);
        for (const ovrig_str_t &view : views) {
            out->push_back(Of(view));
        }
        return status;
    };
    auto has = [](const std::vector<std::string> &paths, const char *path) {
        return std::find(paths.begin(), paths.end(), path) != paths.end();
    };
    auto value = [&](const char *attribute) {
        double v = 0.0;
        uint32_t n = 0;
        if (ovrig_scene_attribute_value(scene, Id(scene, attribute), &v, 1,
                                        &n) != OVRIG_OK ||
            n != 1) {
            return -1.0;
        }
        return v;
    };
    auto add = [&](const char *prim, ovrig_new_arc_t arc) {
        ovrig_edit_t *edit = nullptr;
        if (ovrig_scene_begin_edit(scene, Str("Add arc"), &edit) != OVRIG_OK) {
            return OVRIG_ERROR;
        }
        const ovrig_status_t status =
            ovrig_edit_add_arc(edit, Id(scene, prim), &arc);
        if (status != OVRIG_OK) {
            ovrig_edit_cancel(edit);
            return status;
        }
        return ovrig_edit_commit(edit);
    };
    auto arc = [](ovrig_arc_kind_t kind, const char *assetPath,
                  const char *target) {
        ovrig_new_arc_t out;
        std::memset(&out, 0, sizeof(out));
        out.kind = kind;
        out.asset = Str(assetPath);
        out.target = Str(target);
        out.scale = 1.0;
        return out;
    };

    Check(read("/Shot/Hand") && arcs.size() == 1 &&
              arcs[0].kind == OVRIG_ARC_REFERENCE &&
              arcs[0].arm == OVRIG_ARC_PREPEND && arcs[0].layer == 0 &&
              Of(arcs[0].asset) == asset && Of(arcs[0].target).empty() &&
              arcs[0].scale == 1.0,
          "the hand's reference is listed as authored");
    std::vector<std::string> paths;
    Check(targets(asset, false, &paths) == OVRIG_OK && has(paths, "/Grip") &&
              has(paths, "/Grip/Pad"),
          "an asset's prims complete a reference's target");
    Check(targets("", true, &paths) == OVRIG_OK && has(paths, "/_class_Prop") &&
              !has(paths, "/Shot"),
          "class prims complete an inherit");
    Check(targets("./no_such_asset.usda", false, &paths) == OVRIG_NOT_FOUND,
          "an asset that does not resolve says so");

    Check(add("/Shot/Prop", arc(OVRIG_ARC_INHERIT, "", "/_class_Prop")) ==
                  OVRIG_OK &&
              value("/Shot/Prop.weight") == 2.0,
          "an inherit composes the class");
    ovrig_new_arc_t grip = arc(OVRIG_ARC_REFERENCE, asset, "/Grip");
    grip.offset = 5.0;
    grip.scale = 2.0;
    Check(add("/Shot/Prop", grip) == OVRIG_OK &&
              value("/Shot/Prop.gripAmount") == 0.75,
          "a reference composes the asset's prim");
    ovrig_new_arc_t hand = arc(OVRIG_ARC_REFERENCE, "", "../Hand");
    hand.append = true;
    Check(add("/Shot/Prop", hand) == OVRIG_OK,
          "an internal reference is relative to the prim");
    Check(read("/Shot/Prop") && count(OVRIG_ARC_REFERENCE) == 2 &&
              count(OVRIG_ARC_INHERIT) == 1 &&
              arcs[0].arm == OVRIG_ARC_PREPEND && Of(arcs[0].asset) == asset &&
              Of(arcs[0].target) == "/Grip" && arcs[0].offset == 5.0 &&
              arcs[0].scale == 2.0 && arcs[1].arm == OVRIG_ARC_APPEND &&
              Of(arcs[1].target) == "/Shot/Hand" &&
              arcs[2].kind == OVRIG_ARC_INHERIT,
          "the prop lists its references, then its inherit");

    Check(add("/Shot/Prop", arc(OVRIG_ARC_INHERIT, "", "..")) ==
              OVRIG_INVALID_ARGUMENT,
          "inheriting an ancestor is a cycle");
    Check(add("/Shot/Prop", arc(OVRIG_ARC_REFERENCE, "", "Child")) ==
              OVRIG_INVALID_ARGUMENT,
          "referencing a descendant is a cycle");
    Check(add("/Shot/Prop", arc(OVRIG_ARC_REFERENCE, "", "")) ==
              OVRIG_INVALID_ARGUMENT,
          "an internal reference needs a target");
    ovrig_new_arc_t flat = arc(OVRIG_ARC_PAYLOAD, asset, "");
    flat.scale = 0.0;
    Check(add("/Shot/Prop", flat) == OVRIG_INVALID_ARGUMENT,
          "a time scale of 0 is refused");

    Check(add("/Shot/Prop", arc(OVRIG_ARC_REFERENCE, asset, "/Grip/Pad")) ==
                  OVRIG_OK &&
              read("/Shot/Prop") && Of(arcs[0].target) == "/Grip/Pad" &&
              Of(arcs[1].target) == "/Grip",
          "a new prepended reference is the strongest");
    ovrig_edit_t *edit = nullptr;
    Check(ovrig_scene_begin_edit(scene, Str("Move"), &edit) == OVRIG_OK &&
              ovrig_edit_move_arc(edit, 0, Id(scene, "/Shot/Prop"),
                                  OVRIG_ARC_REFERENCE, OVRIG_ARC_PREPEND, 0,
                                  false) == OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_OK && read("/Shot/Prop") &&
              Of(arcs[0].target) == "/Grip" &&
              Of(arcs[1].target) == "/Grip/Pad",
          "moving it weaker swaps it with the next");
    edit = nullptr;
    Check(ovrig_scene_begin_edit(scene, Str("Move"), &edit) == OVRIG_OK &&
              ovrig_edit_move_arc(edit, 0, Id(scene, "/Shot/Prop"),
                                  OVRIG_ARC_REFERENCE, OVRIG_ARC_PREPEND, 0,
                                  true) == OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_INVALID_ARGUMENT,
          "the strongest arc moves no stronger");

    edit = nullptr;
    Check(ovrig_scene_begin_edit(scene, Str("Remove"), &edit) == OVRIG_OK &&
              ovrig_edit_remove_arc(edit, 0, Id(scene, "/Shot/Prop"),
                                    OVRIG_ARC_INHERIT, OVRIG_ARC_PREPEND,
                                    0) == OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_OK && read("/Shot/Prop") &&
              count(OVRIG_ARC_INHERIT) == 0 &&
              value("/Shot/Prop.weight") == -1.0,
          "removing the inherit takes the class away");
    Check(ovrig_scene_undo(scene) == OVRIG_OK && read("/Shot/Prop") &&
              count(OVRIG_ARC_INHERIT) == 1 &&
              value("/Shot/Prop.weight") == 2.0,
          "undo brings it back");
    edit = nullptr;
    Check(ovrig_scene_begin_edit(scene, Str("Remove"), &edit) == OVRIG_OK &&
              ovrig_edit_remove_arc(edit, 0, Id(scene, "/Shot/Prop"),
                                    OVRIG_ARC_INHERIT, OVRIG_ARC_PREPEND,
                                    3) == OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_NOT_FOUND,
          "removing an item the layer lacks fails the commit");

    ovrig_new_arc_t look = arc(OVRIG_ARC_VARIANT_SET, "", "look");
    const ovrig_str_t variants[] = {Str("red"), Str("blue")};
    look.variants = variants;
    look.variant_count = 2;
    Check(add("/Shot/Prop", look) == OVRIG_OK && read("/Shot/Prop") &&
              count(OVRIG_ARC_VARIANT_SET) == 1 &&
              Of(arcs.back().target) == "look" &&
              Of(arcs.back().selection) == "red",
          "a variant set is added with its first variant selected");
    Check(add("/Shot/Prop", look) == OVRIG_INVALID_ARGUMENT,
          "a prim has one variant set of a name");
    Check(ovrig_scene_undo(scene) == OVRIG_OK && read("/Shot/Prop") &&
              count(OVRIG_ARC_VARIANT_SET) == 0,
          "undo takes the variant set away");

    Check(add("/Shot/Hand/Pad", arc(OVRIG_ARC_INHERIT, "", "/_class_Prop")) ==
                  OVRIG_OK &&
              value("/Shot/Hand/Pad.weight") == 2.0 && read("/Shot/Hand/Pad") &&
              count(OVRIG_ARC_INHERIT) == 1,
          "a prim with no spec in the edit target gets one");
    std::vector<ovrig_opinion_t> opinions(64);
    uint32_t n = 0;
    Check(
        ovrig_scene_undo(scene) == OVRIG_OK &&
            ovrig_scene_opinions(scene, Id(scene, "/Shot/Hand/Pad"),
                                 opinions.data(), 64, &n) == OVRIG_OK &&
            std::none_of(opinions.begin(), opinions.begin() + std::min(n, 64u),
                         [](const ovrig_opinion_t &o) { return o.layer == 0; }),
        "and undo takes the spec away again");
    ovrig_scene_close(scene);
}

// libs/tests/touch.usda: a cube ten units along x with two face regions,
// and a third on points that ovRig leaves out.
// examples/ArmRig.usda: every operator the scene offers is added to the arm
// body with nothing but its defaults, runs last there, leaves the mesh
// drawn, and is one undo step.
void
CheckOperators(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.load_payloads = true;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the arm rig opens for its operators");
        return;
    }
    uint32_t count = 0;
    Check(ovrig_scene_operator_types(scene, nullptr, 0, &count) == OVRIG_OK &&
              count >= 3,
          "the scene offers operator types");
    std::vector<ovrig_operator_type_t> raw(count);
    ovrig_scene_operator_types(scene, raw.data(), count, &count);
    struct Type {
        std::string type, name, family;
        bool waits;
        uint32_t bits;
    };
    std::vector<Type> types;
    bool sorted = true, named = true;
    for (const ovrig_operator_type_t &t : raw) {
        types.push_back({Of(t.type_name), Of(t.name), Of(t.family),
                         t.needs_wiring, t.capabilities});
        const bool offered = t.capabilities & OVRIG_OPERATOR_OFFERED;
        named &= !types.back().name.empty() &&
                 (!offered || !types.back().family.empty()) &&
                 types.back().name.rfind("RigExec", 0) != 0;
        if (types.size() > 1) {
            sorted &= types[types.size() - 2].family <= types.back().family;
        }
        std::printf("operator %s: %s / %s%s\n", types.back().type.c_str(),
                    types.back().family.c_str(), types.back().name.c_str(),
                    t.needs_wiring ? " (waits for wiring)" : "");
    }
    Check(sorted && named, "each has a name and they come family by family");
    bool smooth = false, math = false, matrix = false, curve = true;
    bool lattice = true, shapes = false, skin = false, takesWeight = true;
    for (const Type &t : types) {
        const bool offered = t.bits & OVRIG_OPERATOR_OFFERED;
        smooth |= t.type == "RigExecSmoothMover" && t.name == "Smooth" &&
                  t.family == "Relax" && !t.waits && offered;
        matrix |= t.type == "RigExecMatrixMover" && t.waits && offered;
        math |= t.type == "RigExecFloatMathMover";
        if (t.type == "RigExecCurveMover") {
            curve = offered;
        }
        if (t.type == "RigExecLatticeMover") {
            lattice = offered || !t.family.empty();
        }
        const uint32_t shaped =
            OVRIG_OPERATOR_HAS_SHAPES | OVRIG_OPERATOR_HAS_FIRING_POSES;
        shapes |= t.type == "RigExecBlendShapeMover" &&
                  (t.bits & shaped) == shaped &&
                  !(t.bits & OVRIG_OPERATOR_HAS_JOINT_WEIGHTS);
        skin |= t.type == "RigExecSkinMover" &&
                (t.bits & OVRIG_OPERATOR_HAS_JOINT_WEIGHTS) &&
                !(t.bits & OVRIG_OPERATOR_HAS_SHAPES);
        takesWeight &= (t.bits & OVRIG_OPERATOR_TAKES_WEIGHT) != 0;
    }
    Check(smooth && !math, "Smooth is offered and a property mover is not");
    Check(matrix, "a matrix mover is offered as one that waits for wiring");
    Check(!curve, "a mover whose defaults stop the rig is not offered");
    Check(!lattice, "a mover whose inputs are graph work has no family");
    Check(shapes && skin && takesWeight,
          "a type says what its operators support: shapes, joint weights, "
          "a weight object");

    const ovrig_path_id_t root = Id(scene, "/ArmAsset/Rig");
    const ovrig_path_id_t body = Id(scene, "/ArmAsset/Geom/ArmBody");
    std::vector<ovrig_deformer_t> deformers;
    auto read = [&]() {
        uint32_t n = 0;
        ovrig_scene_deformers(scene, nullptr, 0, &n);
        deformers.resize(n);
        return ovrig_scene_deformers(scene, deformers.data(), n, &n) ==
               OVRIG_OK;
    };
    // The body's deformers as the rig runs them.
    auto onBody = [&]() {
        std::vector<ovrig_deformer_t> out;
        for (const ovrig_deformer_t &d : deformers) {
            if (d.mesh == body) {
                out.push_back(d);
            }
        }
        std::sort(out.begin(), out.end(),
                  [](const ovrig_deformer_t &a, const ovrig_deformer_t &b) {
                      return a.ordinal < b.ordinal;
                  });
        return out;
    };
    auto stacked = [&](ovrig_path_id_t prim) {
        uint32_t n = 0;
        ovrig_scene_exec_stack(scene, root, nullptr, 0, &n);
        std::vector<ovrig_exec_op_t> ops(n);
        ovrig_scene_exec_stack(scene, root, ops.data(), n, &n);
        for (const ovrig_exec_op_t &op : ops) {
            if (op.prim == prim) {
                return int(op.kind);
            }
        }
        return -1;
    };
    Check(read(), "the deformers read");
    const std::vector<ovrig_deformer_t> before = onBody();
    bool ordered = !before.empty(), weighted = false;
    for (size_t i = 0; i < before.size(); ++i) {
        ordered &= before[i].ordinal >= 0 &&
                   (i == 0 || before[i].ordinal > before[i - 1].ordinal);
    }
    for (const ovrig_deformer_t &d : deformers) {
        weighted |= d.weight != OVRIG_INVALID_PATH_ID;
    }
    Check(ordered, "each deformer on the body has its place in the order");
    Check(weighted, "a mover with a weight object names it");
    if (before.empty()) {
        ovrig_scene_close(scene);
        return;
    }
    const ShownFrame rest = Shown(scene, 1.0);
    const std::string parent = ParentOf(Text(scene, before.back().mover));
    for (const Type &t : types) {
        if (!(t.bits & OVRIG_OPERATOR_OFFERED)) {
            continue;
        }
        const std::string path = parent + "/added_" + t.name.substr(0, 3);
        const std::string what = t.type + " on the arm body";
        ovrig_edit_t *edit = nullptr;
        ovrig_scene_begin_edit(scene, Str("Add operator"), &edit);
        Check(ovrig_edit_add_operator(edit, Str(path.c_str()),
                                      Str(t.type.c_str()), body,
                                      before.back().mover) == OVRIG_OK,
              "an operator is queued to run after the last");
        const ovrig_path_id_t added = Id(scene, path.c_str());
        const bool committed = ovrig_edit_commit(edit) == OVRIG_OK;
        Check(committed, ("adding commits: " + what).c_str());
        if (!committed) {
            continue;
        }
        const ShownFrame posed = Shown(scene, 1.0);
        Check(posed.points.size() == rest.points.size() &&
                  !posed.points.empty(),
              ("the meshes still draw: " + what).c_str());
        Check(read(), "the deformers read again");
        const std::vector<ovrig_deformer_t> now = onBody();
        if (t.waits) {
            // Set aside by the compile: listed first with no place in the
            // order, and the meshes are as they were.
            Check(now.size() == before.size() + 1 && now[0].mover == added &&
                      now[0].ordinal == -1 && Of(now[0].type_name) == t.type,
                  ("it is listed with no place yet: " + what).c_str());
            Check(stacked(added) == int(OVRIG_EXEC_SKIPPED),
                  ("the exec stack says why it waits: " + what).c_str());
            Check(posed.points == rest.points,
                  ("an unwired operator moves nothing: " + what).c_str());
        } else {
            Check(now.size() == before.size() + 1 &&
                      now.back().mover == added &&
                      now.back().ordinal > before.back().ordinal &&
                      now.back().enabled && Of(now.back().type_name) == t.type,
                  ("it is the body's last deformer: " + what).c_str());
            Check(stacked(added) == int(OVRIG_EXEC_MOVER),
                  ("the exec stack runs it as a mover: " + what).c_str());
        }
        Check(ovrig_scene_undo(scene) == OVRIG_OK, "the add undoes");
        const ShownFrame undone = Shown(scene, 1.0);
        Check(read() && onBody().size() == before.size() &&
                  stacked(added) == -1 && undone.points == rest.points,
              ("one undo takes it away again: " + what).c_str());
    }

    ovrig_edit_t *edit = nullptr;
    ovrig_scene_begin_edit(scene, Str("Add operator"), &edit);
    ovrig_edit_add_operator(edit, Str("/ArmAsset/Rig/bad"),
                            Str("RigExecFloatMathMover"), body,
                            OVRIG_INVALID_PATH_ID);
    Check(ovrig_edit_commit(edit) == OVRIG_INVALID_ARGUMENT,
          "a property mover is no operator on a mesh");
    ovrig_scene_begin_edit(scene, Str("Add operator"), &edit);
    ovrig_edit_add_operator(edit, Str("/ArmAsset/Rig/bad"),
                            Str("RigExecSmoothMover"), root,
                            OVRIG_INVALID_PATH_ID);
    Check(ovrig_edit_commit(edit) == OVRIG_INVALID_ARGUMENT,
          "a prim with no points takes no operator");
    ovrig_scene_begin_edit(scene, Str("Add operator"), &edit);
    ovrig_edit_add_operator(edit, Str(Text(scene, before[0].mover).c_str()),
                            Str("RigExecSmoothMover"), body,
                            OVRIG_INVALID_PATH_ID);
    Check(ovrig_edit_commit(edit) == OVRIG_ERROR,
          "an operator does not replace a prim that is there");
    ovrig_scene_close(scene);
}

struct WeightScene {
    ovrig_scene_t *scene = nullptr;
    std::vector<ovrig_deformer_t> deformers;

    explicit WeightScene(const std::string &layer)
    {
        ovrig_scene_desc_t desc;
        std::memset(&desc, 0, sizeof(desc));
        desc.abi_version = OVRIG_ABI_VERSION;
        desc.root_layer = Str(layer.c_str());
        if (ovrig_scene_open(&desc, &scene) != OVRIG_OK) {
            scene = nullptr;
            return;
        }
        uint32_t n = 0;
        ovrig_scene_deformers(scene, nullptr, 0, &n);
        deformers.resize(n);
        ovrig_scene_deformers(scene, deformers.data(), n, &n);
    }

    ~WeightScene()
    {
        if (scene) {
            ovrig_scene_close(scene);
        }
    }

    // The deformer whose prim has this name.
    ovrig_path_id_t Mover(const std::string &name) const
    {
        for (const ovrig_deformer_t &d : deformers) {
            const std::string path = Text(scene, d.mover);
            if (path.size() > name.size() &&
                path.compare(path.size() - name.size() - 1, name.size() + 1,
                             "/" + name) == 0) {
                return d.mover;
            }
        }
        return OVRIG_INVALID_PATH_ID;
    }

    struct Node {
        ovrig_weight_node_t raw;
        std::string name, type, mode;
    };

    std::vector<Node> Tree(ovrig_path_id_t mover) const
    {
        uint32_t n = 0;
        ovrig_scene_weight_tree(scene, mover, nullptr, 0, &n);
        std::vector<ovrig_weight_node_t> raw(n);
        ovrig_scene_weight_tree(scene, mover, raw.data(), n, &n);
        std::vector<Node> out;
        for (const ovrig_weight_node_t &node : raw) {
            const std::string path = Text(scene, node.prim);
            out.push_back({node, path.substr(path.rfind('/') + 1),
                           Of(node.type_name), Of(node.mode)});
        }
        return out;
    }

    std::vector<float> Field(ovrig_path_id_t mover,
                             ovrig_path_id_t node = OVRIG_INVALID_PATH_ID) const
    {
        uint32_t n = 0;
        if (ovrig_scene_weight_field(scene, mover, node, nullptr, 0, &n) !=
            OVRIG_OK) {
            return {};
        }
        std::vector<float> out(n);
        ovrig_scene_weight_field(scene, mover, node, out.data(), n, &n);
        return out;
    }

    ovrig_status_t Edit(ovrig_path_id_t mover, ovrig_path_id_t node,
                        ovrig_weight_op_t op, const char *text = "",
                        const std::vector<double> &values = {}) const
    {
        ovrig_edit_t *edit = nullptr;
        ovrig_scene_begin_edit(scene, Str("Weights"), &edit);
        ovrig_edit_weight(edit, mover, node, op, Str(text), values.data(),
                          uint32_t(values.size()));
        return ovrig_edit_commit(edit);
    }
};

bool
Near(const std::vector<float> &a, const std::vector<float> &b,
     float within = 1e-5f)
{
    if (a.size() != b.size() || a.empty()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::abs(a[i] - b[i]) > within) {
            return false;
        }
    }
    return true;
}

struct SurfaceTouch {
    ovrig_status_t status = OVRIG_OK;
    std::vector<uint32_t> points;
    std::vector<float> distances;
    std::vector<float> rim; // six a segment
};

SurfaceTouch
Along(ovrig_scene_t *scene, ovrig_path_id_t mesh, uint32_t face,
      const std::array<double, 3> &at, double radius)
{
    SurfaceTouch out;
    uint32_t n = 0, segments = 0;
    out.status =
        ovrig_scene_points_along(scene, mesh, face, at.data(), radius, nullptr,
                                 nullptr, 0, &n, nullptr, 0, &segments);
    out.points.resize(n);
    out.distances.resize(n);
    out.rim.resize(size_t(segments) * 6);
    if (out.status == OVRIG_OK) {
        ovrig_scene_points_along(scene, mesh, face, at.data(), radius,
                                 out.points.data(), out.distances.data(), n, &n,
                                 out.rim.data(), segments, &segments);
    }
    return out;
}

// Two flat sheets of 5 by 5 quads, one unit a quad, a tenth apart, in one
// mesh that does not join them: points 0 to 35 below, 36 to 71 above.
std::string
SheetsLayer()
{
    std::ostringstream text;
    text << "#usda 1.0\n(\n    defaultPrim = \"Sheets\"\n"
         << "    upAxis = \"Z\"\n)\n\ndef Mesh \"Sheets\"\n{\n"
         << "    int[] faceVertexCounts = [";
    for (int i = 0; i < 50; ++i) {
        text << (i ? "," : "") << 4;
    }
    text << "]\n    int[] faceVertexIndices = [";
    for (int sheet = 0; sheet < 2; ++sheet) {
        for (int y = 0; y < 5; ++y) {
            for (int x = 0; x < 5; ++x) {
                const int a = sheet * 36 + y * 6 + x;
                text << (sheet + y + x ? "," : "") << a << "," << a + 1 << ","
                     << a + 7 << "," << a + 6;
            }
        }
    }
    text << "]\n    point3f[] points = [";
    for (int sheet = 0; sheet < 2; ++sheet) {
        for (int i = 0; i < 36; ++i) {
            text << (sheet + i ? "," : "") << "(" << i % 6 << "," << i / 6
                 << "," << sheet * 0.1 << ")";
        }
    }
    text << "]\n    uniform token subdivisionScheme = \"none\"\n}\n";
    return text.str();
}

struct SkinRead {
    ovrig_skin_layout_t layout{};
    std::vector<std::vector<float>> weights; // an influence each
    std::vector<float> total;

    bool operator==(const SkinRead &other) const
    {
        return layout.element_size == other.layout.element_size &&
               layout.point_count == other.layout.point_count &&
               weights == other.weights && total == other.total;
    }
};

SkinRead
ReadSkin(ovrig_scene_t *scene, ovrig_path_id_t mover)
{
    SkinRead out;
    ovrig_scene_skin_layout(scene, mover, &out.layout);
    const auto read = [&](uint32_t influence) {
        uint32_t n = 0;
        ovrig_scene_skin_weights(scene, mover, influence, nullptr, 0, &n);
        std::vector<float> weights(n);
        ovrig_scene_skin_weights(scene, mover, influence, weights.data(), n,
                                 &n);
        return weights;
    };
    for (uint32_t i = 0; i < out.layout.influence_count; ++i) {
        out.weights.push_back(read(i));
    }
    out.total = read(OVRIG_SKIN_ALL_INFLUENCES);
    return out;
}

ovrig_status_t
PaintSkin(ovrig_scene_t *scene, ovrig_path_id_t mover, uint32_t influence,
          const std::vector<uint32_t> &points, float weight,
          bool normalise = true)
{
    const std::vector<float> weights(points.size(), weight);
    ovrig_edit_t *edit = nullptr;
    ovrig_scene_begin_edit(scene, Str("Paint joint weights"), &edit);
    ovrig_edit_skin_weights(edit, mover, influence, points.data(),
                            weights.data(), uint32_t(points.size()), normalise);
    return ovrig_edit_commit(edit);
}

bool
SumsToOne(const std::vector<float> &total)
{
    for (float sum : total) {
        if (std::abs(sum - 1.0f) > 1e-5f) {
            return false;
        }
    }
    return !total.empty();
}

// A brush goes along the surface: not to a sheet a tenth away, nor from
// one leg to the other.
void
CheckSurface(const char *scratch, const char *biped)
{
    namespace fs = std::filesystem;
    if (scratch) {
        const fs::path file = fs::u8path(scratch) / "sheets.usda";
        fs::create_directories(file.parent_path());
        std::ofstream(file, std::ios::binary) << SheetsLayer();
        WeightScene sheets(file.u8string());
        if (!sheets.scene) {
            Check(false, "the two sheets open");
            return;
        }
        const ovrig_path_id_t mesh = Id(sheets.scene, "/Sheets");
        const double above[3] = {2.4, 2.6, 5.0};
        const double down[3] = {0.0, 0.0, -1.0};
        ovrig_mesh_hit_t hit;
        Check(ovrig_scene_mesh_cast(sheets.scene, above, down, &hit) ==
                      OVRIG_OK &&
                  hit.mesh == mesh && std::abs(hit.position[2] - 0.1) < 1e-6,
              "a ray from above meets the upper sheet");
        const double radius = 1.6;
        const SurfaceTouch touch =
            Along(sheets.scene, mesh, hit.face,
                  {hit.position[0], hit.position[1], hit.position[2]}, radius);
        // What a straight measure would take in, sheet by sheet.
        size_t straight[2] = {0, 0};
        for (int i = 0; i < 72; ++i) {
            const double dx = i % 36 % 6 - hit.position[0];
            const double dy = i % 36 / 6 - hit.position[1];
            const double dz = i / 36 * 0.1 - hit.position[2];
            straight[i / 36] +=
                std::sqrt(dx * dx + dy * dy + dz * dz) <= radius ? 1 : 0;
        }
        bool upper = !touch.points.empty(), noShorter = true;
        for (size_t i = 0; i < touch.points.size(); ++i) {
            const int p = int(touch.points[i]);
            upper = upper && p >= 36;
            const double dx = p % 36 % 6 - hit.position[0];
            const double dy = p % 36 / 6 - hit.position[1];
            noShorter =
                noShorter &&
                touch.distances[i] >= std::sqrt(dx * dx + dy * dy) - 1e-4 &&
                touch.distances[i] <= radius;
        }
        Check(straight[0] > 0 && upper,
              "the brush paints the sheet it met, not the one a tenth "
              "beneath it");
        Check(noShorter && touch.points.size() <= straight[1] &&
                  touch.points.size() >= 4,
              "a surface distance is no shorter than the straight one");
        bool onSheet = !touch.rim.empty();
        for (size_t i = 0; i < touch.rim.size(); i += 3) {
            onSheet = onSheet && std::abs(touch.rim[i + 2] - 0.1f) < 1e-5f;
        }
        Check(onSheet, "the line at the radius lies on that sheet");
        const SurfaceTouch wide =
            Along(sheets.scene, mesh, hit.face,
                  {hit.position[0], hit.position[1], hit.position[2]}, 100.0);
        Check(wide.points.size() == 36 && wide.points.front() == 36,
              "however wide, it stays on the part the face is joined to");
    }
    if (!biped) {
        return;
    }
    WeightScene body(biped);
    if (!body.scene) {
        Check(false, "the biped opens for its surface");
        return;
    }
    ovrig_pose_packet_t packet;
    const ovrig_path_id_t skin = body.Mover("body_geo_skin");
    ovrig_path_id_t mesh = OVRIG_INVALID_PATH_ID;
    for (const ovrig_deformer_t &d : body.deformers) {
        if (d.mover == skin) {
            mesh = d.mesh;
        }
    }
    std::vector<float> points;
    if (ovrig_scene_set_time(body.scene, 1.0) == OVRIG_OK &&
        ovrig_scene_acquire_pose(body.scene, &packet) == OVRIG_OK) {
        for (uint32_t i = 0; i < packet.points_count; ++i) {
            if (packet.points[i].prim == mesh) {
                points.assign(packet.points[i].points,
                              packet.points[i].points +
                                  size_t(packet.points[i].point_count) * 3);
            }
        }
        ovrig_scene_release_pose(body.scene, &packet);
    }
    const size_t count = points.size() / 3;
    if (count < 10000) {
        Check(false, "the biped's body is posed");
        return;
    }
    float lo[3] = {1e30f, 1e30f, 1e30f}, hi[3] = {-1e30f, -1e30f, -1e30f};
    for (size_t i = 0; i < points.size(); ++i) {
        lo[i % 3] = std::min(lo[i % 3], points[i]);
        hi[i % 3] = std::max(hi[i % 3], points[i]);
    }
    // The front of the left shin: the foremost point a quarter of the way
    // up, well to the left of the middle.
    const float height = lo[1] + (hi[1] - lo[1]) * 0.25f;
    const float middle = (lo[0] + hi[0]) * 0.5f;
    int shin = -1;
    for (size_t i = 0; i < count; ++i) {
        const float *p = &points[3 * i];
        if (p[0] > middle + 1.0f && std::abs(p[1] - height) < 1.0f &&
            (shin < 0 || p[2] > points[3 * size_t(shin) + 2])) {
            shin = int(i);
        }
    }
    if (shin < 0) {
        Check(false, "the biped has a left shin");
        return;
    }
    const double from[3] = {points[3 * size_t(shin)],
                            points[3 * size_t(shin) + 1] + 0.05,
                            double(hi[2]) + 100.0};
    const double back[3] = {0.0, 0.0, -1.0};
    ovrig_mesh_hit_t hit;
    if (ovrig_scene_mesh_cast(body.scene, from, back, &hit) != OVRIG_OK ||
        hit.mesh != mesh) {
        Check(false, "a ray from the front meets the left shin");
        return;
    }
    const auto away = [&](size_t i) {
        double sum = 0.0;
        for (int k = 0; k < 3; ++k) {
            const double d = points[3 * i + size_t(k)] - hit.position[k];
            sum += d * d;
        }
        return std::sqrt(sum);
    };
    // Wide enough to take in the nearest of the right leg, in space.
    double radius = 1e30;
    for (size_t i = 0; i < count; ++i) {
        if (points[3 * i] < middle - 1.0f) {
            radius = std::min(radius, away(i));
        }
    }
    radius *= 1.25;
    size_t across = 0;
    for (size_t i = 0; i < count; ++i) {
        across += points[3 * i] < middle - 1.0f && away(i) <= radius ? 1 : 0;
    }
    const std::array<double, 3> at = {hit.position[0], hit.position[1],
                                      hit.position[2]};
    const SurfaceTouch touch = Along(body.scene, mesh, hit.face, at, radius);
    bool left = touch.points.size() > 8, bounded = true;
    for (size_t i = 0; i < touch.points.size(); ++i) {
        left = left && points[3 * size_t(touch.points[i])] > middle;
        bounded = bounded && touch.distances[i] <= radius &&
                  touch.distances[i] >= away(touch.points[i]) - 1e-3;
    }
    Check(across > 0 && left,
          "a dab on one leg does not touch the other, though it is within "
          "the radius in space");
    Check(bounded && !touch.rim.empty(),
          "its distances are along the leg and it has a line at the radius");
    // What a dab costs at the panel's first radius.
    const double brush = std::sqrt(double(hi[0] - lo[0]) * (hi[0] - lo[0]) +
                                   double(hi[1] - lo[1]) * (hi[1] - lo[1]) +
                                   double(hi[2] - lo[2]) * (hi[2] - lo[2])) *
                         0.06;
    for (const double r : {brush, brush * 4.0}) {
        const SurfaceTouch one = Along(body.scene, mesh, hit.face, at, r);
        std::vector<uint32_t> index(count);
        std::vector<float> distance(count), rim(count * 6);
        uint32_t n = 0, segments = 0;
        const auto start = std::chrono::steady_clock::now();
        const int laps = 200;
        for (int i = 0; i < laps; ++i) {
            ovrig_scene_points_along(body.scene, mesh, hit.face, at.data(), r,
                                     index.data(), distance.data(),
                                     uint32_t(count), &n, rim.data(),
                                     uint32_t(count), &segments);
        }
        const double micros = std::chrono::duration<double, std::micro>(
                                  std::chrono::steady_clock::now() - start)
                                  .count() /
                              laps;
        std::printf("surface dab: %zu points, radius %.2f: %zu reached, "
                    "%u rim segments, %.1f us\n",
                    count, r, one.points.size(), segments, micros);
        Check(micros < 4000.0, "a dab on the biped is well inside a frame");
    }
}

// A skin mover's joint weights are edited an influence at a time.
void
CheckSkinWeights(const std::string &examples, const char *biped)
{
    WeightScene strips(examples + "/../docs/examples/skin_mover.usda");
    if (!strips.scene) {
        Check(false, "the skin example opens");
        return;
    }
    ovrig_scene_t *scene = strips.scene;
    const ovrig_path_id_t skin = strips.Mover("StripLinearSkin");
    const SkinRead authored = ReadSkin(scene, skin);
    Check(authored.layout.element_size == 2 &&
              authored.layout.point_count == 50 &&
              authored.layout.influence_count == 3 &&
              authored.layout.editable && SumsToOne(authored.total),
          "the strip's skin has two slots a point, three influences and "
          "rows that sum to one");
    const ShownFrame posed = Shown(scene, 1006.0);

    // Point 0 is all the root's and point 8 all the middle's: the tip
    // takes the slot each leaves unused, so the layout is as it was.
    Check(PaintSkin(scene, skin, 2, {0, 8}, 0.5f) == OVRIG_OK,
          "an influence is painted onto two points");
    const SkinRead painted = ReadSkin(scene, skin);
    Check(painted.layout.element_size == 2 && SumsToOne(painted.total) &&
              std::abs(painted.weights[2][0] - 0.5f) < 1e-6f &&
              std::abs(painted.weights[0][0] - 0.5f) < 1e-6f &&
              std::abs(painted.weights[2][8] - 0.5f) < 1e-6f &&
              std::abs(painted.weights[1][8] - 0.5f) < 1e-6f &&
              painted.weights[0][8] == 0.0f &&
              painted.weights[0][2] == authored.weights[0][2],
          "it takes a slot of no weight, the others are scaled and every "
          "row still sums to one");
    const ShownFrame moved = Shown(scene, 1006.0);
    Check(moved.points.size() == posed.points.size() && !moved.points.empty() &&
              moved.points != posed.points,
          "the points move with the new weights");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              ReadSkin(scene, skin) == authored &&
              Shown(scene, 1006.0).points == posed.points,
          "one undo restores the weights exactly");
    Check(ovrig_scene_redo(scene) == OVRIG_OK &&
              ReadSkin(scene, skin) == painted &&
              ovrig_scene_undo(scene) == OVRIG_OK,
          "and redo paints them again");

    // Point 4 is half the root's and half the middle's: a third influence
    // needs a third slot, on every point.
    Check(PaintSkin(scene, skin, 2, {4}, 0.5f) == OVRIG_OK,
          "an influence is painted onto a point with no slot left");
    const SkinRead grown = ReadSkin(scene, skin);
    bool others = grown.weights.size() == 3;
    for (size_t i = 0; others && i < 3; ++i) {
        for (size_t p = 0; p < 50; ++p) {
            others = others &&
                     (p == 4 || grown.weights[i][p] == authored.weights[i][p]);
        }
    }
    Check(grown.layout.element_size == 3 && grown.layout.point_count == 50 &&
              SumsToOne(grown.total) &&
              std::abs(grown.weights[2][4] - 0.5f) < 1e-6f &&
              std::abs(grown.weights[0][4] - 0.25f) < 1e-6f &&
              std::abs(grown.weights[1][4] - 0.25f) < 1e-6f && others,
          "every row grows a slot, the point's three sum to one and no "
          "other point changes");
    const ShownFrame regrown = Shown(scene, 1006.0);
    Check(regrown.points.size() == posed.points.size() &&
              regrown.points != posed.points,
          "the rig evaluates with the new layout and the point moves");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              ReadSkin(scene, skin) == authored &&
              Shown(scene, 1006.0).points == posed.points,
          "one undo puts the layout back exactly");

    Check(PaintSkin(scene, skin, 2, {4}, 0.5f, false) == OVRIG_OK &&
              std::abs(ReadSkin(scene, skin).total[4] - 1.5f) < 1e-6f &&
              ReadSkin(scene, skin).weights[0][4] == 0.5f &&
              ovrig_scene_undo(scene) == OVRIG_OK,
          "without normalising the others are left as they are");
    Check(PaintSkin(scene, skin, 0, {0}, 0.2f) == OVRIG_OK &&
              ReadSkin(scene, skin) == authored,
          "a point's only influence keeps it whole while rows are "
          "normalised");
    ovrig_scene_undo(scene);
    Check(PaintSkin(scene, skin, 7, {0}, 0.5f) == OVRIG_INVALID_ARGUMENT &&
              PaintSkin(scene, skin, 2, {999}, 0.5f) ==
                  OVRIG_INVALID_ARGUMENT &&
              PaintSkin(scene, skin, 2, {0},
                        std::numeric_limits<float>::quiet_NaN()) ==
                  OVRIG_INVALID_ARGUMENT &&
              ReadSkin(scene, skin) == authored,
          "an influence or a point it does not have, or a weight that is "
          "no number, is refused and nothing is written");

    // An int array is written through the numbers edit.
    const ovrig_path_id_t indices =
        Id(scene, (Text(scene, skin) + ".rigExec:jointIndices").c_str());
    const std::vector<double> zeros(100, 0.0);
    ovrig_edit_t *edit = nullptr;
    ovrig_scene_begin_edit(scene, Str("Set indices"), &edit);
    ovrig_edit_set_doubles(edit, indices,
                           std::numeric_limits<double>::quiet_NaN(),
                           zeros.data(), 100);
    Check(ovrig_edit_commit(edit) == OVRIG_OK &&
              ReadSkin(scene, skin).weights[0] == authored.total &&
              ovrig_scene_undo(scene) == OVRIG_OK &&
              ReadSkin(scene, skin) == authored,
          "an int array takes numbers and undoes");

    {
        // A layered skin has the same table and takes the same edit.
        WeightScene layered(examples +
                            "/../tests/fixtures/external_op_parity.usda");
        const ovrig_path_id_t layer = layered.scene
                                          ? layered.Mover("RibbonLayer")
                                          : OVRIG_INVALID_PATH_ID;
        if (layer == OVRIG_INVALID_PATH_ID) {
            Check(false, "the layered skin fixture opens");
        } else {
            const SkinRead was = ReadSkin(layered.scene, layer);
            const ShownFrame shown = Shown(layered.scene, 1.0);
            Check(was.layout.editable && was.layout.element_size == 2 &&
                      PaintSkin(layered.scene, layer, 2, {4}, 0.5f) ==
                          OVRIG_OK &&
                      ReadSkin(layered.scene, layer).layout.element_size == 3 &&
                      SumsToOne(ReadSkin(layered.scene, layer).total) &&
                      Shown(layered.scene, 1.0).points.size() ==
                          shown.points.size() &&
                      !shown.points.empty(),
                  "a layered skin's joint weights are painted and it still "
                  "evaluates");
            Check(ovrig_scene_undo(layered.scene) == OVRIG_OK &&
                      ReadSkin(layered.scene, layer) == was,
                  "and undone exactly");
        }
    }
    if (!biped) {
        return;
    }
    WeightScene body(biped);
    if (!body.scene) {
        Check(false, "the biped opens for its joint weights");
        return;
    }
    const ovrig_path_id_t bodySkin = body.Mover("body_geo_skin");
    const SkinRead before = ReadSkin(body.scene, bodySkin);
    const ShownFrame rest = Shown(body.scene, 1.0);
    std::vector<uint32_t> some;
    for (uint32_t p = 0; p < 400; ++p) {
        some.push_back(p * 7);
    }
    const auto start = std::chrono::steady_clock::now();
    const ovrig_status_t status =
        PaintSkin(body.scene, bodySkin, 3, some, 0.5f);
    const double millis = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - start)
                              .count();
    const ShownFrame after = Shown(body.scene, 1.0);
    const SkinRead now = ReadSkin(body.scene, bodySkin);
    std::printf("joint weights: %u points by %u slots, %u influences: a "
                "stroke of 400 points commits in %.0f ms\n",
                now.layout.point_count, now.layout.element_size,
                now.layout.influence_count, millis);
    // The same points again: their rows already hold the influence, so
    // only the weights change.
    const auto again = std::chrono::steady_clock::now();
    const ovrig_status_t second =
        PaintSkin(body.scene, bodySkin, 3, some, 0.25f);
    std::printf("joint weights: with no slot to take, %.0f ms\n",
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - again)
                    .count());
    Check(second == OVRIG_OK && ovrig_scene_undo(body.scene) == OVRIG_OK,
          "a second stroke on the same points is taken and undone");
    Check(
        status == OVRIG_OK && SumsToOne(now.total) == SumsToOne(before.total) &&
            std::abs(now.weights[3][7] - 0.5f) < 1e-6f &&
            after.points.size() == rest.points.size() && !after.points.empty(),
        "the biped's skin takes a stroke and still evaluates");
    Check(ovrig_scene_undo(body.scene) == OVRIG_OK &&
              ReadSkin(body.scene, bodySkin) == before,
          "and one undo restores its weights exactly");
}

void
CheckWeights(const std::string &examples, const char *biped)
{
    const ovrig_path_id_t none = OVRIG_INVALID_PATH_ID;
    {
        // Painted weights: the field is the authored values.
        WeightScene tail(examples + "/01_FkChainTail.usda");
        if (!tail.scene) {
            Check(false, "the tail opens for its weights");
            return;
        }
        const ovrig_path_id_t skin = tail.Mover("Seg1Skin");
        const auto tree = tail.Tree(skin);
        Check(tree.size() == 1 && tree[0].name == "Seg1W" &&
                  tree[0].raw.kind == OVRIG_WEIGHT_STATIC &&
                  tree[0].raw.parent == -1 && tree[0].mode == "dense" &&
                  tree[0].raw.value_count == 10 &&
                  (tree[0].raw.flags & OVRIG_WEIGHT_FIELD) &&
                  (tree[0].raw.flags & OVRIG_WEIGHT_EDITABLE),
              "a painted weight reads as one dense node");
        const std::vector<float> authored = {1, 0.6f, 0.2f, 0, 0,
                                             1, 0.6f, 0.2f, 0, 0};
        Check(Near(tail.Field(skin), authored),
              "the composite's field is what the rig resolved");
        Check(Near(tail.Field(skin, tree[0].raw.prim), authored),
              "a static node's own field is its values");
        const ShownFrame rest = Shown(tail.scene, 1024.0);
        std::vector<double> half(10, 0.5);
        Check(tail.Edit(skin, tree[0].raw.prim, OVRIG_WEIGHT_SET_VALUES, "",
                        half) == OVRIG_OK,
              "dense values commit");
        Check(Near(tail.Field(skin), std::vector<float>(10, 0.5f)),
              "the rig evaluates the new values");
        Check(Shown(tail.scene, 1024.0).points != rest.points,
              "and the mesh moves by them");
        Check(ovrig_scene_undo(tail.scene) == OVRIG_OK &&
                  Near(tail.Field(skin), authored) &&
                  Shown(tail.scene, 1024.0).points == rest.points,
              "one undo brings the painted values back");
        Check(tail.Edit(skin, tree[0].raw.prim, OVRIG_WEIGHT_SET_VALUES, "",
                        {1.0, 0.0}) == OVRIG_INVALID_ARGUMENT &&
                  Near(tail.Field(skin), authored),
              "values that do not fit the mesh are refused");
        // Sparse: two points and the weight of the rest.
        Check(tail.Edit(skin, tree[0].raw.prim, OVRIG_WEIGHT_SET_SPARSE, "",
                        {0, 1.0, 9, 0.25, 0.0}) == OVRIG_OK,
              "sparse values commit");
        std::vector<float> sparse(10, 0.0f);
        sparse[0] = 1.0f;
        sparse[9] = 0.25f;
        Check(tail.Tree(skin)[0].mode == "sparse" &&
                  Near(tail.Field(skin), sparse) &&
                  Near(tail.Field(skin, tree[0].raw.prim), sparse),
              "a sparse weight evaluates and reads point by point");
        Check(tail.Edit(skin, tree[0].raw.prim, OVRIG_WEIGHT_SET_VALUES, "",
                        half) == OVRIG_OK &&
                  tail.Tree(skin)[0].mode == "dense" &&
                  Near(tail.Field(skin), std::vector<float>(10, 0.5f)),
              "painting a sparse weight makes it dense");
        ovrig_scene_undo(tail.scene);
        ovrig_scene_undo(tail.scene);
        Check(tail.Tree(skin)[0].mode == "dense" &&
                  Near(tail.Field(skin), authored),
              "both conversions undo");
        Check(tail.Edit(skin, tree[0].raw.prim, OVRIG_WEIGHT_SET_MODE, "add") ==
                  OVRIG_INVALID_ARGUMENT,
              "a painted weight has no combine mode");
        // A second layer folds with the first under a new combine.
        Check(tail.Edit(skin, none, OVRIG_WEIGHT_ADD, "painted") == OVRIG_OK,
              "a painted layer is added");
        const auto folded = tail.Tree(skin);
        Check(folded.size() == 3 &&
                  folded[0].raw.kind == OVRIG_WEIGHT_COMBINE &&
                  folded[0].mode == "multiply" && folded[1].name == "Seg1W" &&
                  folded[1].raw.parent == 0 && folded[1].raw.depth == 1 &&
                  folded[2].raw.kind == OVRIG_WEIGHT_STATIC &&
                  folded[2].raw.value_count == 10,
              "the mover's weight is now a combine of the two");
        Check(Near(tail.Field(skin), authored) &&
                  Shown(tail.scene, 1024.0).points == rest.points,
              "a new layer changes nothing until it is painted");
        Check(ovrig_scene_undo(tail.scene) == OVRIG_OK &&
                  tail.Tree(skin).size() == 1 &&
                  Near(tail.Field(skin), authored),
              "one undo takes the layer and its combine away");

        uint32_t points = 0;
        ovrig_str_t text{nullptr, 0};
        const ovrig_path_id_t strip =
            Id(tail.scene, "/TailAsset/Geom/TailStrip");
        uint32_t colors = 0;
        Check(ovrig_scene_heat_layer(tail.scene, strip, false, &text, &points,
                                     &colors) == OVRIG_OK &&
                  points == 10 && colors == 10 &&
                  Of(text).find("primvars:displayColor") != std::string::npos &&
                  Of(text).find("interpolation = \"vertex\"") !=
                      std::string::npos,
              "the heat layer is the mesh with a colour a point");
        const SurfaceTouch all = Along(tail.scene, strip, 0, {0, 0, 0}, 1e6);
        Check(all.status == OVRIG_OK && all.points.size() == 10,
              "every point of the strip is within a huge brush");
        Check(Along(tail.scene, strip, 0, {0, 0, 0}, 0.0).points.size() <= 1,
              "and at most one under a brush of no size");
        Check(Along(tail.scene, strip, 999, {0, 0, 0}, 1e6).points.empty(),
              "a face the mesh does not have reaches nothing");
    }
    {
        WeightScene volumes(examples + "/11_VolumeWeights.usda");
        if (!volumes.scene) {
            Check(false, "the volume example opens");
            return;
        }
        ovrig_scene_set_time(volumes.scene, 1001.0);
        const ovrig_path_id_t mid = volumes.Mover("MidMatrix");
        const auto tree = volumes.Tree(mid);
        Check(tree.size() == 3 && tree[0].name == "MidCombined" &&
                  tree[0].raw.kind == OVRIG_WEIGHT_COMBINE &&
                  tree[0].mode == "multiply" && tree[1].name == "MidBall" &&
                  tree[1].raw.kind == OVRIG_WEIGHT_SPHERE &&
                  tree[2].name == "MidPlane" &&
                  tree[2].raw.kind == OVRIG_WEIGHT_PLANE &&
                  tree[1].raw.parent == 0 && tree[2].raw.parent == 0 &&
                  (tree[1].raw.flags & OVRIG_WEIGHT_VOLUME) &&
                  !(tree[1].raw.flags & OVRIG_WEIGHT_FIELD),
              "a combine reads with its inputs in order");
        const std::vector<float> field = volumes.Field(mid);
        uint32_t count = 0;
        bool unit = field.size() == 12, varied = false;
        for (float w : field) {
            unit &= w >= 0.0f && w <= 1.0f;
            varied |= w != field[0];
        }
        Check(unit && varied, "its field is one weight a point, in 0 to 1");
        Check(ovrig_scene_weight_field(volumes.scene, mid, tree[1].raw.prim,
                                       nullptr, 0, &count) == OVRIG_UNAVAILABLE,
              "a volume inside a combine has no field of its own");
        const ShownFrame rest = Shown(volumes.scene, 1001.0);
        const auto same = [&]() {
            return Near(volumes.Field(mid), field) &&
                   Shown(volumes.scene, 1001.0).points == rest.points;
        };
        const auto undone = [&](size_t nodes) {
            return ovrig_scene_undo(volumes.scene) == OVRIG_OK &&
                   volumes.Tree(mid).size() == nodes && same();
        };

        Check(volumes.Edit(mid, tree[0].raw.prim, OVRIG_WEIGHT_SET_MODE,
                           "add") == OVRIG_OK &&
                  volumes.Tree(mid)[0].mode == "add" &&
                  !Near(volumes.Field(mid), field),
              "a combine's mode changes what the rig resolves");
        Check(undone(3), "the mode undoes");
        Check(volumes.Edit(mid, tree[0].raw.prim, OVRIG_WEIGHT_SET_MODE,
                           "blend") == OVRIG_INVALID_ARGUMENT &&
                  same(),
              "an unknown mode is refused");
        Check(volumes.Edit(mid, tree[0].raw.prim, OVRIG_WEIGHT_SET_STRENGTH, "",
                           {0.5}) == OVRIG_OK,
              "a strength commits");
        std::vector<float> halved = field;
        for (float &w : halved) {
            w *= 0.5f;
        }
        Check(volumes.Tree(mid)[0].raw.strength == 0.5 &&
                  Near(volumes.Field(mid), halved, 1e-4f),
              "and scales the field");
        Check(undone(3), "the strength undoes");
        Check(volumes.Edit(mid, tree[0].raw.prim, OVRIG_WEIGHT_SET_INVERT, "",
                           {1.0}) == OVRIG_OK &&
                  volumes.Tree(mid)[0].raw.invert == 1.0 &&
                  !Near(volumes.Field(mid), field),
              "an invert commits and evaluates");
        Check(undone(3), "the invert undoes");

        Check(volumes.Edit(mid, tree[1].raw.prim, OVRIG_WEIGHT_WRAP) ==
                  OVRIG_OK,
              "a node is wrapped");
        auto wrapped = volumes.Tree(mid);
        Check(wrapped.size() == 4 &&
                  wrapped[1].raw.kind == OVRIG_WEIGHT_COMBINE &&
                  wrapped[2].name == "MidBall" && wrapped[2].raw.parent == 1 &&
                  wrapped[2].raw.depth == 2 && wrapped[3].name == "MidPlane" &&
                  same(),
              "a combine of its own takes its place, and nothing moves");
        Check(volumes.Edit(mid, wrapped[1].raw.prim, OVRIG_WEIGHT_UNWRAP) ==
                  OVRIG_OK,
              "the combine is unwrapped");
        wrapped = volumes.Tree(mid);
        Check(wrapped.size() == 3 && wrapped[1].name == "MidBall" &&
                  wrapped[2].name == "MidPlane" && same(),
              "its input has its place again");
        ovrig_scene_undo(volumes.scene);
        Check(undone(3), "the wrap and the unwrap undo");
        Check(volumes.Edit(mid, tree[0].raw.prim, OVRIG_WEIGHT_UNWRAP) ==
                      OVRIG_INVALID_ARGUMENT &&
                  same(),
              "a root that folds two cannot be unwrapped");

        Check(volumes.Edit(mid, tree[2].raw.prim, OVRIG_WEIGHT_REMOVE) ==
                  OVRIG_OK,
              "a node is removed");
        const auto fewer = volumes.Tree(mid);
        Check(fewer.size() == 2 && fewer[1].name == "MidBall" &&
                  !volumes.Field(mid).empty() &&
                  !Near(volumes.Field(mid), field),
              "the combine folds what is left");
        Check(undone(3), "the removal undoes");

        // A painted layer beside the ball, then painted.
        Check(volumes.Edit(mid, tree[1].raw.prim, OVRIG_WEIGHT_ADD,
                           "painted") == OVRIG_OK,
              "a painted layer is added to the combine");
        const auto painted = volumes.Tree(mid);
        Check(painted.size() == 4 &&
                  painted[2].raw.kind == OVRIG_WEIGHT_STATIC &&
                  painted[2].raw.parent == 0 &&
                  painted[2].raw.value_count == 12 &&
                  painted[3].name == "MidPlane" && same(),
              "it goes after the node it was added beside, all ones");
        std::vector<double> mask(12, 1.0);
        mask[4] = mask[5] = mask[6] = mask[7] = 0.0;
        Check(volumes.Edit(mid, painted[2].raw.prim, OVRIG_WEIGHT_SET_VALUES,
                           "", mask) == OVRIG_OK,
              "it is painted");
        std::vector<float> masked = field;
        masked[4] = masked[5] = masked[6] = masked[7] = 0.0f;
        Check(Near(volumes.Field(mid), masked, 1e-4f),
              "and masks the composite where it is zero");
        ovrig_scene_undo(volumes.scene);
        Check(undone(3), "the paint and the layer undo");

        // A new sphere holds the whole mesh until it is pulled in or moved.
        Check(volumes.Edit(mid, none, OVRIG_WEIGHT_ADD, "sphere") == OVRIG_OK,
              "a sphere is added");
        const auto placed = volumes.Tree(mid);
        Check(placed.size() == 4 && placed[3].raw.kind == OVRIG_WEIGHT_SPHERE &&
                  (placed[3].raw.flags & OVRIG_WEIGHT_FALLOFF) &&
                  (placed[3].raw.flags & OVRIG_WEIGHT_STRENGTH) &&
                  placed[3].raw.falloff_max > placed[3].raw.falloff_min &&
                  same(),
              "it starts around every point");
        ovrig_control_frame_t frame;
        Check(ovrig_scene_control_frame(volumes.scene, placed[3].raw.prim,
                                        &frame) == OVRIG_OK &&
                  std::abs(frame.world[13] - 5.0) < 1e-6,
              "a volume has a frame for the gizmo, at the mesh's middle");
        const double band = placed[3].raw.falloff_min;
        Check(volumes.Edit(mid, placed[3].raw.prim, OVRIG_WEIGHT_SET_FALLOFF,
                           "", {0.0, band * 0.25}) == OVRIG_OK &&
                  volumes.Tree(mid)[3].raw.falloff_max == band * 0.25 &&
                  !Near(volumes.Field(mid), field),
              "pulling its band in changes the field");
        const std::vector<float> pulled = volumes.Field(mid);
        const std::string tx =
            Text(volumes.scene, placed[3].raw.prim) + ".avars:ty";
        const std::string sx =
            Text(volumes.scene, placed[3].raw.prim) + ".avars:sx";
        const double up = 3.0;
        const double one = 1.0;
        // A gizmo previews every avar it knows, the scales a volume lacks
        // among them.
        const ovrig_value_override_t previewed[2] = {
            {Id(volumes.scene, tx.c_str()), &up, 1},
            {Id(volumes.scene, sx.c_str()), &one, 1}};
        ovrig_pose_packet_t posed{};
        Check(ovrig_scene_set_overrides(volumes.scene, previewed, 2) ==
                      OVRIG_OK &&
                  ovrig_scene_acquire_pose(volumes.scene, &posed) == OVRIG_OK,
              "a gizmo's preview of a volume is taken, scales and all");
        ovrig_scene_release_pose(volumes.scene, &posed);
        Check(!Near(volumes.Field(mid), pulled),
              "and the field follows the preview");
        ovrig_scene_set_overrides(volumes.scene, nullptr, 0);
        ovrig_scene_acquire_pose(volumes.scene, &posed);
        ovrig_scene_release_pose(volumes.scene, &posed);
        Check(Near(volumes.Field(mid), pulled), "and goes back when let go");
        ovrig_edit_t *move = nullptr;
        ovrig_scene_begin_edit(volumes.scene, Str("Move volume"), &move);
        ovrig_edit_set_doubles(move, Id(volumes.scene, tx.c_str()),
                               std::numeric_limits<double>::quiet_NaN(), &up,
                               1);
        Check(ovrig_edit_commit(move) == OVRIG_OK &&
                  !volumes.Field(mid).empty() &&
                  !Near(volumes.Field(mid), pulled),
              "moving the volume changes the field");
        Check(ovrig_scene_control_frame(volumes.scene, placed[3].raw.prim,
                                        &frame) == OVRIG_OK &&
                  std::abs(frame.world[13] - 8.0) < 1e-6,
              "and its frame follows");
        ovrig_scene_undo(volumes.scene);
        ovrig_scene_undo(volumes.scene);
        Check(undone(3), "the move, the band and the sphere undo");
        Check(volumes.Edit(mid, none, OVRIG_WEIGHT_ADD, "plane") == OVRIG_OK &&
                  volumes.Tree(mid).size() == 4 &&
                  volumes.Tree(mid)[3].raw.kind == OVRIG_WEIGHT_PLANE && same(),
              "a plane is added and starts with every point on");
        Check(undone(3), "the plane undoes");
        Check(volumes.Edit(mid, none, OVRIG_WEIGHT_ADD, "cube") ==
                      OVRIG_INVALID_ARGUMENT &&
                  volumes.Tree(mid).size() == 3 && same(),
              "an unknown kind is refused and leaves nothing behind");

        // An animated band is not a field to drag.
        const ovrig_path_id_t shoulder = volumes.Mover("ShoulderMatrix");
        const auto ball = volumes.Tree(shoulder);
        Check(ball.size() == 1 && ball[0].name == "ShoulderVolume" &&
                  !(ball[0].raw.flags & OVRIG_WEIGHT_FALLOFF) &&
                  (ball[0].raw.flags & OVRIG_WEIGHT_STRENGTH) &&
                  ball[0].raw.falloff_max == 3.0,
              "an animated falloff reads at the time and says it is animated");
        Check(volumes.Edit(shoulder, ball[0].raw.prim, OVRIG_WEIGHT_SET_FALLOFF,
                           "", {0.0, 1.0}) == OVRIG_INVALID_ARGUMENT,
              "and is not overwritten");
        const std::vector<float> early = volumes.Field(shoulder);
        ovrig_scene_set_time(volumes.scene, 1048.0);
        Check(volumes.Tree(shoulder)[0].raw.falloff_max == 6.0 &&
                  !Near(volumes.Field(shoulder), early),
              "the field follows the animation");
        ovrig_scene_set_time(volumes.scene, 1001.0);
        Check(volumes.Edit(shoulder, ball[0].raw.prim, OVRIG_WEIGHT_REMOVE) ==
                      OVRIG_OK &&
                  volumes.Tree(shoulder).empty() &&
                  Near(volumes.Field(shoulder), std::vector<float>(12, 1.0f)),
              "a mover with its weight removed is weighted one everywhere");
        Check(ovrig_scene_undo(volumes.scene) == OVRIG_OK &&
                  volumes.Tree(shoulder).size() == 1 &&
                  Near(volumes.Field(shoulder), early),
              "the removal of a root undoes");
    }
    if (biped) {
        WeightScene body(biped);
        if (!body.scene) {
            Check(false, "the biped opens for its weights");
            return;
        }
        const ovrig_path_id_t skin = body.Mover("body_geo_skin");
        uint32_t influences = 0, points = 0;
        Check(ovrig_scene_skin_influences(body.scene, skin, nullptr, 0,
                                          &influences) == OVRIG_OK &&
                  influences > 10,
              "the biped's skin lists its influences");
        Check(ovrig_scene_skin_weights(body.scene, skin, 0, nullptr, 0,
                                       &points) == OVRIG_OK &&
                  points > 10000,
              "and an influence's weights are one a point");
        std::vector<float> weights(points);
        ovrig_scene_skin_weights(body.scene, skin, 0, weights.data(), points,
                                 &points);
        float most = 0.0f;
        for (float w : weights) {
            most = std::max(most, w);
        }
        Check(most > 0.0f && most <= 1.0001f, "they are weights");
        Check(body.Tree(skin).empty() && body.Field(skin).size() == points,
              "a skin with no envelope is weighted one everywhere");
        const ShownFrame rest = Shown(body.scene, 1.0);
        Check(body.Edit(skin, OVRIG_INVALID_PATH_ID, OVRIG_WEIGHT_ADD,
                        "painted") == OVRIG_OK &&
                  body.Tree(skin).size() == 1 &&
                  body.Tree(skin)[0].raw.value_count == points &&
                  Shown(body.scene, 1.0).points == rest.points,
              "an envelope is painted onto the biped's skin without moving it");
        Check(ovrig_scene_undo(body.scene) == OVRIG_OK &&
                  body.Tree(skin).empty(),
              "and undoes");
    }
}

void
CheckTouch(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the cube opens for its touch regions");
        return;
    }
    const ovrig_path_id_t box = Id(scene, "/Touch/Geom/box");
    const ovrig_path_id_t top = Id(scene, "/Touch/Rig/TouchPose/Top");
    const ovrig_path_id_t sides = Id(scene, "/Touch/Rig/TouchPose/Sides");
    const ovrig_path_id_t topCtl = Id(scene, "/Touch/Rig/TopCtl");
    const ovrig_path_id_t sideCtl = Id(scene, "/Touch/Rig/SideCtl");

    ovrig_touch_region_t regions[4];
    uint32_t n = 0;
    Check(ovrig_scene_touch_regions(scene, regions, 4, &n) == OVRIG_OK &&
              n == 2,
          "the face regions are listed and the point region is not");
    if (n == 2) {
        Check(regions[0].region == top && regions[0].mesh == box &&
                  regions[0].control == topCtl,
              "the top region names its mesh and control");
        Check(regions[0].color[2] == 1.0f && regions[0].color[0] == 0.0f &&
                  std::fabs(regions[0].color[3] - 0.4f) < 1e-6f,
              "a region's own colour wins, with the scope's alpha");
        Check(regions[1].region == sides && regions[1].control == sideCtl &&
                  regions[1].color[1] == 1.0f && regions[1].color[0] == 0.0f,
              "a region with no colour takes the palette's in turn");
        const float *hover = regions[1].hover;
        Check(std::max({hover[0], hover[1], hover[2]}) == 1.0f,
              "a region's hover colour has its brightest channel at one");
        Check(std::fabs(regions[0].lead[1] - 0.95f) < 1e-6f &&
                  regions[0].lead[0] < 0.2f &&
                  std::fabs(regions[0].selected[0] - 0.62f) < 1e-6f &&
                  regions[0].selected[0] == regions[0].selected[2],
              "the lead is the scope's green and the selected its grey");
    }

    uint32_t counts[2], faceCount = 0, pointCount = 0;
    float corners[12];
    Check(ovrig_scene_touch_polygons(scene, top, counts, 2, &faceCount, corners,
                                     4, &pointCount) == OVRIG_OK &&
              faceCount == 1 && pointCount == 4 && counts[0] == 4 &&
              std::fabs(corners[2] - 1.0f) < 1e-6f &&
              std::fabs(corners[0] - 10.0f) <= 1.0f,
          "the top region is one posed quad");
    Check(ovrig_scene_touch_polygons(scene, sides, nullptr, 0, &faceCount,
                                     nullptr, 0, &pointCount) == OVRIG_OK &&
              faceCount == 3 && pointCount == 12,
          "a call with no room reports the sizes");
    Check(ovrig_scene_touch_polygons(scene, box, nullptr, 0, &faceCount,
                                     nullptr, 0,
                                     &pointCount) == OVRIG_NOT_FOUND,
          "a mesh is not a region");

    const double eye[3] = {10, 0, 5};
    const double probes[9] = {10, 0, 3, 10, 0, 1, 10, 0, -3};
    uint8_t hidden[3] = {9, 9, 9};
    Check(ovrig_scene_touch_occluded(scene, eye, probes, 3, hidden) ==
                  OVRIG_OK &&
              hidden[0] == 0 && hidden[1] == 0 && hidden[2] == 1,
          "the cube hides a point under it, not one on or above its top");
    const double over[3] = {-20, 0, 5};
    const double under[6] = {-20, 0, -3, -40, 0, -3};
    Check(ovrig_scene_touch_occluded(scene, over, under, 1, hidden) ==
                  OVRIG_OK &&
              hidden[0] == 1,
          "a drawn mesh no touch scope names hides what is under it");
    const double aside[3] = {-40, 0, 5};
    Check(ovrig_scene_touch_occluded(scene, aside, under + 3, 1, hidden) ==
                  OVRIG_OK &&
              hidden[0] == 0,
          "a guide hides nothing");

    ovrig_touch_mesh_t meshes[2];
    Check(ovrig_scene_touch_meshes(scene, meshes, 2, &n) == OVRIG_OK &&
              n == 1 && meshes[0].mesh == box,
          "the cube is the one touch mesh");
    if (n == 1) {
        const double lo[3] = {9, -1, -1}, hi[3] = {11, 1, 1};
        Check(Near(meshes[0].lo, lo, 3) && Near(meshes[0].hi, hi, 3),
              "its bounds are posed into world space");
    }

    ovrig_touch_hit_t hit;
    const double above[3] = {10, 0, 5}, down[3] = {0, 0, -2};
    Check(ovrig_scene_touch_cast(scene, above, down, &hit) == OVRIG_OK &&
              hit.mesh == box && hit.region == top &&
              std::fabs(hit.distance - 4.0) < 1e-6,
          "a ray down onto the cube meets the top region");
    const double before[3] = {10, -5, 0}, along[3] = {0, 1, 0};
    Check(ovrig_scene_touch_cast(scene, before, along, &hit) == OVRIG_OK &&
              hit.region == sides,
          "a ray at the front meets the sides");
    const double left[3] = {5, 0, 0}, right[3] = {1, 0, 0};
    Check(ovrig_scene_touch_cast(scene, left, right, &hit) == OVRIG_OK &&
              hit.mesh == box && hit.region == OVRIG_INVALID_PATH_ID,
          "the left face is skin off every region");
    const double up[3] = {0, 0, 1};
    Check(ovrig_scene_touch_cast(scene, above, up, &hit) == OVRIG_NOT_FOUND,
          "a ray away from the cube meets nothing");
    const double behind[3] = {9.4, -0.6, 5};
    Check(ovrig_scene_touch_cast(scene, behind, down, &hit) == OVRIG_NOT_FOUND,
          "a prop in front of the skin hides it from a touch");
    ovrig_mesh_hit_t prop;
    Check(ovrig_scene_mesh_cast(scene, behind, down, &prop) == OVRIG_OK &&
              prop.mesh == Id(scene, "/Touch/Props/visor"),
          "the ray meets the prop");
    const double beside[3] = {9.4, 0.6, 5};
    Check(ovrig_scene_touch_cast(scene, beside, down, &hit) == OVRIG_OK &&
              hit.mesh == box && hit.region == top,
          "beside the prop the top is touched");

    // The drawn mesh under a ray, touch scope or none: its face, and the
    // vertex of that face nearest the hit.
    ovrig_mesh_hit_t met;
    const double off[3] = {10.6, 0.7, 5};
    const double where[3] = {10.6, 0.7, 1};
    Check(ovrig_scene_mesh_cast(scene, off, down, &met) == OVRIG_OK &&
              met.mesh == box && met.face == 1 && met.point == 6 &&
              Near(met.position, where, 3) &&
              std::fabs(met.distance - 4) < 1e-6,
          "a ray down onto the cube meets its top face nearest corner 6");
    Check(ovrig_scene_mesh_cast(scene, over, down, &met) == OVRIG_OK &&
              met.mesh == Id(scene, "/Touch/Props/floor") && met.face == 0,
          "a drawn mesh no touch scope names is met too");
    Check(ovrig_scene_mesh_cast(scene, aside, down, &met) == OVRIG_NOT_FOUND,
          "a guide is not drawn, so no ray meets it");
    const double none[3] = {0, 0, 0};
    Check(ovrig_scene_mesh_cast(scene, off, none, &met) ==
              OVRIG_INVALID_ARGUMENT,
          "a ray needs a direction");

    ovrig_touch_face_t faces[4];
    Check(ovrig_scene_touch_faces(scene, top, faces, 4, &n) == OVRIG_OK &&
              n == 1,
          "the top region has one face");
    if (n == 1) {
        const float center[3] = {10, 0, 1}, normal[3] = {0, 0, 1};
        bool near = true;
        for (int k = 0; k < 3; ++k) {
            near &= std::fabs(faces[0].center[k] - center[k]) < 1e-5f &&
                    std::fabs(faces[0].normal[k] - normal[k]) < 1e-5f;
        }
        Check(near, "its face sits on top, facing up");
    }
    Check(ovrig_scene_touch_faces(scene, sides, faces, 4, &n) == OVRIG_OK &&
              n == 3,
          "the sides keep the faces they list and drop the one out of range");
    Check(ovrig_scene_touch_faces(scene, box, faces, 4, &n) == OVRIG_NOT_FOUND,
          "a mesh is not a region");

    float segments[8 * 6];
    Check(ovrig_scene_touch_outline(scene, top, segments, 8, &n) == OVRIG_OK &&
              n == 4,
          "the top's border is its four edges");
    Check(ovrig_scene_touch_outline(scene, sides, segments, 8, &n) ==
                  OVRIG_OK &&
              n == 8,
          "edges two of a region's faces share are inside it");

    ovrig_edit_t *edit = nullptr;
    ovrig_scene_begin_edit(scene, Str("Point the top at the sides"), &edit);
    const ovrig_path_id_t rel =
        Id(scene, "/Touch/Rig/TouchPose/Top.rigExec:touch:control");
    ovrig_edit_set_targets(edit, rel, &sideCtl, 1);
    Check(ovrig_edit_commit(edit) == OVRIG_OK &&
              ovrig_scene_touch_regions(scene, regions, 4, &n) == OVRIG_OK &&
              n == 2 && regions[0].control == sideCtl,
          "an edit to a region is seen at once");
    ovrig_scene_close(scene);
}

// The stage's files: the dirty flag, saving a layer to its own file, a copy
// of the root layer for another place, save as beside the root layer and
// into another directory, and what is refused. Works in a scratch directory
// it makes.
void
CheckFiles(const char *scratchArg)
{
    namespace fs = std::filesystem;
    const fs::path scratch = fs::u8path(scratchArg);
    std::error_code ignored;
    fs::remove_all(scratch, ignored);
    fs::create_directories(scratch / "sub");
    fs::create_directories(scratch / "elsewhere");
    auto write = [](const fs::path &file, const char *text) {
        std::ofstream(file, std::ios::binary) << text;
    };
    auto read = [](const fs::path &file) {
        std::ostringstream text;
        text << std::ifstream(file, std::ios::binary).rdbuf();
        return text.str();
    };
    auto holds = [&](const fs::path &file, const char *text) {
        return read(file).find(text) != std::string::npos;
    };
    write(scratch / "asset.usda",
          "#usda 1.0\n(\n    defaultPrim = \"A\"\n)\n\n"
          "def Xform \"A\"\n{\n    double size = 1\n}\n");
    write(scratch / "sub" / "anim.usda",
          "#usda 1.0\n\nover \"Shot\"\n{\n    double gain = 3\n}\n");
    write(scratch / "root.usda",
          "#usda 1.0\n(\n    defaultPrim = \"Shot\"\n    subLayers = [\n"
          "        @./sub/anim.usda@\n    ]\n)\n\ndef Xform \"Shot\"\n{\n"
          "    double weight = 2\n    asset tex = @./asset.usda@\n\n"
          "    def Xform \"Hand\" (\n"
          "        prepend references = @./asset.usda@\n    )\n    {\n    }\n"
          "}\n");

    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.load_payloads = true;
    const std::string rootFile = (scratch / "root.usda").generic_u8string();
    desc.root_layer = ovrig_str_t{rootFile.data(), rootFile.size()};
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the scratch stage opens");
        return;
    }
    struct Layer {
        std::string path, name;
        bool dirty, root, writable;
    };
    auto layers = [&] {
        uint32_t count = 0;
        ovrig_scene_file_layers(scene, nullptr, 0, &count);
        std::vector<ovrig_file_layer_t> raw(count);
        ovrig_scene_file_layers(scene, raw.data(), count, &count);
        std::vector<Layer> out;
        for (const ovrig_file_layer_t &layer : raw) {
            out.push_back({std::string(layer.path.data, layer.path.size),
                           std::string(layer.name.data, layer.name.size),
                           layer.dirty, layer.root, layer.writable});
        }
        return out;
    };
    auto dirty = [&] {
        std::string names;
        for (const Layer &layer : layers()) {
            if (layer.dirty) {
                names += layer.name + " ";
            }
        }
        return names;
    };
    auto value = [&](const char *attribute) {
        double v = 0.0;
        uint32_t n = 0;
        if (ovrig_scene_attribute_value(scene, Id(scene, attribute), &v, 1,
                                        &n) != OVRIG_OK ||
            n != 1) {
            return -1.0;
        }
        return v;
    };
    auto set = [&](const char *attribute, double v) {
        ovrig_edit_t *edit = nullptr;
        if (ovrig_scene_begin_edit(scene, Str("Set"), &edit) != OVRIG_OK) {
            return OVRIG_ERROR;
        }
        ovrig_edit_set_doubles(edit, Id(scene, attribute), std::nan(""), &v, 1);
        return ovrig_edit_commit(edit);
    };
    auto save = [&](const std::string &path) {
        const ovrig_str_t view{path.data(), path.size()};
        return ovrig_scene_save_layers(scene, &view, 1);
    };
    auto text = [](const fs::path &file) { return file.generic_u8string(); };
    auto view = [](const std::string &s) {
        return ovrig_str_t{s.data(), s.size()};
    };

    const std::vector<Layer> opened = layers();
    Check(
        opened.size() == 3 && opened[0].root && opened[0].name == "root.usda" &&
            opened[1].name == "anim.usda" && !opened[1].root &&
            opened[2].name == "asset.usda",
        "the stage's files: the root, its sublayer, then the referenced file");
    Check(dirty().empty() && opened[0].writable && opened[1].writable,
          "a stage just opened has nothing to save");
    ovrig_root_assets_t assets{};
    Check(ovrig_scene_root_assets(scene, &assets) == OVRIG_OK &&
              assets.relative == 3 && assets.unresolved == 0,
          "the root layer's sublayer, reference and asset value are relative "
          "and resolve");

    // An edit dirties the layer it lands in, and saving writes that file.
    Check(set("/Shot.weight", 5.0) == OVRIG_OK && dirty() == "root.usda ",
          "an edit leaves the edit target unsaved");
    Check(save(opened[0].path) == OVRIG_OK && dirty().empty() &&
              holds(scratch / "root.usda", "weight = 5"),
          "saving writes the layer and clears the flag");
    // Saving is not an undo step: the edit before it still undoes, and
    // the layer is unsaved again.
    Check(ovrig_scene_undo(scene) == OVRIG_OK && value("/Shot.weight") == 2.0 &&
              dirty() == "root.usda ",
          "undo after a save restores the value and the layer is unsaved");
    Check(save(opened[0].path) == OVRIG_OK &&
              holds(scratch / "root.usda", "weight = 2"),
          "the undone value saves");
    Check(ovrig_scene_set_edit_target(scene, 1) == OVRIG_OK &&
              set("/Shot.gain", 7.0) == OVRIG_OK && dirty() == "anim.usda ",
          "an edit to a sublayer leaves that sublayer unsaved");
    Check(save(text(scratch / "nowhere.usda")) == OVRIG_ERROR &&
              dirty() == "anim.usda ",
          "a file that is no layer of the stage is refused");
    Check(save(opened[1].path) == OVRIG_OK && dirty().empty() &&
              holds(scratch / "sub" / "anim.usda", "gain = 7"),
          "the sublayer saves to its own file");
    ovrig_scene_set_edit_target(scene, 0);

    // A copy for another directory names the same files from there; one
    // for a place no path reaches is refused while paths are relative.
    const std::string copy = text(scratch / "elsewhere" / "copy.usda");
    Check(
        ovrig_scene_export_root(scene, view(copy), view(copy)) == OVRIG_OK &&
            holds(scratch / "elsewhere" / "copy.usda", "@../sub/anim.usda@") &&
            holds(scratch / "elsewhere" / "copy.usda", "@../asset.usda@") &&
            layers()[0].name == "root.usda" && dirty().empty(),
        "an exported copy re-anchors its asset paths and leaves the stage");
    const std::string upload = text(scratch / "upload.usda");
    Check(ovrig_scene_export_root(scene, view(upload), view("")) ==
                  OVRIG_ERROR &&
              !fs::exists(scratch / "upload.usda"),
          "a copy for a remote place is refused while paths are relative");
    const std::string package = text(scratch / "out.usdz");
    Check(ovrig_scene_export_root(scene, view(package), view(package)) ==
              OVRIG_ERROR,
          "a usdz package is not written");

    // Save as beside the root layer: the same layer carries on under the
    // new name, with an unsaved edit written there and not to the old file.
    Check(set("/Shot.weight", 9.0) == OVRIG_OK, "an edit before save as");
    const std::string beside = text(scratch / "beside.usda");
    Check(ovrig_scene_adopt_root(scene, view(beside)) == OVRIG_OK,
          "save as beside the root layer");
    {
        const std::vector<Layer> now = layers();
        Check(now.size() == 3 && now[0].root && now[0].name == "beside.usda" &&
                  dirty().empty(),
              "the stage carries on on the new file, saved");
        Check(holds(scratch / "beside.usda", "weight = 9") &&
                  holds(scratch / "beside.usda", "@./sub/anim.usda@") &&
                  holds(scratch / "root.usda", "weight = 2"),
              "the new file has the edit and the old file is as last saved");
        Check(value("/Shot/Hand.size") == 1.0 && value("/Shot.gain") == 7.0,
              "the reference and the sublayer still compose");
        Check(ovrig_scene_undo(scene) == OVRIG_OK &&
                  value("/Shot.weight") == 2.0 && dirty() == "beside.usda ",
              "an edit made before save as still undoes");
    }

    // Save as into another directory writes the relative paths again.
    const std::string moved = text(scratch / "elsewhere" / "moved.usda");
    Check(ovrig_scene_adopt_root(scene, view(moved)) == OVRIG_OK,
          "save as into another directory");
    {
        const std::vector<Layer> now = layers();
        const fs::path file = scratch / "elsewhere" / "moved.usda";
        Check(now.size() == 3 && now[0].name == "moved.usda" &&
                  now[1].name == "anim.usda" && dirty().empty(),
              "the stage keeps its sublayer and reference from there");
        Check(holds(file, "@../sub/anim.usda@") &&
                  holds(file, "references = @../asset.usda@") &&
                  holds(file, "asset tex = @../asset.usda@"),
              "the relative paths are written from the new directory");
        Check(value("/Shot/Hand.size") == 1.0 && value("/Shot.gain") == 7.0,
              "and still compose");
        ovrig_root_assets_t after{};
        Check(ovrig_scene_root_assets(scene, &after) == OVRIG_OK &&
                  after.relative == 3 && after.unresolved == 0,
              "nothing is left unresolved");
    }

    // Refusals leave the stage on its file.
    const std::string crate = text(scratch / "elsewhere" / "other.usdc");
    Check(ovrig_scene_adopt_root(scene, view(crate)) == OVRIG_ERROR &&
              layers()[0].name == "moved.usda",
          "save as keeps the file type");
    Check(ovrig_scene_adopt_root(scene, view(layers()[1].path)) ==
                  OVRIG_ERROR &&
              layers()[0].name == "moved.usda" &&
              holds(scratch / "sub" / "anim.usda", "gain = 7"),
          "save as over a file open as another layer is refused");
    ovrig_scene_close(scene);
}

} // namespace

// tests/fixtures/anim_layers.usda: Fix (top, combine, influence keyed 0
// at frame 1 to 1 at frame 10, active by customData, three movers) over
// Base (replace, influence 0.5, one mover).
void
CheckAnimLayers(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the animation layers fixture opens");
        return;
    }
    const ovrig_path_id_t rig = Id(scene, "/LayerAsset/Rig");
    const ovrig_path_id_t stack = Id(scene, "/LayerAsset/Rig/AnimLayers");
    const ovrig_path_id_t fix = Id(scene, "/LayerAsset/Rig/AnimLayers/Fix");
    const ovrig_path_id_t base = Id(scene, "/LayerAsset/Rig/AnimLayers/Base");
    const ovrig_path_id_t mute =
        Id(scene, "/LayerAsset/Rig/AnimLayers/Fix.rigExec:mute");

    Check(ovrig_scene_set_time(scene, 10.0) == OVRIG_OK, "time moves to 10");
    ovrig_anim_layer_t layers[4];
    uint32_t n = 0;
    Check(ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK && n == 2,
          "both layers are listed");
    if (n == 2) {
        const ovrig_anim_layer_t &top = layers[0], &bottom = layers[1];
        Check(top.layer == fix && bottom.layer == base,
              "the top layer comes first");
        Check(top.stack == stack && top.rig == rig && bottom.rig == rig,
              "a layer names its stack and rig");
        Check(top.blend == OVRIG_ANIM_BLEND_COMBINE &&
                  bottom.blend == OVRIG_ANIM_BLEND_REPLACE,
              "the blends are read");
        Check(std::fabs(top.influence - 1.0) < 1e-6 &&
                  std::fabs(bottom.influence - 0.5) < 1e-6,
              "influence is read at the scene time");
        Check((top.flags & OVRIG_ANIM_LAYER_KEYED) &&
                  !(bottom.flags & OVRIG_ANIM_LAYER_KEYED),
              "a keyed influence is flagged");
        Check((top.flags & OVRIG_ANIM_LAYER_ACTIVE) &&
                  !(bottom.flags & OVRIG_ANIM_LAYER_ACTIVE),
              "the stack's customData names the active layer");
        Check(top.movers == 3 && bottom.movers == 1, "movers are counted");
        Check(std::fabs(top.color[0] - 0.91f) < 1e-6f && !top.mute &&
                  !top.solo && !top.lock,
              "colour and switches are read");
    }
    Check(ovrig_scene_set_time(scene, 1.0) == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              n == 2 && std::fabs(layers[0].influence) < 1e-6,
          "a keyed influence follows the time");

    ovrig_path_id_t movers[4];
    Check(ovrig_scene_anim_layer_movers(scene, fix, movers, 4, &n) ==
                  OVRIG_OK &&
              n == 3 &&
              movers[0] ==
                  Id(scene, "/LayerAsset/Rig/AnimLayers/Fix/Controls_Ctrl__tx"),
          "a layer's movers come in child order");
    Check(ovrig_scene_anim_layer_movers(scene, stack, movers, 4, &n) ==
              OVRIG_NOT_FOUND,
          "the stack is not a layer");

    ovrig_edit_t *edit = nullptr;
    const double on = 1.0;
    Check(ovrig_scene_begin_edit(scene, Str("Mute Fix"), &edit) == OVRIG_OK &&
              ovrig_edit_set_doubles(edit, mute, std::nan(""), &on, 1) ==
                  OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_OK,
          "muting a layer is an edit");
    Check(ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK && n == 2 &&
              layers[0].mute == 1,
          "the mute is seen at once");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              n == 2 && layers[0].mute == 0,
          "undo unmutes");

    // At frame 10 Fix is at full influence: tx is lerp(9, 4, 0.5) + 2.
    const ovrig_path_id_t tx =
        Id(scene, "/LayerAsset/Rig/Controls/Ctrl.avars:tx");
    const ovrig_path_id_t ty =
        Id(scene, "/LayerAsset/Rig/Controls/Ctrl.avars:ty");
    const auto number = [scene](ovrig_path_id_t attribute) {
        double value = std::nan("");
        uint32_t count = 0;
        ovrig_scene_attribute_value(scene, attribute, &value, 1, &count);
        return value;
    };
    const auto near = [](double a, double b) { return std::abs(a - b) < 1e-5; };
    const auto key = [scene](ovrig_path_id_t attribute, double value) {
        ovrig_edit_t *e = nullptr;
        ovrig_scene_begin_edit(scene, Str("Key"), &e);
        ovrig_edit_set_doubles(e, attribute, 10.0, &value, 1);
        return ovrig_edit_commit(e);
    };
    const auto stackEdit = [scene](ovrig_path_id_t target,
                                   ovrig_anim_layer_op_t op, const char *text) {
        ovrig_edit_t *e = nullptr;
        ovrig_scene_begin_edit(scene, Str("Layers"), &e);
        const ovrig_status_t queued =
            ovrig_edit_anim_layer(e, target, op, Str(text));
        if (queued != OVRIG_OK) {
            ovrig_edit_cancel(e);
            return queued;
        }
        return ovrig_edit_commit(e);
    };
    ovrig_scene_set_time(scene, 10.0);
    Check(near(number(tx), 8.5), "a layered avar reads as the stack's mix");

    // A key goes to the active layer, Fix, solved over Base's 6.5.
    Check(key(tx, 10.0) == OVRIG_OK && near(number(tx), 10.0),
          "a key on a layered avar shows the value set");
    Check(near(number(Id(scene, "/LayerAsset/Rig/AnimLayers/Fix/"
                                "Controls_Ctrl__tx.inputs:value")),
               3.5),
          "the active layer's mover takes what the layers below do not give");
    Check(ovrig_scene_undo(scene) == OVRIG_OK && near(number(tx), 8.5),
          "undo takes the layer key back");

    // A mover that was turned off is turned on by a key on it.
    {
        const ovrig_path_id_t enabled =
            Id(scene, "/LayerAsset/Rig/AnimLayers/Fix/"
                      "Controls_Ctrl__tx.inputs:enabled");
        const double off = 0.0;
        ovrig_edit_t *e = nullptr;
        Check(ovrig_scene_begin_edit(scene, Str("Off"), &e) == OVRIG_OK &&
                  ovrig_edit_set_doubles(e, enabled, std::nan(""), &off, 1) ==
                      OVRIG_OK &&
                  ovrig_edit_commit(e) == OVRIG_OK && near(number(tx), 6.5),
              "a mover turned off gives the avar nothing");
        Check(key(tx, 10.0) == OVRIG_OK && near(number(tx), 10.0) &&
                  near(number(enabled), 1.0),
              "a key on a mover that is off turns it on");
        Check(ovrig_scene_undo(scene) == OVRIG_OK && near(number(tx), 6.5) &&
                  near(number(enabled), 0.0),
              "undo takes the key back and turns the mover off again");
        Check(ovrig_scene_redo(scene) == OVRIG_OK && near(number(tx), 10.0),
              "redo keys it and turns it on");
        Check(ovrig_scene_undo(scene) == OVRIG_OK &&
                  ovrig_scene_undo(scene) == OVRIG_OK && near(number(tx), 8.5),
              "and the mover is back as it was");
    }

    // A new layer goes above the active one, combines and is active.
    Check(stackEdit(rig, OVRIG_ANIM_LAYER_ADD, "Polish") == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              n == 3 &&
              layers[0].layer ==
                  Id(scene, "/LayerAsset/Rig/AnimLayers/Polish") &&
              (layers[0].flags & OVRIG_ANIM_LAYER_ACTIVE) &&
              layers[0].blend == OVRIG_ANIM_BLEND_COMBINE &&
              layers[0].movers == 0 && layers[1].layer == fix,
          "a layer is added above the active one and made active");
    Check(key(ty, 5.0) == OVRIG_OK && near(number(ty), 5.0) &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              layers[0].movers == 1 &&
              near(number(Id(scene, "/LayerAsset/Rig/AnimLayers/Polish/"
                                    "Controls_Ctrl__ty.inputs:value")),
                   5.0),
          "a layer's first key on an avar makes its mover");
    Check(ovrig_scene_undo(scene) == OVRIG_OK && near(number(ty), 0.0) &&
              ovrig_scene_undo(scene) == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              n == 2 && (layers[0].flags & OVRIG_ANIM_LAYER_ACTIVE),
          "undo takes the mover, then the layer");

    // Fix under Base: Base now halves the way from 9 + 2 to its 4.
    Check(stackEdit(fix, OVRIG_ANIM_LAYER_LOWER, "") == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              n == 2 && layers[0].layer == base && near(number(tx), 7.5),
          "lowering a layer changes the mix");
    Check(stackEdit(fix, OVRIG_ANIM_LAYER_LOWER, "") == OVRIG_INVALID_ARGUMENT,
          "the bottom layer does not go lower");
    Check(stackEdit(fix, OVRIG_ANIM_LAYER_RAISE, "") == OVRIG_OK &&
              near(number(tx), 8.5),
          "raising it puts the mix back");

    // A replace layer above at full influence hides the layers below.
    Check(stackEdit(base, OVRIG_ANIM_LAYER_ACTIVATE, "") == OVRIG_OK &&
              stackEdit(fix, OVRIG_ANIM_LAYER_BLEND, "replace") == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              layers[0].blend == OVRIG_ANIM_BLEND_REPLACE &&
              (layers[1].flags & OVRIG_ANIM_LAYER_ACTIVE) &&
              near(number(tx), 2.0),
          "a blend change re-authors the movers");
    Check(key(tx, 10.0) == OVRIG_INVALID_ARGUMENT && near(number(tx), 2.0),
          "a key under a full replace layer is refused");
    Check(stackEdit(fix, OVRIG_ANIM_LAYER_BLEND, "mix") ==
              OVRIG_INVALID_ARGUMENT,
          "a blend is replace or combine");

    Check(stackEdit(fix, OVRIG_ANIM_LAYER_REMOVE, "") == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              n == 1 && layers[0].layer == base && near(number(tx), 6.5),
          "a layer is removed");
    Check(stackEdit(base, OVRIG_ANIM_LAYER_REMOVE, "") ==
              OVRIG_INVALID_ARGUMENT,
          "the stack keeps its last layer");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              n == 2 && near(number(tx), 2.0),
          "undo puts the layer back, movers and all");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              ovrig_scene_undo(scene) == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              n == 2 && layers[0].blend == OVRIG_ANIM_BLEND_COMBINE &&
              (layers[0].flags & OVRIG_ANIM_LAYER_ACTIVE) &&
              near(number(tx), 8.5),
          "two more undos put the blend and the active layer back");

    // A name is the displayName; the path stays.
    const auto shown = [scene](ovrig_path_id_t prim) {
        ovrig_str_t text{};
        ovrig_scene_display_name(scene, prim, &text);
        return std::string(text.data, text.size);
    };
    Check(shown(fix) == "Fix" &&
              stackEdit(fix, OVRIG_ANIM_LAYER_RENAME, "Hand fix") == OVRIG_OK &&
              shown(fix) == "Hand fix" &&
              stackEdit(fix, OVRIG_ANIM_LAYER_RENAME, "  ") ==
                  OVRIG_INVALID_ARGUMENT,
          "a layer is renamed by its displayName");
    Check(stackEdit(fix, OVRIG_ANIM_LAYER_COLOR, "#ff8000") == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              near(layers[0].color[0], 1.0) &&
              std::abs(layers[0].color[1] - 128.0 / 255.0) < 1e-4 &&
              stackEdit(fix, OVRIG_ANIM_LAYER_COLOR, "orange") ==
                  OVRIG_INVALID_ARGUMENT,
          "a layer takes a #rrggbb colour");

    // A copy goes above its source with the same keys, so Fix counts
    // twice: 6.5 + 2 + 2.
    Check(stackEdit(fix, OVRIG_ANIM_LAYER_DUPLICATE, "") == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              n == 3 && shown(layers[0].layer) == "Hand fix copy" &&
              (layers[0].flags & OVRIG_ANIM_LAYER_ACTIVE) &&
              layers[0].movers == layers[1].movers && layers[1].layer == fix &&
              (layers[0].flags & OVRIG_ANIM_LAYER_KEYED) &&
              near(number(tx), 10.5),
          "a layer is duplicated above itself, keys and all");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              n == 2 && near(number(tx), 8.5),
          "undo takes the copy");

    // Merged down, Base holds what Fix and it showed, at every frame.
    Check(stackEdit(base, OVRIG_ANIM_LAYER_MERGE_DOWN, "") ==
              OVRIG_INVALID_ARGUMENT,
          "the bottom layer has nothing to merge into");
    Check(stackEdit(fix, OVRIG_ANIM_LAYER_MERGE_DOWN, "") == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              n == 1 && layers[0].layer == base &&
              layers[0].blend == OVRIG_ANIM_BLEND_REPLACE &&
              near(layers[0].influence, 1.0) && near(number(tx), 8.5),
          "merging down keeps the pose on one replace layer");
    ovrig_scene_set_time(scene, 5.5);
    // Base 4.5 halved toward 4, plus Fix's 2 at half influence.
    Check(std::abs(number(tx) - 5.25) < 1e-4,
          "the merged layer follows the mix between keys");
    ovrig_scene_set_time(scene, 10.0);
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
              n == 2 && layers[1].blend == OVRIG_ANIM_BLEND_REPLACE &&
              near(layers[1].influence, 0.5) && near(number(tx), 8.5),
          "undo unmerges");

    // A control's key times take in the keys its layers hold.
    const ovrig_path_id_t ctrl = Id(scene, "/LayerAsset/Rig/Controls/Ctrl");
    double times[8];
    ovrig_edit_t *e = nullptr;
    const double four = 4.0;
    const ovrig_path_id_t fixTy = Id(
        scene, "/LayerAsset/Rig/AnimLayers/Fix/Controls_Ctrl__ty.inputs:value");
    ovrig_scene_begin_edit(scene, Str("Key"), &e);
    ovrig_edit_set_doubles(e, fixTy, 7.0, &four, 1);
    Check(ovrig_edit_commit(e) == OVRIG_OK &&
              ovrig_scene_key_times(scene, &ctrl, 1, times, 8, &n) ==
                  OVRIG_OK &&
              n == 3 && times[0] == 1.0 && times[1] == 7.0 && times[2] == 10.0,
          "a control's key times include its layers' keys");

    // In a live session the layers' prims and curves are the session's.
    {
        ovrig_live_join_t join{};
        join.stand_in = true;
        Check(ovrig_scene_join_live(scene, &join) == OVRIG_OK,
              "the layered rig joins a stand-in session");
        ovrig_scene_set_time(scene, 10.0);
        const double before = number(tx);
        Check(key(tx, 12.0) == OVRIG_OK && near(number(tx), 12.0),
              "a key on a layered avar while joined goes to the active "
              "layer's mover");
        Check(stackEdit(rig, OVRIG_ANIM_LAYER_ADD, "Polish") == OVRIG_OK &&
                  ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
                  n == 3,
              "a layer added while joined is made in the session's layer");
        Check(ovrig_scene_leave_live(scene) == OVRIG_OK &&
                  ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
                  n == 2 && near(number(tx), before),
              "leaving takes the session's layer edits off the stage");
        join.stand_in_without_curves = true;
        Check(ovrig_scene_join_live(scene, &join) == OVRIG_OK &&
                  key(tx, 12.0) == OVRIG_ERROR &&
                  stackEdit(rig, OVRIG_ANIM_LAYER_ADD, "Polish") ==
                      OVRIG_ERROR &&
                  Of(ovrig_scene_last_error()).find("animation curves") !=
                      std::string::npos &&
                  near(number(tx), before) &&
                  ovrig_scene_anim_layers(scene, layers, 4, &n) == OVRIG_OK &&
                  n == 2,
              "a session that cannot carry curves refuses layer keys and "
              "layer edits");
        ovrig_scene_leave_live(scene);
    }
    ovrig_scene_close(scene);
}

// docs/examples/pose_interpolator.usda: an elbow that holds on -40 and
// then -80 degrees, an interpolator with neutral, half and bent poses, and
// the bent pose driving a corrective's blend channel.
void
CheckPoseInterpolators(const char *layer)
{
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.root_layer = Str(layer);
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the elbow opens for its pose interpolator");
        return;
    }
    const ovrig_path_id_t swing =
        Id(scene, "/PsdAsset/Rig/PoseInterpolators/ElbowSwing");
    ovrig_pose_interpolator_t interpolators[4];
    uint32_t n = 0;
    Check(ovrig_scene_pose_interpolators(scene, interpolators, 4, &n) ==
                  OVRIG_OK &&
              n == 1 && interpolators[0].interpolator == swing,
          "the interpolator is listed");
    if (n != 1) {
        ovrig_scene_close(scene);
        return;
    }
    Check(Text(scene, interpolators[0].rig) == "/PsdAsset/Rig" &&
              Text(scene, interpolators[0].driver) ==
                  "/PsdAsset/Rig/Joints/Upper/Fore" &&
              interpolators[0].poses == 3 &&
              (interpolators[0].flags & OVRIG_POSE_ENABLED),
          "it names its rig and driver and counts its poses");

    ovrig_pose_t poses[4];
    Check(ovrig_scene_interpolator_poses(scene, swing, poses, 4, &n) ==
                  OVRIG_OK &&
              n == 3,
          "its poses are listed");
    if (n != 3) {
        ovrig_scene_close(scene);
        return;
    }
    const ovrig_pose_t &neutral = poses[0], &bent = poses[1], &half = poses[2];
    Check(Text(scene, neutral.pose) ==
                  "/PsdAsset/Rig/PoseInterpolators/ElbowSwing/neutral" &&
              (neutral.flags & OVRIG_POSE_NEUTRAL) &&
              Text(scene, bent.pose).find("/bent") != std::string::npos &&
              Text(scene, half.pose).find("/half") != std::string::npos,
          "the neutral comes first and the rest by name");
    Check(Text(scene, bent.weight) ==
                  "/PsdAsset/Rig/PoseInterpolators/ElbowSwing/"
                  "bent.outputs:weight" &&
              bent.pose_type == OVRIG_POSE_SWING &&
              (bent.flags & OVRIG_POSE_ENABLED) &&
              !(bent.flags & OVRIG_POSE_NEUTRAL),
          "a pose names its weight, type and switches");
    Check(Text(scene, bent.target) == "/PsdAsset/Rig/BlendInputs/ElbowBulge" &&
              half.target == OVRIG_INVALID_PATH_ID &&
              neutral.target == OVRIG_INVALID_PATH_ID,
          "the bent pose drives the corrective's channel");
    Check(ovrig_scene_interpolator_poses(scene, bent.pose, poses, 4, &n) ==
              OVRIG_NOT_FOUND,
          "a pose is not an interpolator");

    // Readers: the elbow's twist axis is X, its rest has no rotation, and
    // the bent pose turns it -80 degrees about Z in the upper arm's frame.
    ovrig_pose_reader_t readers[4] = {};
    Check(ovrig_scene_pose_readers(scene, swing, readers, 4, &n) == OVRIG_OK &&
              n == 3 && readers[0].pose == neutral.pose &&
              readers[1].pose == bent.pose && readers[2].pose == half.pose,
          "a reader per pose, in the poses' order");
    const double c80 = 0.17364817766693033, s80 = 0.98480775301220802;
    Check(Text(scene, readers[1].frame) == "/PsdAsset/Rig/Joints/Upper" &&
              std::fabs(readers[0].axis[0] - 1.0) < 1e-4 &&
              std::fabs(readers[0].side[1] - 1.0) < 1e-4 &&
              std::fabs(readers[1].local_axis[0] - 1.0) < 1e-6 &&
              std::fabs(readers[1].axis[0] - c80) < 1e-4 &&
              std::fabs(readers[1].axis[1] + s80) < 1e-4 &&
              std::fabs(readers[1].axis[2]) < 1e-4 &&
              std::fabs(readers[1].radius - 0.7f) < 1e-6 &&
              std::fabs(readers[1].falloff - 0.3f) < 1e-6 &&
              readers[1].pose_type == OVRIG_POSE_SWING &&
              (readers[0].flags & OVRIG_POSE_NEUTRAL),
          "the bent reader points where the elbow bends");
    Check(ovrig_scene_pose_readers(scene, bent.pose, readers, 4, &n) ==
              OVRIG_NOT_FOUND,
          "a pose has no readers of its own");

    auto weight = [&](const ovrig_pose_t &pose) {
        const std::vector<double> values = Published(scene, pose.weight);
        return values.size() == 1 ? values[0] : std::nan("");
    };
    Check(ovrig_scene_set_time(scene, 1001.0) == OVRIG_OK &&
              std::fabs(weight(neutral) - 1.0) < 1e-3 &&
              std::fabs(weight(bent)) < 1e-3,
          "at rest the neutral weighs 1 and the bent pose nothing");
    Check(ovrig_scene_set_time(scene, 1015.0) == OVRIG_OK &&
              std::fabs(weight(bent) - 1.0) < 1e-3 &&
              std::fabs(weight(neutral)) < 1e-3,
          "with the elbow on the bent pose, the bent pose weighs 1");

    const ovrig_path_id_t enabled =
        Id(scene,
           "/PsdAsset/Rig/PoseInterpolators/ElbowSwing/bent.inputs:enabled");
    ovrig_edit_t *edit = nullptr;
    const double off = 0.0;
    Check(ovrig_scene_begin_edit(scene, Str("Mute bent"), &edit) == OVRIG_OK &&
              ovrig_edit_set_doubles(edit, enabled, std::nan(""), &off, 1) ==
                  OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_OK,
          "muting a pose is an edit");
    Check(ovrig_scene_interpolator_poses(scene, swing, poses, 4, &n) ==
                  OVRIG_OK &&
              n == 3 && !(poses[1].flags & OVRIG_POSE_ENABLED),
          "the mute is seen at once");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              ovrig_scene_interpolator_poses(scene, swing, poses, 4, &n) ==
                  OVRIG_OK &&
              n == 3 && (poses[1].flags & OVRIG_POSE_ENABLED),
          "undo unmutes");
    ovrig_scene_close(scene);
}

// A layer as text and the opinion stacks, on a scratch stage: a root layer
// over two sublayers, with a prim that references an asset. The text round
// trips, an edit touches only the spec it changes and is one undo step, a
// parse error says where and changes nothing, a spec is found in the text,
// and each key's opinions are listed strongest first with why the weaker
// ones lose.
void
CheckLayerText(const char *scratchArg, const char *bipedStack)
{
    namespace fs = std::filesystem;
    const fs::path scratch = fs::u8path(std::string(scratchArg) + "Text");
    std::error_code ignored;
    fs::remove_all(scratch, ignored);
    fs::create_directories(scratch);
    auto write = [](const fs::path &file, const char *text) {
        std::ofstream(file, std::ios::binary) << text;
    };
    write(scratch / "asset.usda",
          "#usda 1.0\n(\n    defaultPrim = \"A\"\n)\n\n"
          "def Xform \"A\"\n{\n    double reach = 2\n    double size = 1\n}\n");
    write(scratch / "anim.usda",
          "#usda 1.0\n\nover \"Shot\"\n{\n    double blocked = None\n"
          "    double gain.timeSamples = {\n        1: 1,\n        2: 4,\n"
          "    }\n    double weight = 7\n\n    over \"Hand\"\n    {\n"
          "        double size = 9\n    }\n}\n");
    write(scratch / "rig.usda",
          "#usda 1.0\n\nover \"Shot\"\n{\n    double blocked = 4\n"
          "    double gain = 1\n    double weight = 3\n\n"
          "    over \"Hand\"\n    {\n        double size = 6\n    }\n}\n");
    write(scratch / "root.usda",
          "#usda 1.0\n(\n    defaultPrim = \"Shot\"\n    subLayers = [\n"
          "        @./anim.usda@,\n        @./rig.usda@\n    ]\n)\n\n"
          "def Xform \"Shot\"\n{\n    token purpose = None\n"
          "    token visibility = \"invisible\"\n    double weight = 2\n\n"
          "    def Xform \"Hand\" (\n"
          "        prepend references = @./asset.usda@\n    )\n    {\n"
          "        double size = 5\n    }\n\n"
          "    def Xform \"Other\"\n    {\n        double x = 1\n    }\n\n"
          "    def Xform \"Last\"\n    {\n    }\n}\n");

    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.load_payloads = true;
    const std::string rootFile = (scratch / "root.usda").generic_u8string();
    desc.root_layer = ovrig_str_t{rootFile.data(), rootFile.size()};
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the text stage opens");
        return;
    }
    auto of = [](ovrig_str_t s) {
        return s.data ? std::string(s.data, s.size) : std::string();
    };
    struct Layer {
        std::string identifier, name;
        ovrig_text_layer_t raw;
    };
    auto layers = [&] {
        uint32_t count = 0;
        ovrig_scene_text_layers(scene, nullptr, 0, &count);
        std::vector<ovrig_text_layer_t> raw(count);
        ovrig_scene_text_layers(scene, raw.data(), count, &count);
        std::vector<Layer> out;
        for (const ovrig_text_layer_t &layer : raw) {
            out.push_back({of(layer.identifier), of(layer.name), layer});
        }
        return out;
    };
    auto named = [&](const char *name) {
        for (const Layer &layer : layers()) {
            if (layer.name == name) {
                return layer;
            }
        }
        return Layer{};
    };
    auto text = [&](const Layer &layer) {
        ovrig_str_t out{nullptr, 0};
        uint64_t revision = 0;
        const ovrig_str_t id{layer.identifier.data(), layer.identifier.size()};
        if (ovrig_scene_layer_text(scene, id, &out, &revision) != OVRIG_OK) {
            return std::string();
        }
        return of(out);
    };
    ovrig_text_result_t result{};
    auto apply = [&](const Layer &layer, const std::string &edited) {
        const ovrig_str_t id{layer.identifier.data(), layer.identifier.size()};
        return ovrig_scene_apply_layer_text(
            scene, id, ovrig_str_t{edited.data(), edited.size()},
            Str("Edit root.usda as text"), &result);
    };
    auto value = [&](const char *attribute) {
        double v = std::numeric_limits<double>::quiet_NaN();
        uint32_t count = 0;
        ovrig_scene_attribute_value(scene, Id(scene, attribute), &v, 1, &count);
        return v;
    };
    // The 1-based line of the text that a spec is found on, or an empty
    // string.
    auto lineOf = [&](const Layer &layer, const std::string &whole,
                      const char *spec) {
        uint32_t line = 0;
        uint32_t column = 0;
        const ovrig_str_t id{layer.identifier.data(), layer.identifier.size()};
        if (ovrig_scene_locate_spec(scene, id, Str(spec), &line, &column) !=
            OVRIG_OK) {
            return std::string();
        }
        std::istringstream lines(whole);
        std::string found;
        for (uint32_t i = 0; i < line && std::getline(lines, found); ++i) {
        }
        return column <= found.size() ? found.substr(column - 1)
                                      : std::string("?");
    };
    auto swapped = [](std::string whole, const char *from, const char *to) {
        const size_t at = whole.find(from);
        if (at != std::string::npos) {
            whole.replace(at, std::strlen(from), to);
        }
        return whole;
    };

    const std::vector<Layer> all = layers();
    Check(all.size() == 5 && all[0].name == "session" && all[0].raw.session &&
              all[0].raw.anonymous && all[0].raw.writable &&
              all[1].name == "root.usda" && all[1].raw.edit_target &&
              all[1].raw.layer == 0 && all[2].name == "anim.usda" &&
              all[3].name == "rig.usda" && all[3].raw.local &&
              all[4].name == "asset.usda" && !all[4].raw.local &&
              all[4].raw.layer == UINT32_MAX && all[4].raw.writable,
          "the layers a text editor lists are the stack, then the rest");

    const Layer root = named("root.usda");
    const std::string original = text(root);
    Check(original.find("def Xform \"Other\"") != std::string::npos &&
              original.find("@./anim.usda@") != std::string::npos,
          "a layer's text is its usda");
    Check(lineOf(root, original, "/Shot").rfind("def Xform \"Shot\"", 0) == 0 &&
              lineOf(root, original, "/Shot/Hand")
                      .rfind("def Xform \"Hand\"", 0) == 0 &&
              lineOf(root, original, "/Shot/Hand.size")
                      .rfind("double size = 5", 0) == 0 &&
              lineOf(root, original, "/Shot.visibility")
                      .rfind("token visibility", 0) == 0 &&
              lineOf(root, original, "/Shot/Last").rfind("def Xform", 0) == 0,
          "a spec is found at the statement that starts it");
    Check(lineOf(root, original, "/Shot/Nope").empty() &&
              lineOf(named("anim.usda"), original, "/Shot").empty(),
          "a spec the text lacks, or another layer's, is not found");

    Check(apply(root, original) == OVRIG_OK && result.changed == 0 &&
              ovrig_scene_undo(scene) == OVRIG_NOT_FOUND,
          "the same text changes nothing and is no undo step");

    // A value: one spec, one value change, one undo step.
    std::vector<ovrig_change_t> changes(256);
    uint32_t drained = 0;
    ovrig_scene_poll_changes(scene, changes.data(), 256, &drained);
    const uint64_t before = named("root.usda").raw.revision;
    const std::string valued =
        swapped(original, "double x = 1", "double x = 42");
    Check(apply(root, valued) == OVRIG_OK && result.changed == 1 &&
              value("/Shot/Other.x") == 42.0,
          "an edited value is applied to its spec");
    ovrig_scene_poll_changes(scene, changes.data(), 256, &drained);
    bool onlyValue = drained > 0;
    for (uint32_t i = 0; i < drained; ++i) {
        const std::string path = Text(scene, changes[i].path);
        onlyValue = onlyValue && (changes[i].kind == OVRIG_CHANGE_LAYERS ||
                                  (changes[i].kind == OVRIG_CHANGE_VALUE &&
                                   path == "/Shot/Other.x"));
    }
    Check(onlyValue, "and the stage hears of that one attribute only");
    Check(named("root.usda").raw.revision > before &&
              named("root.usda").raw.dirty && !named("anim.usda").raw.dirty,
          "the layer's revision goes up and it has unsaved edits");
    Check(text(root) == valued, "the layer's text is the edited text");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              value("/Shot/Other.x") == 1.0 &&
              ovrig_scene_undo(scene) == OVRIG_NOT_FOUND &&
              ovrig_scene_redo(scene) == OVRIG_OK &&
              value("/Shot/Other.x") == 42.0 &&
              ovrig_scene_undo(scene) == OVRIG_OK && text(root) == original,
          "the edit is one undo step");

    // A parse error: where, and nothing changed.
    const std::string broken =
        swapped(original, "double x = 1", "double x = = 1");
    uint32_t expected = 1;
    for (size_t i = 0; i < broken.find("double x = = 1"); ++i) {
        expected += broken[i] == '\n';
    }
    const ovrig_status_t refused = apply(root, broken);
    std::printf("testOvrigScene: parse error at %u:%u: %s\n", result.line,
                result.column, of(result.message).c_str());
    Check(refused == OVRIG_INVALID_ARGUMENT && result.line == expected &&
              result.column > 0 && result.message.size > 0 &&
              result.changed == 0,
          "text that does not parse is refused with the line and column");
    Check(text(root) == original && ovrig_scene_undo(scene) == OVRIG_NOT_FOUND,
          "and the layer is as it was");

    // Structure: a prim added first, one removed, a property added and
    // layer metadata, as one step that undo takes back whole.
    std::string shaped = swapped(original, "    def Xform \"Hand\" (",
                                 "    def Scope \"First\"\n    {\n"
                                 "        int n = 3\n    }\n\n"
                                 "    def Xform \"Hand\" (");
    shaped = swapped(shaped, "    def Xform \"Last\"\n    {\n    }\n", "");
    shaped =
        swapped(shaped, "double x = 1", "double x = 1\n        double y = 8");
    shaped = swapped(shaped, "defaultPrim = \"Shot\"",
                     "defaultPrim = \"Shot\"\n    doc = \"edited\"");
    Check(apply(root, shaped) == OVRIG_OK && result.changed >= 4 &&
              value("/Shot/First.n") == 3.0 && value("/Shot/Other.y") == 8.0 &&
              Id(scene, "/Shot/Last") != OVRIG_INVALID_PATH_ID,
          "prims and properties are added and removed");
    const std::string reshaped = text(root);
    Check(reshaped.find("\"First\"") < reshaped.find("\"Hand\"") &&
              reshaped.find("\"Last\"") == std::string::npos &&
              reshaped.find("doc = \"edited\"") != std::string::npos,
          "in the order the text has them");
    Check(apply(root, reshaped) == OVRIG_OK && result.changed == 0,
          "and the layer then holds exactly the text");
    Check(ovrig_scene_undo(scene) == OVRIG_OK && text(root) == original &&
              ovrig_scene_undo(scene) == OVRIG_NOT_FOUND,
          "one undo puts every spec and the order back");
    Check(ovrig_scene_redo(scene) == OVRIG_OK && text(root) == reshaped &&
              ovrig_scene_undo(scene) == OVRIG_OK,
          "and redo makes the edit again");

    // A referenced layer is edited the same way, by its identifier.
    const Layer asset = named("asset.usda");
    const std::string assetText = text(asset);
    Check(apply(asset, swapped(assetText, "double reach = 2",
                               "double reach = 12")) == OVRIG_OK &&
              result.changed == 1 && value("/Shot/Hand.reach") == 12.0 &&
              ovrig_scene_undo(scene) == OVRIG_OK &&
              value("/Shot/Hand.reach") == 2.0,
          "a referenced layer takes an edit too");
    Layer nowhere;
    nowhere.identifier = "no/such/layer.usda";
    Check(apply(nowhere, original) == OVRIG_NOT_FOUND,
          "a layer the stage does not use is not edited");

    // The opinion stacks.
    struct Stack {
        std::string key, layer, spec, at, in, value, reason;
        ovrig_stack_opinion_t raw;
    };
    auto stacks = [&](const char *prim, const char *key,
                      ovrig_opinion_kind_t kind) {
        uint32_t count = 0;
        ovrig_scene_opinion_stacks(scene, Id(scene, prim), nullptr, 0, &count);
        std::vector<ovrig_stack_opinion_t> raw(count);
        ovrig_scene_opinion_stacks(scene, Id(scene, prim), raw.data(), count,
                                   &count);
        std::vector<Stack> out;
        for (const ovrig_stack_opinion_t &o : raw) {
            if (of(o.key) == key && o.kind == kind) {
                out.push_back({of(o.key), of(o.layer_name), of(o.spec_path),
                               of(o.introduced_at), of(o.introduced_in),
                               of(o.value), of(o.reason), o});
            }
        }
        return out;
    };
    std::vector<Stack> size =
        stacks("/Shot/Hand", "size", OVRIG_OPINION_ATTRIBUTE);
    for (const Stack &o : size) {
        std::printf("testOvrigScene: size in %s = %s: %s\n", o.layer.c_str(),
                    o.value.c_str(), o.reason.c_str());
    }
    Check(size.size() == 4 && size[0].layer == "root.usda" &&
              size[0].raw.winning && size[0].raw.root_layer &&
              size[0].raw.edit_target && size[0].raw.editable &&
              size[0].value == "5" && size[0].reason.empty() &&
              size[0].raw.arc == OVRIG_STACK_LOCAL &&
              size[0].spec == "/Shot/Hand.size",
          "the root layer's opinion is strongest and wins");
    Check(size.size() == 4 && size[1].layer == "anim.usda" &&
              !size[1].raw.winning && size[1].value == "9" &&
              size[1].reason == "Weaker sublayer than root.usda" &&
              size[2].layer == "rig.usda" && size[2].raw.layer == 2 &&
              size[2].reason == "Weaker sublayer than root.usda",
          "the sublayers lose to it, in their order");
    Check(size.size() == 4 && size[3].layer == "asset.usda" &&
              size[3].raw.arc == OVRIG_STACK_REFERENCE &&
              size[3].at == "/Shot/Hand" && size[3].in == "root.usda" &&
              size[3].spec == "/A.size" && !size[3].raw.editable &&
              size[3].raw.layer == UINT32_MAX &&
              size[3].reason == "A reference is weaker than local (root.usda)",
          "the referenced opinion is weakest, and says where it comes in");

    const std::vector<Stack> gain =
        stacks("/Shot", "gain", OVRIG_OPINION_ATTRIBUTE);
    Check(gain.size() == 2 && gain[0].layer == "anim.usda" &&
              gain[0].raw.samples == 2 && gain[0].raw.winning &&
              gain[1].reason == "Weaker sublayer than anim.usda",
          "time samples in a stronger layer win over a default");
    const std::vector<Stack> blocked =
        stacks("/Shot", "blocked", OVRIG_OPINION_ATTRIBUTE);
    Check(blocked.size() == 2 && blocked[0].raw.blocks &&
              blocked[0].raw.winning &&
              blocked[1].reason == "Blocked by the value block in anim.usda",
          "a value block stops the weaker opinions");
    const std::vector<Stack> visibility =
        stacks("/Shot", "visibility", OVRIG_OPINION_ATTRIBUTE);
    const std::vector<Stack> purpose =
        stacks("/Shot", "purpose", OVRIG_OPINION_ATTRIBUTE);
    Check(visibility.size() == 2 && visibility[0].raw.winning &&
              visibility[1].raw.arc == OVRIG_STACK_FALLBACK &&
              !visibility[1].raw.winning &&
              visibility[1].value == "\"inherited\"" && purpose.size() == 2 &&
              purpose[0].raw.blocks &&
              purpose[1].raw.arc == OVRIG_STACK_FALLBACK &&
              purpose[1].raw.winning,
          "a schema fallback is listed last and wins under a block");
    const std::vector<Stack> references =
        stacks("/Shot/Hand", "references", OVRIG_OPINION_METADATA);
    const std::vector<Stack> specifier =
        stacks("/Shot/Hand", "specifier", OVRIG_OPINION_METADATA);
    Check(references.size() == 1 && references[0].raw.additive &&
              references[0].raw.winning && specifier.size() == 4 &&
              specifier[0].value == "def" && specifier[0].raw.winning &&
              specifier[1].reason == "An over only adds to a definition" &&
              specifier[3].layer == "asset.usda" && !specifier[3].raw.winning,
          "prim metadata is listed too: list edits add, an over defines "
          "nothing");

    // Show in text: the weaker opinion's spec, in its own layer's text.
    const Layer rig = named("rig.usda");
    const std::string rigText = text(rig);
    Check(lineOf(rig, rigText, size[2].spec.c_str())
                  .rfind("double size = 6", 0) == 0,
          "an opinion's spec is found in its layer's text");

    // Clear the winner: the next one wins.
    ovrig_edit_t *edit = nullptr;
    Check(ovrig_scene_begin_edit(scene, Str("Clear size in root.usda"),
                                 &edit) == OVRIG_OK &&
              ovrig_edit_clear_opinion(
                  edit, size[0].raw.layer, Id(scene, "/Shot/Hand"),
                  OVRIG_OPINION_ATTRIBUTE, Str("size")) == OVRIG_OK &&
              ovrig_edit_commit(edit) == OVRIG_OK &&
              value("/Shot/Hand.size") == 9.0,
          "clearing the winning opinion changes the value");
    size = stacks("/Shot/Hand", "size", OVRIG_OPINION_ATTRIBUTE);
    Check(size.size() == 3 && size[0].layer == "anim.usda" &&
              size[0].raw.winning && !size[0].raw.edit_target &&
              ovrig_scene_undo(scene) == OVRIG_OK &&
              value("/Shot/Hand.size") == 5.0,
          "and the next opinion wins until undo");
    ovrig_scene_close(scene);

    // The biped: a root layer over six sublayers.
    desc.root_layer = Str(bipedStack);
    scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the biped stack opens");
        return;
    }
    const std::vector<Stack> solvers =
        stacks("/Biped/Rig/Solvers", "visibility", OVRIG_OPINION_ATTRIBUTE);
    Check(solvers.size() >= 2 && solvers[0].layer == "Biped_stack.usda" &&
              solvers[0].raw.winning && solvers[0].raw.root_layer &&
              solvers.back().raw.arc == OVRIG_STACK_FALLBACK &&
              !solvers.back().raw.winning,
          "the biped's solvers are hidden by its root layer");
    const std::vector<Stack> kinds =
        stacks("/Biped/Rig/Solvers", "specifier", OVRIG_OPINION_METADATA);
    size_t defs = 0;
    for (const Stack &o : kinds) {
        defs += o.raw.winning;
    }
    Check(kinds.size() >= 2 && defs == 1 && !kinds[0].raw.winning,
          "and one sublayer defines them");
    const std::vector<Layer> bipedLayers = layers();
    const std::string stackText = text(bipedLayers[1]);
    Check(lineOf(bipedLayers[1], stackText, "/Biped/Rig/Solvers.visibility")
                      .rfind("token visibility = \"invisible\"", 0) == 0 &&
              apply(bipedLayers[1], stackText) == OVRIG_OK &&
              result.changed == 0,
          "its text finds the spec and round trips with no change");
    ovrig_scene_close(scene);
}

namespace {

// A live session with a local layer standing in for the service's: the
// stage side of a join, with ovrig_scene_live_inject as the other
// participants.
void
CheckLive(const char *scratchArg)
{
    namespace fs = std::filesystem;
    const fs::path scratch = fs::u8path(scratchArg) / "live";
    std::error_code ignored;
    fs::remove_all(scratch, ignored);
    fs::create_directories(scratch);
    auto read = [](const fs::path &file) {
        std::ostringstream text;
        text << std::ifstream(file, std::ios::binary).rdbuf();
        return text.str();
    };
    auto holds = [&](const fs::path &file, const char *text) {
        return read(file).find(text) != std::string::npos;
    };
    std::ofstream(scratch / "anim.usda", std::ios::binary)
        << "#usda 1.0\n\nover \"Shot\"\n{\n    double gain = 3\n}\n";
    std::ofstream(scratch / "root.usda", std::ios::binary)
        << "#usda 1.0\n(\n    defaultPrim = \"Shot\"\n    subLayers = [\n"
           "        @./anim.usda@\n    ]\n)\n\ndef Xform \"Shot\"\n{\n"
           "    double weight = 2\n}\n";

    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.load_payloads = true;
    const std::string rootFile = (scratch / "root.usda").generic_u8string();
    desc.root_layer = ovrig_str_t{rootFile.data(), rootFile.size()};
    ovrig_scene_t *scene = nullptr;
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the live scratch stage opens");
        return;
    }
    auto value = [&](const char *attribute) {
        double v = 0.0;
        uint32_t n = 0;
        if (ovrig_scene_attribute_value(scene, Id(scene, attribute), &v, 1,
                                        &n) != OVRIG_OK ||
            n != 1) {
            return -1.0;
        }
        return v;
    };
    auto set = [&](const char *attribute, double v) {
        ovrig_edit_t *edit = nullptr;
        if (ovrig_scene_begin_edit(scene, Str("Set"), &edit) != OVRIG_OK) {
            return OVRIG_ERROR;
        }
        ovrig_edit_set_doubles(edit, Id(scene, attribute), std::nan(""), &v, 1);
        return ovrig_edit_commit(edit);
    };
    struct File {
        std::string path, name;
        bool dirty;
    };
    auto files = [&] {
        uint32_t count = 0;
        ovrig_scene_file_layers(scene, nullptr, 0, &count);
        std::vector<ovrig_file_layer_t> raw(count);
        ovrig_scene_file_layers(scene, raw.data(), count, &count);
        std::vector<File> out;
        for (const ovrig_file_layer_t &layer : raw) {
            out.push_back({std::string(layer.path.data, layer.path.size),
                           std::string(layer.name.data, layer.name.size),
                           layer.dirty});
        }
        return out;
    };
    auto dirty = [&] {
        std::string names;
        for (const File &file : files()) {
            if (file.dirty) {
                names += file.name + " ";
            }
        }
        return names;
    };
    struct TextRow {
        std::string name;
        bool writable, session, target;
    };
    auto texts = [&] {
        uint32_t count = 0;
        ovrig_scene_text_layers(scene, nullptr, 0, &count);
        std::vector<ovrig_text_layer_t> raw(count);
        ovrig_scene_text_layers(scene, raw.data(), count, &count);
        std::vector<TextRow> out;
        for (const ovrig_text_layer_t &layer : raw) {
            out.push_back({std::string(layer.name.data, layer.name.size),
                           layer.writable, layer.session, layer.edit_target});
        }
        return out;
    };
    auto drain = [&] {
        uint32_t total = 0, count = 0;
        ovrig_change_t changes[64];
        do {
            ovrig_scene_poll_changes(scene, changes, 64, &count);
            total += count;
        } while (count == 64);
        return total;
    };
    auto info = [&] {
        ovrig_live_info_t out{};
        ovrig_scene_live_info(scene, &out);
        return out;
    };
    auto save = [&](const std::string &path) {
        const ovrig_str_t view{path.data(), path.size()};
        return ovrig_scene_save_layers(scene, &view, 1);
    };
    // Neither a live address nor the stand-in's identifier.
    auto clean = [&](const fs::path &file) {
        return !holds(file, "live:") && !holds(file, "anon:") &&
               !holds(file, "live-stand-in");
    };
    const std::string rootPath = files()[0].path;
    const size_t textsBefore = texts().size();

    Check(!info().joined && ovrig_scene_pump_live(scene, nullptr) == OVRIG_OK &&
              ovrig_scene_leave_live(scene) == OVRIG_OK,
          "a stage in no session pumps and leaves as a no-op");
    Check(ovrig_scene_live_inject(scene, Str("#usda 1.0\n")) ==
              OVRIG_UNAVAILABLE,
          "nothing is injected outside a stand-in session");
    {
        ovrig_live_join_t real{};
        real.layer_uri = Str("file:/not/a/live/layer.usda");
        const ovrig_status_t expected = ovrig_scene_live_supported()
                                            ? OVRIG_INVALID_ARGUMENT
                                            : OVRIG_UNAVAILABLE;
        Check(ovrig_scene_join_live(scene, &real) == expected &&
                  !info().joined && texts().size() == textsBefore,
              "an address that is no live layer's is refused and the stage "
              "is as it was");
    }

    Check(set("/Shot.weight", 4.0) == OVRIG_OK && dirty() == "root.usda ",
          "an edit before the join lands in the root layer");
    drain();
    ovrig_live_join_t join{};
    join.stand_in = true;
    Check(ovrig_scene_join_live(scene, &join) == OVRIG_OK && info().joined &&
              info().stand_in && info().identifier.size > 0,
          "joining a stand-in session");
    Check(drain() > 0, "the join is a change the app hears of");
    Check(ovrig_scene_join_live(scene, &join) == OVRIG_ERROR,
          "a second join is refused");
    Check(files().size() == 2 && value("/Shot.weight") == 4.0 &&
              value("/Shot.gain") == 3.0,
          "the live layer is no file of the stage and the stage composes as "
          "before");
    {
        const std::vector<TextRow> rows = texts();
        bool found = false, sessionLocked = false;
        for (const TextRow &row : rows) {
            if (row.name == "live session") {
                found = row.session && !row.writable && row.target;
            }
            if (row.name == "session") {
                sessionLocked = !row.writable;
            }
        }
        Check(rows.size() == textsBefore + 1 && found && sessionLocked,
              "the live layer lists as the edit target, and neither it nor "
              "the session layer is edited as text");
    }
    Check(ovrig_scene_set_edit_target(scene, 0) == OVRIG_ERROR,
          "the edit target stays the live layer while joined");

    // A local edit goes to the live layer: no file changes.
    Check(save(rootPath) == OVRIG_OK && dirty().empty(),
          "the edit made before the join saves");
    Check(set("/Shot.weight", 9.0) == OVRIG_OK &&
              value("/Shot.weight") == 9.0 && dirty().empty(),
          "an edit while joined changes the stage and leaves every file "
          "saved");
    drain();

    // Another participant's edit arrives with the pump, not before, and is
    // no undo step.
    Check(ovrig_scene_live_inject(
              scene, Str("#usda 1.0\n\nover \"Shot\"\n{\n"
                         "    double peer = 6\n    double gain = 8\n\n"
                         "    def Xform \"Theirs\"\n    {\n"
                         "        double size = 1\n    }\n}\n")) == OVRIG_OK &&
              info().pending_jobs == 1 && value("/Shot.peer") == -1.0,
          "an edit from the session waits for the pump");
    Check(ovrig_scene_live_inject(scene, Str("not a layer")) ==
              OVRIG_INVALID_ARGUMENT,
          "text that is no layer is not queued");
    uint32_t ran = 0;
    Check(ovrig_scene_pump_live(scene, &ran) == OVRIG_OK && ran == 1 &&
              info().pending_jobs == 0 && value("/Shot.peer") == 6.0 &&
              value("/Shot.gain") == 8.0 && value("/Shot/Theirs.size") == 1.0 &&
              value("/Shot.weight") == 9.0,
          "the pump applies it over the stage and keeps the local edit");
    Check(drain() > 0 && dirty().empty(),
          "the arriving edit reaches the app as changes and dirties no file");
    Check(ovrig_scene_undo(scene) == OVRIG_OK && value("/Shot.weight") == 4.0 &&
              value("/Shot.peer") == 6.0 && value("/Shot.gain") == 8.0,
          "undo takes back the local edit and leaves the session's");
    Check(ovrig_scene_redo(scene) == OVRIG_OK && value("/Shot.weight") == 9.0,
          "redo sends the local edit again");

    // A key is a spline, which the session carries like any other value.
    const auto key = [&](const char *attribute, double time, double v) {
        ovrig_edit_t *edit = nullptr;
        ovrig_scene_begin_edit(scene, Str("Key"), &edit);
        ovrig_edit_set_doubles(edit, Id(scene, attribute), time, &v, 1);
        return ovrig_edit_commit(edit);
    };
    const auto at = [&](double time, const char *attribute) {
        ovrig_scene_set_time(scene, time);
        return value(attribute);
    };
    const ovrig_path_id_t shot = Id(scene, "/Shot");
    const ovrig_path_id_t weight = Id(scene, "/Shot.weight");
    {
        Check(info().carries_curves,
              "a stand-in session carries animation curves");
        Check(key("/Shot.weight", 10.0, 6.0) == OVRIG_OK &&
                  at(10.0, "/Shot.weight") == 6.0 &&
                  Keys(scene, shot) == std::vector<double>{10.0} &&
                  dirty().empty(),
              "a key set while joined lands in the session's layer and "
              "leaves every file saved");
        Check(ovrig_scene_undo(scene) == OVRIG_OK &&
                  Keys(scene, shot).empty() &&
                  at(10.0, "/Shot.weight") == 9.0 &&
                  ovrig_scene_redo(scene) == OVRIG_OK &&
                  Keys(scene, shot) == std::vector<double>{10.0},
              "the key is one undo step");
        const double ten = 10.0;
        ovrig_curve_op_t move = CurveOp(OVRIG_CURVE_MOVE_KEYS, &ten, 1);
        move.dv = 1.5;
        Check(EditCurve(scene, weight, move) == OVRIG_OK &&
                  at(10.0, "/Shot.weight") == 7.5 && dirty().empty(),
              "a curve edit while joined travels the same way");

        // Another participant moves that key and adds one: the whole curve
        // arrives, shows, and is no undo step here.
        drain();
        Check(
            ovrig_scene_live_inject(scene, Str("#usda 1.0\n\nover \"Shot\"\n{\n"
                                               "    double weight.spline = {\n"
                                               "        10: 3; post linear,\n"
                                               "        20: 5; post linear,\n"
                                               "    }\n}\n")) == OVRIG_OK &&
                ovrig_scene_pump_live(scene, &ran) == OVRIG_OK && ran == 1 &&
                at(10.0, "/Shot.weight") == 3.0 &&
                at(15.0, "/Shot.weight") == 4.0 &&
                Keys(scene, shot) == std::vector<double>{10.0, 20.0} &&
                drain() > 0 && dirty().empty(),
            "a curve from the session arrives with the pump, key for key");
        Check(ovrig_scene_undo(scene) == OVRIG_OK &&
                  ovrig_scene_undo(scene) == OVRIG_OK &&
                  ovrig_scene_undo(scene) == OVRIG_OK &&
                  value("/Shot.weight") == 4.0 &&
                  ovrig_scene_redo(scene) == OVRIG_OK &&
                  value("/Shot.weight") == 9.0,
              "the arriving curve added no undo step: three undos are the "
              "curve edit, the key and the value before them");
        ovrig_scene_set_time(scene, 0.0);
    }

    // Nothing written while joined names the session.
    Check(set("/Shot.gain", 5.0) == OVRIG_OK, "another edit while joined");
    Check(save(rootPath) == OVRIG_OK && clean(scratch / "root.usda") &&
              clean(scratch / "anim.usda") &&
              holds(scratch / "root.usda", "weight = 4") &&
              holds(scratch / "anim.usda", "gain = 3"),
          "a save while joined writes the files as they were, with no "
          "live address");
    const std::string copy = (scratch / "copy.usda").generic_u8string();
    Check(ovrig_scene_export_root(scene, Str(copy.c_str()),
                                  Str(copy.c_str())) == OVRIG_OK &&
              clean(scratch / "copy.usda") &&
              holds(scratch / "copy.usda", "weight = 4"),
          "an exported copy holds no live address either");
    const std::string moved = (scratch / "moved.usda").generic_u8string();
    Check(ovrig_scene_adopt_root(scene, Str(moved.c_str())) == OVRIG_OK &&
              clean(scratch / "moved.usda") && info().joined &&
              value("/Shot.weight") == 9.0,
          "save as while joined writes a clean file and stays joined");

    // Leaving takes the session's opinions with it.
    Check(ovrig_scene_leave_live(scene) == OVRIG_OK && !info().joined &&
              value("/Shot.weight") == 4.0 && value("/Shot.gain") == 3.0 &&
              value("/Shot.peer") == -1.0 &&
              value("/Shot/Theirs.size") == -1.0 &&
              texts().size() == textsBefore,
          "leaving restores the stage the files describe");
    Check(drain() > 0, "the leave is a change the app hears of");
    Check(ovrig_scene_undo(scene) == OVRIG_NOT_FOUND,
          "the steps made in the session went with it");
    Check(set("/Shot.weight", 7.0) == OVRIG_OK && dirty() == "moved.usda " &&
              ovrig_scene_set_edit_target(scene, 1) == OVRIG_OK,
          "edits go to the files again and the edit target moves again");

    // A session whose client has no encoding for a spline: a key sent
    // would end its layer for everyone, so none is made.
    {
        ovrig_live_join_t old{};
        old.stand_in = true;
        old.stand_in_without_curves = true;
        Check(ovrig_scene_join_live(scene, &old) == OVRIG_OK && info().joined &&
                  !info().carries_curves,
              "joining a session that cannot carry curves");
        const auto refused = [&](ovrig_status_t status) {
            return status == OVRIG_ERROR &&
                   Of(ovrig_scene_last_error()).find("animation curves") !=
                       std::string::npos;
        };
        Check(set("/Shot.weight", 9.0) == OVRIG_OK &&
                  refused(key("/Shot.weight", 10.0, 6.0)) &&
                  value("/Shot.weight") == 9.0 && Keys(scene, shot).empty(),
              "there a key is refused in plain words and changes nothing");
        ovrig_curve_op_t insert = CurveOp(OVRIG_CURVE_INSERT_KEY);
        insert.time = 5.0;
        Check(refused(EditCurve(scene, weight, insert)) &&
                  Keys(scene, shot).empty(),
              "and so is a curve edit");
        {
            // The value set with the refused key goes back with it.
            ovrig_edit_t *edit = nullptr;
            ovrig_scene_begin_edit(scene, Str("Both"), &edit);
            const double two = 2.0, six = 6.0;
            ovrig_edit_set_doubles(edit, Id(scene, "/Shot.gain"), std::nan(""),
                                   &two, 1);
            ovrig_edit_set_doubles(edit, weight, 10.0, &six, 1);
            Check(refused(ovrig_edit_commit(edit)) &&
                      value("/Shot.gain") == 3.0,
                  "an edit refused part way is rolled back whole");
        }
        Check(ovrig_scene_undo(scene) == OVRIG_OK &&
                  value("/Shot.weight") == 7.0,
              "the refused edits are no undo steps: one undo is the value "
              "set before them");
        Check(ovrig_scene_leave_live(scene) == OVRIG_OK && !info().joined,
              "leaving it");
    }

    // Closing a joined stage leaves the session on the way.
    Check(ovrig_scene_join_live(scene, &join) == OVRIG_OK &&
              ovrig_scene_live_inject(
                  scene, Str("#usda 1.0\n\nover \"Shot\"\n{\n}\n")) == OVRIG_OK,
          "a second session on the same stage, with an edit still queued");
    ovrig_scene_close(scene);
    Check(clean(scratch / "moved.usda") && clean(scratch / "anim.usda"),
          "closing while joined leaves the files clean");
}

} // namespace

struct Reached {
    ovrig_status_t status = OVRIG_OK;
    std::vector<uint32_t> points;
    std::vector<float> distances;

    float At(uint32_t point) const
    {
        for (size_t i = 0; i < points.size(); ++i) {
            if (points[i] == point) {
                return distances[i];
            }
        }
        return -1.0f;
    }
};

Reached
From(ovrig_scene_t *scene, ovrig_path_id_t mesh,
     const std::vector<uint32_t> &sources, double radius, bool alongSurface)
{
    Reached out;
    uint32_t n = 0;
    out.status = ovrig_scene_points_from(scene, mesh, sources.data(),
                                         uint32_t(sources.size()), radius,
                                         alongSurface, nullptr, nullptr, 0, &n);
    out.points.resize(n);
    out.distances.resize(n);
    if (out.status == OVRIG_OK && n) {
        ovrig_scene_points_from(scene, mesh, sources.data(),
                                uint32_t(sources.size()), radius, alongSurface,
                                out.points.data(), out.distances.data(), n, &n);
    }
    return out;
}

std::vector<int32_t>
Ring(ovrig_scene_t *scene, ovrig_path_id_t mesh, uint32_t element,
     const std::vector<int32_t> &selected, bool shrink)
{
    uint32_t n = 0;
    if (ovrig_scene_mesh_ring(scene, mesh, element, shrink, selected.data(),
                              uint32_t(selected.size()), nullptr, 0,
                              &n) != OVRIG_OK) {
        return {-99};
    }
    std::vector<int32_t> out(n);
    ovrig_scene_mesh_ring(scene, mesh, element, shrink, selected.data(),
                          uint32_t(selected.size()), out.data(), n, &n);
    return out;
}

struct Mirrored {
    std::vector<int32_t> images;
    uint32_t unmatched = 0;
};

Mirrored
Mirror(ovrig_scene_t *scene, ovrig_path_id_t mesh, uint32_t element,
       uint32_t axis, const std::vector<int32_t> &selected)
{
    Mirrored out;
    out.images.assign(selected.size(), -99);
    if (ovrig_scene_mesh_mirror(scene, mesh, element, axis, selected.data(),
                                uint32_t(selected.size()), out.images.data(),
                                &out.unmatched) != OVRIG_OK) {
        out.images = {-99};
    }
    return out;
}

// Three quads in a row whose last is half as wide: x is -1, 0, 1 and 1.5,
// points 0 to 3 below and 4 to 7 above.
const char *const kLopsided =
    "#usda 1.0\n(\n    defaultPrim = \"Lop\"\n)\n\n"
    "def Mesh \"Lop\"\n{\n"
    "    int[] faceVertexCounts = [4, 4, 4]\n"
    "    int[] faceVertexIndices = [0, 1, 5, 4, 1, 2, 6, 5, 2, 3, 7, 6]\n"
    "    point3f[] points = [(-1,0,0), (0,0,0), (1,0,0), (1.5,0,0), "
    "(-1,1,0), (0,1,0), (1,1,0), (1.5,1,0)]\n"
    "    uniform token subdivisionScheme = \"none\"\n}\n";

// A selection grows and shrinks by a ring of its own kind, and is taken
// across the mesh's plane of symmetry point by point.
void
CheckRingsAndMirror(const char *scratch)
{
    namespace fs = std::filesystem;
    if (!scratch) {
        return;
    }
    using Ints = std::vector<int32_t>;
    const fs::path dir = fs::u8path(scratch);
    fs::create_directories(dir);
    std::ofstream(dir / "rings.usda", std::ios::binary) << SheetsLayer();
    std::ofstream(dir / "lop.usda", std::ios::binary) << kLopsided;
    WeightScene sheets((dir / "rings.usda").u8string());
    WeightScene lop((dir / "lop.usda").u8string());
    if (!sheets.scene || !lop.scene) {
        Check(false, "the sheets and the lopsided strip open");
        return;
    }
    ovrig_scene_t *scene = sheets.scene;
    const ovrig_path_id_t mesh = Id(scene, "/Sheets");
    const uint32_t face = OVRIG_SUBSET_FACE, point = OVRIG_SUBSET_POINT,
                   edge = OVRIG_SUBSET_EDGE;

    // Point 14 is (2,2) of the lower sheet, six points a row.
    const Ints cross = {8, 13, 14, 15, 20};
    Check(Ring(scene, mesh, point, {14}, false) == cross,
          "a point grows to the points an edge away, not across a quad");
    const Ints diamond = Ring(scene, mesh, point, cross, false);
    Check(diamond.size() == 13 &&
              Ring(scene, mesh, point, diamond, true) == cross &&
              Ring(scene, mesh, point, cross, true) == Ints{14} &&
              Ring(scene, mesh, point, {14}, true).empty(),
          "points shrink by the ring they grew by, down to none");
    Check(Ring(scene, mesh, point, {0}, false) == Ints({0, 1, 6}) &&
              Ring(scene, mesh, point, {0, 1, 6}, true) == Ints{0},
          "the mesh's border does not wear a selection away");
    Check(Ring(scene, mesh, point, {14, 36 + 14}, false).size() == 10,
          "each sheet grows on its own");

    // Face 12 is the middle quad of the lower sheet, five a row.
    const Ints block = {6, 7, 8, 11, 12, 13, 16, 17, 18};
    Check(Ring(scene, mesh, face, {12}, false) == block &&
              Ring(scene, mesh, face, block, true) == Ints{12} &&
              Ring(scene, mesh, face, {0}, false) == Ints({0, 1, 5, 6}),
          "a face grows to the faces that share a point with it and "
          "shrinks back");

    const Ints spokes = Ring(scene, mesh, edge, {15, 14}, false);
    Check(spokes == Ints({8, 14, 9, 15, 13, 14, 14, 15, 14, 20, 15, 16, 15,
                          21}) &&
              Ring(scene, mesh, edge, spokes, true) == Ints({14, 15}) &&
              Ring(scene, mesh, edge, {14, 21}, false).empty(),
          "an edge grows to the edges that share a point with it, pairs "
          "with the lower point first, and one the mesh has not is nothing");
    Check(Ring(scene, Id(scene, "/Nothing"), point, {0}, false) == Ints{-99},
          "a ring of a mesh that is not there is refused");

    // The sheets run 0 to 5 in x and y: their plane is at 2.5.
    const Mirrored px = Mirror(scene, mesh, point, 0, {0, 14, 36 + 11});
    Check(px.unmatched == 0 && px.images == Ints({5, 15, 36 + 6}),
          "a point's image is across the middle of a mesh that does not "
          "straddle its origin");
    const Mirrored fx = Mirror(scene, mesh, face, 0, {0, 12, 25 + 9});
    Check(fx.unmatched == 0 && fx.images == Ints({4, 12, 25 + 5}),
          "a face's image is the face on its corners' images");
    const Mirrored ex = Mirror(scene, mesh, edge, 0, {0, 1, 14, 20});
    Check(ex.unmatched == 0 && ex.images == Ints({4, 5, 15, 21}),
          "an edge's image is the edge between its ends' images");
    const Mirrored pz = Mirror(scene, mesh, point, 2, {3, 36 + 3});
    Check(pz.unmatched == 0 && pz.images == Ints({36 + 3, 3}),
          "across z the two sheets are each other's image");

    // The strip's plane stays at its origin, which pairs six of its
    // eight points; the middle of its extent would pair four.
    const ovrig_path_id_t strip = Id(lop.scene, "/Lop");
    const Mirrored lp = Mirror(lop.scene, strip, point, 0, {0, 1, 2, 3, 4, 7});
    Check(lp.unmatched == 2 && lp.images == Ints({2, 1, 0, -1, 6, -1}),
          "a point with none near its reflection has no image and is "
          "counted");
    const Mirrored lf = Mirror(lop.scene, strip, face, 0, {0, 1, 2});
    Check(lf.unmatched == 1 && lf.images == Ints({1, 0, -1}),
          "nor has a face one of whose corners has none");
    const Mirrored le = Mirror(lop.scene, strip, edge, 0, {0, 4, 2, 3});
    Check(le.unmatched == 1 && le.images == Ints({2, 6, -1, -1}),
          "nor an edge, which is -1 twice");
    Check(Mirror(lop.scene, strip, point, 1, {0, 4}).images == Ints({4, 0}) &&
              Mirror(lop.scene, Id(lop.scene, "/Nothing"), point, 0, {0})
                      .images == Ints{-99},
          "across y the rows swap, and a mesh that is not there is refused");
}

// A selection of points reaches along the surface or straight through
// space, from whichever of its points is nearest, and a nudge of what it
// reaches is one set of weights and one undo step.
void
CheckSelection(const std::string &examples, const char *scratch)
{
    namespace fs = std::filesystem;
    if (scratch) {
        const fs::path file = fs::u8path(scratch) / "selection.usda";
        fs::create_directories(file.parent_path());
        std::ofstream(file, std::ios::binary) << SheetsLayer();
        WeightScene sheets(file.u8string());
        if (!sheets.scene) {
            Check(false, "the two sheets open for a selection");
            return;
        }
        ovrig_scene_t *scene = sheets.scene;
        const ovrig_path_id_t mesh = Id(scene, "/Sheets");
        // Two points of the upper sheet: (1,1) and (4,4).
        const std::vector<uint32_t> sources = {36 + 7, 36 + 28};
        const double radius = 1.5;
        const auto straight = [&](uint32_t p) {
            double best = 1e30;
            for (const uint32_t s : sources) {
                const double dx = double(p % 36 % 6) - double(s % 36 % 6);
                const double dy = double(p % 36 / 6) - double(s % 36 / 6);
                const double dz = (double(p / 36) - double(s / 36)) * 0.1;
                best = std::min(best, std::sqrt(dx * dx + dy * dy + dz * dz));
            }
            return best;
        };
        size_t within[2] = {0, 0};
        for (uint32_t p = 0; p < 72; ++p) {
            within[p / 36] += straight(p) <= radius ? 1 : 0;
        }

        const Reached surface = From(scene, mesh, sources, radius, true);
        const Reached one = From(scene, mesh, {sources[0]}, radius, true);
        const Reached other = From(scene, mesh, {sources[1]}, radius, true);
        bool upper = !surface.points.empty(), noShorter = true, nearest = true;
        for (size_t i = 0; i < surface.points.size(); ++i) {
            const uint32_t p = surface.points[i];
            upper = upper && p >= 36;
            noShorter = noShorter &&
                        surface.distances[i] >= straight(p) - 1e-4 &&
                        surface.distances[i] <= radius;
            const float a = one.At(p), b = other.At(p);
            const float least = a < 0 ? b : b < 0 ? a : std::min(a, b);
            nearest = nearest && std::abs(surface.distances[i] - least) < 1e-5f;
        }
        Check(surface.status == OVRIG_OK && upper && within[0] > 0,
              "a selection reaches along its own sheet, not to the one a "
              "tenth beneath");
        Check(noShorter && surface.At(sources[0]) == 0.0f &&
                  surface.At(sources[1]) == 0.0f,
              "the points taken are at no distance and no other is nearer "
              "than a straight line");
        Check(nearest &&
                  surface.points.size() ==
                      one.points.size() + other.points.size() &&
                  surface.points.size() >= 10,
              "each point is as far as the nearest point taken");

        const Reached volume = From(scene, mesh, sources, radius, false);
        bool exact = true;
        size_t lower = 0;
        for (size_t i = 0; i < volume.points.size(); ++i) {
            const uint32_t p = volume.points[i];
            lower += p < 36 ? 1 : 0;
            exact = exact && std::abs(volume.distances[i] - straight(p)) < 1e-5;
        }
        Check(volume.status == OVRIG_OK && exact &&
                  volume.points.size() == within[0] + within[1] &&
                  lower == within[0] && lower > 0 &&
                  std::abs(volume.At(7) - 0.1f) < 1e-6f,
              "through space it reaches every point within the radius, the "
              "sheet beneath as well, by the straight line");
        Check(From(scene, mesh, {}, radius, true).points.empty() &&
                  From(scene, mesh, {500}, radius, false).points.empty() &&
                  From(scene, mesh, {500}, radius, true).points.empty() &&
                  From(scene, Id(scene, "/Nothing"), sources, radius, true)
                          .status != OVRIG_OK,
              "nothing taken, or a point the mesh has not, reaches nothing, "
              "and a mesh that is not there is refused");

        uint32_t n = 0;
        std::vector<float> xyz(72 * 3);
        Check(ovrig_scene_mesh_points(scene, mesh, nullptr, 0, &n) ==
                      OVRIG_OK &&
                  n == 72 &&
                  ovrig_scene_mesh_points(scene, mesh, xyz.data(), 72, &n) ==
                      OVRIG_OK &&
                  xyz[37 * 3] == 1.0f && xyz[37 * 3 + 1] == 0.0f &&
                  std::abs(xyz[37 * 3 + 2] - 0.1f) < 1e-6f,
              "a mesh's points are read where the pose put them");
        uint32_t faces = 0, corners = 0;
        std::vector<uint32_t> counts(50), indices(200);
        Check(ovrig_scene_mesh_topology(scene, mesh, nullptr, 0, &faces,
                                        nullptr, 0, &corners) == OVRIG_OK &&
                  faces == 50 && corners == 200 &&
                  ovrig_scene_mesh_topology(scene, mesh, counts.data(), 50,
                                            &faces, indices.data(), 200,
                                            &corners) == OVRIG_OK &&
                  counts[49] == 4 && indices[0] == 0 && indices[1] == 1 &&
                  indices[2] == 7 && indices[3] == 6,
              "and its faces as the mesh has them");
        // Over the quad of points 50, 51, 57 and 56, nearest its far edge.
        const double above[3] = {2.4, 2.9, 5.0};
        const double down[3] = {0.0, 0.0, -1.0};
        ovrig_mesh_hit_t hit;
        Check(ovrig_scene_mesh_cast(scene, above, down, &hit) == OVRIG_OK &&
                  hit.point == 56 && hit.edge[0] == 56 && hit.edge[1] == 57,
              "a ray names the nearest point and the nearest edge of the "
              "face it meets, the lower point first");
    }

    // The painted layer: what the nudge leaves is authored as its values.
    WeightScene tail(examples + "/01_FkChainTail.usda");
    WeightScene strips(examples + "/../docs/examples/skin_mover.usda");
    if (!tail.scene || !strips.scene) {
        Check(false, "the tail and the strip open for a nudge");
        return;
    }
    {
        const ovrig_path_id_t skin = tail.Mover("Seg1Skin");
        const ovrig_path_id_t node = tail.Tree(skin)[0].raw.prim;
        const std::vector<float> before = tail.Field(skin);
        // Up by a half where the selection is whole, a quarter at its
        // edge, held to the range.
        const float share[10] = {1, 1, 0.5f, 0.5f, 0, 0, 0, 0, 0, 0};
        std::vector<double> values;
        std::vector<float> expected;
        for (size_t i = 0; i < before.size(); ++i) {
            const float v =
                std::min(1.0f, std::max(0.0f, before[i] + 0.5f * share[i]));
            values.push_back(v);
            expected.push_back(v);
        }
        const ShownFrame rest = Shown(tail.scene, 1024.0);
        Check(before.size() == 10 &&
                  tail.Edit(skin, node, OVRIG_WEIGHT_SET_VALUES, "", values) ==
                      OVRIG_OK &&
                  Near(tail.Field(skin), expected) && expected[0] == 1.0f &&
                  std::abs(expected[1] - 1.0f) < 1e-6f &&
                  std::abs(expected[2] - 0.45f) < 1e-6f &&
                  expected[4] == before[4],
              "a nudge of a painted layer raises what it reaches and stops "
              "at one");
        Check(Shown(tail.scene, 1024.0).points != rest.points,
              "the mesh moves where a mover uses the weight");
        Check(ovrig_scene_undo(tail.scene) == OVRIG_OK &&
                  Near(tail.Field(skin), before) &&
                  Shown(tail.scene, 1024.0).points == rest.points,
              "and one undo takes the whole nudge back");
    }
    {
        // An influence: the others give way so each point still sums to
        // one, and a point pushed past one stops there.
        ovrig_scene_t *scene = strips.scene;
        const ovrig_path_id_t skin = strips.Mover("StripLinearSkin");
        const SkinRead authored = ReadSkin(scene, skin);
        const std::vector<uint32_t> points = {0, 4, 8};
        std::vector<float> weights;
        for (const uint32_t p : points) {
            weights.push_back(
                std::min(1.0f, std::max(0.0f, authored.weights[0][p] + 0.3f)));
        }
        ovrig_edit_t *edit = nullptr;
        ovrig_scene_begin_edit(scene, Str("Nudge joint weights"), &edit);
        ovrig_edit_skin_weights(edit, skin, 0, points.data(), weights.data(), 3,
                                true);
        Check(ovrig_edit_commit(edit) == OVRIG_OK,
              "a nudge of an influence commits");
        const SkinRead nudged = ReadSkin(scene, skin);
        Check(SumsToOne(nudged.total) && nudged.weights[0][0] == 1.0f &&
                  std::abs(nudged.weights[0][4] - 0.8f) < 1e-6f &&
                  std::abs(nudged.weights[1][4] - 0.2f) < 1e-6f &&
                  std::abs(nudged.weights[0][8] - 0.3f) < 1e-6f &&
                  std::abs(nudged.weights[1][8] - 0.7f) < 1e-6f &&
                  nudged.weights[0][2] == authored.weights[0][2],
              "the influence rises, stops at one, and every row still sums "
              "to one");
        Check(ovrig_scene_undo(scene) == OVRIG_OK &&
                  ReadSkin(scene, skin) == authored &&
                  ovrig_scene_undo(scene) != OVRIG_OK,
              "one undo restores every point, and it was one step");
    }
}

struct SubsetRead {
    ovrig_path_id_t prim = OVRIG_INVALID_PATH_ID;
    std::string name, family, familyType, problem;
    ovrig_subset_element_t element = OVRIG_SUBSET_OTHER;
    std::vector<int32_t> indices;
};

std::vector<SubsetRead>
Subsets(ovrig_scene_t *scene, ovrig_path_id_t mesh)
{
    std::vector<SubsetRead> out;
    uint32_t n = 0;
    if (ovrig_scene_subsets(scene, mesh, nullptr, 0, &n) != OVRIG_OK) {
        return out;
    }
    std::vector<ovrig_subset_t> raw(n);
    ovrig_scene_subsets(scene, mesh, raw.data(), n, &n);
    for (const ovrig_subset_t &subset : raw) {
        SubsetRead read;
        read.prim = subset.prim;
        read.name = Of(subset.name);
        read.family = Of(subset.family);
        read.familyType = Of(subset.family_type);
        read.problem = Of(subset.problem);
        read.element = subset.element;
        out.push_back(read);
    }
    // The strings above are the scene's until its next call.
    for (size_t i = 0; i < out.size(); ++i) {
        uint32_t count = 0;
        ovrig_scene_subset_indices(scene, out[i].prim, nullptr, 0, &count);
        out[i].indices.resize(count);
        if (count) {
            ovrig_scene_subset_indices(scene, out[i].prim,
                                       out[i].indices.data(), count, &count);
        }
        if (count != raw[i].index_count) {
            out[i].indices.clear();
        }
    }
    return out;
}

const SubsetRead *
Named(const std::vector<SubsetRead> &subsets, const char *name)
{
    for (const SubsetRead &subset : subsets) {
        if (subset.name == name) {
            return &subset;
        }
    }
    return nullptr;
}

ovrig_status_t
EditSubset(ovrig_scene_t *scene, ovrig_path_id_t mesh, const char *name,
           ovrig_subset_op_t op, const char *text = "",
           const std::vector<int32_t> &indices = {})
{
    ovrig_edit_t *edit = nullptr;
    ovrig_scene_begin_edit(scene, Str("Subsets"), &edit);
    ovrig_edit_subset(edit, mesh, Str(name), op, Str(text), indices.data(),
                      uint32_t(indices.size()));
    return ovrig_edit_commit(edit);
}

// A mesh's UsdGeomSubsets: listed, made of faces, points and edges, their
// indices set, renamed, deleted, their family judged, each one undo step.
void
CheckSubsets(const char *scratch)
{
    namespace fs = std::filesystem;
    const fs::path file = fs::u8path(scratch) / "subsets.usda";
    fs::create_directories(file.parent_path());
    std::string text = SheetsLayer();
    // The lower sheet's faces, as one of a family that is to cover the
    // mesh.
    std::ostringstream lower;
    lower << "    uniform token subsetFamily:sheet:familyType = "
             "\"partition\"\n\n"
          << "    def GeomSubset \"lower\"\n    {\n"
          << "        uniform token elementType = \"face\"\n"
          << "        uniform token familyName = \"sheet\"\n"
          << "        int[] indices = [";
    for (int i = 0; i < 25; ++i) {
        lower << (i ? "," : "") << i;
    }
    lower << "]\n    }\n}\n";
    text.replace(text.rfind("}\n"), 2, lower.str());
    std::ofstream(file, std::ios::binary) << text;
    const auto saved = [&] {
        std::ostringstream out;
        out << std::ifstream(file, std::ios::binary).rdbuf();
        return out.str();
    };

    WeightScene sheets(file.u8string());
    if (!sheets.scene) {
        Check(false, "the two sheets open for their subsets");
        return;
    }
    ovrig_scene_t *scene = sheets.scene;
    const ovrig_path_id_t mesh = Id(scene, "/Sheets");
    const auto error = [] { return Of(ovrig_scene_last_error()); };
    const auto has = [](const std::string &text, const char *part) {
        return text.find(part) != std::string::npos;
    };

    std::vector<SubsetRead> all = Subsets(scene, mesh);
    Check(all.size() == 1 && all[0].name == "lower" &&
              all[0].element == OVRIG_SUBSET_FACE && all[0].family == "sheet" &&
              all[0].familyType == "partition" && all[0].indices.size() == 25 &&
              all[0].indices[24] == 24 &&
              Text(scene, all[0].prim) == "/Sheets/lower",
          "a mesh lists its subsets: name, element, family and indices");
    Check(all.size() == 1 &&
              all[0].problem == "25 faces are in no subset of sheet",
          "a partition that leaves faces out says how many");
    Check(Subsets(scene, Id(scene, "/Nothing")).empty(),
          "a prim that is not there has none");

    // Faces.
    Check(EditSubset(scene, mesh, "upper", OVRIG_SUBSET_CREATE, "face",
                     {49, 25, 25, 26}) == OVRIG_OK,
          "a subset of faces is made");
    all = Subsets(scene, mesh);
    const SubsetRead *upper = Named(all, "upper");
    Check(all.size() == 2 && upper && upper->element == OVRIG_SUBSET_FACE &&
              upper->indices == std::vector<int32_t>({25, 26, 49}) &&
              upper->family.empty() && upper->familyType == "unrestricted" &&
              upper->problem.empty(),
          "its indices are sorted with none twice, and it is in no family");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              Subsets(scene, mesh).size() == 1 &&
              ovrig_scene_redo(scene) == OVRIG_OK &&
              Subsets(scene, mesh).size() == 2,
          "making it is one step");
    Check(EditSubset(scene, mesh, "upper", OVRIG_SUBSET_CREATE, "face") !=
                  OVRIG_OK &&
              has(error(), "already has a child named upper") &&
              EditSubset(scene, mesh, "2nd", OVRIG_SUBSET_CREATE, "face") !=
                  OVRIG_OK &&
              has(error(), "is not a name") &&
              EditSubset(scene, mesh, "tets", OVRIG_SUBSET_CREATE,
                         "tetrahedron") != OVRIG_OK &&
              has(error(), "faces, points or edges") &&
              Subsets(scene, mesh).size() == 2,
          "a name taken, a name that is none and an element not edited are "
          "refused in plain words");

    // The family.
    Check(EditSubset(scene, mesh, "upper", OVRIG_SUBSET_SET_FAMILY, "sheet") ==
              OVRIG_OK,
          "a subset joins a family");
    all = Subsets(scene, mesh);
    Check(all.size() == 2 && all[1].family == "sheet" &&
              all[1].familyType == "partition" &&
              all[0].problem == "22 faces are in no subset of sheet" &&
              all[1].problem == all[0].problem,
          "and every member says what the family lacks");
    std::vector<int32_t> rest;
    for (int32_t i = 25; i < 50; ++i) {
        rest.push_back(i);
    }
    Check(EditSubset(scene, mesh, "upper", OVRIG_SUBSET_SET_INDICES, "",
                     rest) == OVRIG_OK,
          "a subset's indices are set");
    all = Subsets(scene, mesh);
    Check(all.size() == 2 && all[1].indices == rest && all[0].problem.empty() &&
              all[1].problem.empty(),
          "a partition that covers the mesh once is valid");
    rest.push_back(24);
    rest.push_back(99);
    Check(EditSubset(scene, mesh, "upper", OVRIG_SUBSET_SET_INDICES, "",
                     rest) == OVRIG_OK,
          "indices that overlap and stray are still authored");
    all = Subsets(scene, mesh);
    Check(all.size() == 2 &&
              all[1].problem ==
                  "1 index names no face of the mesh; 1 face is in more than "
                  "one subset of sheet",
          "and the family says what is wrong with them");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              Subsets(scene, mesh)[1].problem.empty(),
          "setting indices is one step");
    Check(EditSubset(scene, mesh, "sheet", OVRIG_SUBSET_SET_FAMILY_TYPE,
                     "nonOverlapping") == OVRIG_OK &&
              EditSubset(scene, mesh, "upper", OVRIG_SUBSET_SET_INDICES, "",
                         {30}) == OVRIG_OK,
          "a family's type is set");
    all = Subsets(scene, mesh);
    Check(all.size() == 2 && all[0].familyType == "nonOverlapping" &&
              all[1].familyType == "nonOverlapping" && all[1].problem.empty(),
          "a family that need not cover the mesh is valid with faces left "
          "out");
    Check(EditSubset(scene, mesh, "sheet", OVRIG_SUBSET_SET_FAMILY_TYPE,
                     "tidy") != OVRIG_OK &&
              has(error(), "partition, nonOverlapping or unrestricted"),
          "a family type that is none is refused");
    ovrig_scene_undo(scene);
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              Subsets(scene, mesh)[0].familyType == "partition",
          "and one undo brings the family's type back");

    // Points and edges.
    Check(EditSubset(scene, mesh, "pins", OVRIG_SUBSET_CREATE, "point",
                     {5, 3, 3}) == OVRIG_OK &&
              EditSubset(scene, mesh, "seam", OVRIG_SUBSET_CREATE, "edge",
                         {7, 1, 0, 1, 1, 0}) == OVRIG_OK,
          "subsets of points and of edges are made");
    all = Subsets(scene, mesh);
    const SubsetRead *pins = Named(all, "pins");
    const SubsetRead *seam = Named(all, "seam");
    Check(all.size() == 4 && pins && pins->element == OVRIG_SUBSET_POINT &&
              pins->indices == std::vector<int32_t>({3, 5}) &&
              pins->problem.empty(),
          "points are counted one an index");
    Check(seam && seam->element == OVRIG_SUBSET_EDGE &&
              seam->indices == std::vector<int32_t>({0, 1, 1, 7}) &&
              seam->problem.empty(),
          "an edge is the two points it joins, the lower first, and none "
          "twice");
    Check(EditSubset(scene, mesh, "seam", OVRIG_SUBSET_SET_INDICES, "",
                     {0, 1, 2}) != OVRIG_OK &&
              has(error(), "an edge is two points") &&
              EditSubset(scene, mesh, "seam", OVRIG_SUBSET_SET_INDICES, "",
                         {1, 0, 0, 35}) == OVRIG_OK,
          "half an edge is refused");
    all = Subsets(scene, mesh);
    seam = Named(all, "seam");
    Check(seam && seam->indices == std::vector<int32_t>({0, 1, 0, 35}) &&
              seam->problem == "1 index names no edge of the mesh",
          "two points no face joins are no edge of the mesh");
    ovrig_scene_undo(scene);

    // Rename and delete.
    Check(EditSubset(scene, mesh, "seam", OVRIG_SUBSET_RENAME, "crease") ==
              OVRIG_OK,
          "a subset is renamed");
    all = Subsets(scene, mesh);
    const SubsetRead *crease = Named(all, "crease");
    Check(all.size() == 4 && !Named(all, "seam") && crease &&
              crease->element == OVRIG_SUBSET_EDGE &&
              crease->indices == std::vector<int32_t>({0, 1, 1, 7}),
          "it keeps what it held under its new name");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              Named(Subsets(scene, mesh), "seam") &&
              !Named(Subsets(scene, mesh), "crease") &&
              ovrig_scene_redo(scene) == OVRIG_OK &&
              Named(Subsets(scene, mesh), "crease"),
          "renaming is one step");
    Check(EditSubset(scene, mesh, "crease", OVRIG_SUBSET_RENAME, "pins") !=
                  OVRIG_OK &&
              has(error(), "already has a child named pins") &&
              Subsets(scene, mesh).size() == 4,
          "a rename onto a name taken is refused and changes nothing");
    Check(EditSubset(scene, mesh, "pins", OVRIG_SUBSET_DELETE) == OVRIG_OK &&
              Subsets(scene, mesh).size() == 3 &&
              !Named(Subsets(scene, mesh), "pins"),
          "a subset is deleted");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              Named(Subsets(scene, mesh), "pins") &&
              Named(Subsets(scene, mesh), "pins")->indices ==
                  std::vector<int32_t>({3, 5}),
          "and one undo brings it back whole");
    Check(EditSubset(scene, mesh, "nobody", OVRIG_SUBSET_DELETE) != OVRIG_OK &&
              has(error(), "has no subset nobody"),
          "a subset that is not there is not deleted");

    // What is saved is what USD reads as subsets.
    uint32_t layers = 0;
    ovrig_file_layer_t root{};
    ovrig_scene_file_layers(scene, &root, 1, &layers);
    const std::string path = Of(root.path);
    const ovrig_str_t view{path.data(), path.size()};
    Check(layers >= 1 && ovrig_scene_save_layers(scene, &view, 1) == OVRIG_OK,
          "the layer saves");
    const std::string written = saved();
    const size_t at = written.find("def GeomSubset \"crease\"");
    Check(at != std::string::npos &&
              has(written.substr(at, 200),
                  "uniform token elementType = \"edge\"") &&
              has(written.substr(at, 200), "int[] indices = [0, 1, 1, 7]") &&
              has(written, "def GeomSubset \"pins\"") &&
              has(written, "uniform token elementType = \"point\"") &&
              !has(written, "\"seam\""),
          "the file holds GeomSubset prims with their element types, and "
          "nothing of the name a subset had");
}

int
main(int argc, char **argv)
{
    if (argc < 2) {
        std::fprintf(stderr, "usage: testOvrigScene ArmRig.usda [picker.usda "
                             "[Biped_stack.usda [space_switch.usda [arcs.usda "
                             "[touch.usda [anim_layers.usda "
                             "[pose_interpolator.usda [ArmShotAnim.usda "
                             "[scratch directory]]]]]]]]]\n");
        return 2;
    }
    std::signal(SIGSEGV, OnCrash);
    std::signal(SIGABRT, OnCrash);
    std::signal(SIGFPE, OnCrash);
    ovrig_scene_desc_t desc;
    std::memset(&desc, 0, sizeof(desc));
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.load_payloads = true;

    ovrig_scene_t *scene = nullptr;
    desc.root_layer = Str("/no/such/layer.usda");
    Check(ovrig_scene_open(&desc, &scene) == OVRIG_NOT_FOUND && !scene,
          "a missing layer does not open");
    desc.root_layer = Str(argv[1]);
    if (ovrig_scene_open(&desc, &scene) != OVRIG_OK || !scene) {
        Check(false, "the arm rig opens");
        return 1;
    }

    // Rigs and movers.
    uint32_t rigs = 0;
    Check(ovrig_scene_rig_count(scene, &rigs) == OVRIG_OK && rigs == 1,
          "one rig");
    ovrig_path_id_t root = OVRIG_INVALID_PATH_ID;
    Check(ovrig_scene_rig_root(scene, 0, &root) == OVRIG_OK &&
              Text(scene, root) == "/ArmAsset/Rig",
          "the rig root is /ArmAsset/Rig");
    const ovrig_path_id_t shoulder =
        Id(scene, "/ArmAsset/Rig/Controls/ShoulderFK");
    const ovrig_path_id_t shoulderJoint =
        Id(scene, "/ArmAsset/Rig/Joints/Shoulder");
    uint32_t movers = 0;
    Check(ovrig_scene_mover_count(scene, root, &movers) == OVRIG_OK &&
              movers > 5,
          "the rig lists its movers");
    bool sawControl = false, sawJoint = false, sawSolverOrMover = false;
    for (uint32_t i = 0; i < movers; ++i) {
        ovrig_mover_info_t info;
        if (ovrig_scene_mover_info(scene, root, i, &info) != OVRIG_OK) {
            continue;
        }
        Check(info.rig_root == root, "a mover names its rig");
        sawControl |= info.prim == shoulder && info.role == OVRIG_ROLE_CONTROL;
        sawJoint |= info.prim == shoulderJoint && info.role == OVRIG_ROLE_JOINT;
        sawSolverOrMover |= info.role == OVRIG_ROLE_SOLVER ||
                            info.role == OVRIG_ROLE_MOVER ||
                            info.role == OVRIG_ROLE_CONSTRAINT;
    }
    Check(sawControl, "ShoulderFK is a control");
    Check(sawJoint, "Shoulder is a joint");
    Check(sawSolverOrMover, "the rig has solvers or movers");
    ovrig_mover_info_t info;
    Check(ovrig_scene_mover_info(scene, shoulder, 0, &info) == OVRIG_NOT_FOUND,
          "a control is not a rig root");

    // The execution stack: compiled entries in order, then solvers with
    // their joints, then what the compile set aside.
    {
        uint32_t count = 0;
        Check(ovrig_scene_exec_stack(scene, root, nullptr, 0, &count) ==
                      OVRIG_OK &&
                  count > 3,
              "the rig lists its execution stack");
        std::vector<ovrig_exec_op_t> ops(count);
        uint32_t filled = 0;
        Check(ovrig_scene_exec_stack(scene, root, ops.data(), count, &filled) ==
                      OVRIG_OK &&
                  filled == count,
              "the execution stack fills");
        int32_t last = -1;
        uint32_t lastKind = OVRIG_EXEC_MOVER;
        bool ordered = true, sawAim = false, sawIk = false;
        bool sawClamp = false, skipped = false;
        for (uint32_t i = 0; i < filled; ++i) {
            const ovrig_exec_op_t &op = ops[i];
            const std::string path = Text(scene, op.prim);
            const std::string type(op.type.data ? op.type.data : "",
                                   op.type.size);
            if (op.kind <= OVRIG_EXEC_CONSTRAINT) {
                ordered &=
                    lastKind <= OVRIG_EXEC_CONSTRAINT && op.ordinal >= last;
                last = op.ordinal;
            } else {
                ordered &= op.ordinal == -1 && op.kind >= lastKind;
            }
            lastKind = op.kind;
            skipped |= op.kind == OVRIG_EXEC_SKIPPED;
            if (path == "/ArmAsset/Rig/Movers/Pose/WristAim") {
                sawAim = op.kind == OVRIG_EXEC_CONSTRAINT &&
                         type == "RigExecAimConstraint" &&
                         (op.flags & OVRIG_EXEC_ENABLED);
            }
            if (path == "/ArmAsset/Rig/Movers/Pose/WristAim/ClampIKFKWeight") {
                sawClamp = op.kind == OVRIG_EXEC_MOVER;
            }
            if (path == "/ArmAsset/Rig/Solvers/IK") {
                uint32_t n = 0;
                ovrig_path_id_t targets[8];
                sawIk = ovrig_scene_exec_targets(scene, root, i, targets, 8,
                                                 &n) == OVRIG_OK &&
                        n == op.target_count && n > 0;
                if (op.kind == OVRIG_EXEC_SOLVER) {
                    sawIk = sawIk && n == 3 &&
                            Text(scene, targets[1]) ==
                                "/ArmAsset/Rig/Joints/Shoulder/Elbow";
                }
            }
        }
        Check(ordered, "compiled entries come in order, then the rest");
        Check(sawAim, "WristAim is a compiled constraint");
        Check(sawClamp, "ClampIKFKWeight is a compiled mover");
        Check(sawIk, "IK is listed with what it writes");
        Check(!skipped, "the arm rig compiles whole");
        uint32_t n = 0;
        Check(ovrig_scene_exec_targets(scene, root, count, nullptr, 0, &n) ==
                  OVRIG_NOT_FOUND,
              "no entry past the end");
        Check(ovrig_scene_exec_stack(scene, shoulder, nullptr, 0, &n) ==
                  OVRIG_NOT_FOUND,
              "a control has no execution stack");
    }
    static_assert(sizeof(ovrig_exec_op_t) == 56, "ovrig_exec_op_t layout");

    // Profiling: both workloads timed, the program's shape, the profiler's
    // scopes costliest first and the operations slowest first.
    {
        uint32_t n = 0;
        Check(ovrig_scene_profile_scopes(scene, root, nullptr, 0, &n) ==
                      OVRIG_OK &&
                  n == 0,
              "no scopes before a measurement");
        ovrig_profile_summary_t summary{};
        Check(ovrig_scene_profile(scene, root, 3, &summary) == OVRIG_OK,
              "the rig measures");
        Check(summary.samples == 3, "the samples asked for are taken");
        Check(summary.op_count > 0 && summary.longest_path >= 1 &&
                  summary.longest_path <= summary.op_count,
              "the program's shape is read");
        Check(summary.replay_best_ms <= summary.replay_median_ms &&
                  summary.replay_median_ms <= summary.replay_worst_ms &&
                  summary.scrub_best_ms <= summary.scrub_median_ms &&
                  summary.scrub_median_ms <= summary.scrub_worst_ms,
              "timings spread from best to worst");
        Check(summary.scope_count > 0 && summary.thread_count > 0,
              "profiled scopes are recorded");
        std::vector<ovrig_profile_scope_t> scopes(summary.scope_count);
        Check(ovrig_scene_profile_scopes(scene, root, scopes.data(),
                                         summary.scope_count, &n) == OVRIG_OK &&
                  n == summary.scope_count,
              "the scopes fill");
        bool costliest = true, named = true;
        for (uint32_t i = 0; i < n; ++i) {
            named &= scopes[i].name.size > 0 && scopes[i].count > 0;
            costliest &= i == 0 || scopes[i - 1].total_ms >= scopes[i].total_ms;
        }
        Check(named && costliest, "scopes come costliest first");
        std::vector<ovrig_profile_op_t> ops(summary.op_row_count);
        Check(ovrig_scene_profile_ops(scene, root, ops.data(),
                                      summary.op_row_count, &n) == OVRIG_OK &&
                  n == summary.op_row_count,
              "the operations fill");
        bool slowest = true, ran = true;
        for (uint32_t i = 0; i < n; ++i) {
            ran &= ops[i].runs > 0 && ops[i].max_ms >= ops[i].mean_ms;
            slowest &= i == 0 || ops[i - 1].mean_ms >= ops[i].mean_ms;
        }
        Check(ran && slowest, "operations come slowest first");
        const char *trace = "testOvrigScene_profile.json";
        Check(ovrig_scene_profile_write_trace(
                  scene, root, ovrig_str_t{trace, std::strlen(trace)}) ==
                  OVRIG_OK,
              "the trace writes");
        if (FILE *file = std::fopen(trace, "rb")) {
            Check(std::fgetc(file) != EOF, "the trace holds events");
            std::fclose(file);
        } else {
            Check(false, "the trace file exists");
        }
        std::remove(trace);
        Check(ovrig_scene_profile(scene, shoulder, 3, &summary) ==
                  OVRIG_NOT_FOUND,
              "a control does not measure");
    }
    static_assert(sizeof(ovrig_profile_summary_t) == 80,
                  "ovrig_profile_summary_t layout");
    static_assert(sizeof(ovrig_profile_scope_t) == 56,
                  "ovrig_profile_scope_t layout");
    static_assert(sizeof(ovrig_profile_op_t) == 64,
                  "ovrig_profile_op_t layout");

    // Pose packets.
    ovrig_time_range_t range;
    Check(ovrig_scene_time_range(scene, &range) == OVRIG_OK &&
              range.frames_per_second > 0.0,
          "the time range has a rate");
    ovrig_pose_packet_t packet;
    Check(ovrig_scene_acquire_pose(scene, &packet) == OVRIG_OK,
          "the first pose evaluates");
    const ovrig_generation_t first = packet.generation;
    double before[16];
    Check(PacketMatrix(packet, shoulder, before),
          "the packet holds ShoulderFK");
    double joint[16];
    Check(PacketMatrix(packet, shoulderJoint, joint),
          "the packet holds the shoulder joint");
    ovrig_scene_release_pose(scene, &packet);
    Check(ovrig_scene_acquire_pose(scene, &packet) == OVRIG_PENDING,
          "nothing new, nothing to acquire");

    // What a camera frames: the box around the drawn mesh, which reaches
    // past the controls and joints inside it.
    {
        ovrig_bounds_t bounds;
        Check(ovrig_scene_bounds(scene, &bounds) == OVRIG_OK,
              "the stage draws something");
        bool boxed = true;
        for (int k = 0; k < 3; ++k) {
            boxed = boxed && std::isfinite(bounds.lo[k]) &&
                    std::isfinite(bounds.hi[k]) && bounds.lo[k] < bounds.hi[k];
            boxed = boxed && bounds.lo[k] <= before[12 + k] &&
                    before[12 + k] <= bounds.hi[k] &&
                    bounds.lo[k] <= joint[12 + k] &&
                    joint[12 + k] <= bounds.hi[k];
        }
        Check(boxed, "the bounds are a box that holds the shoulder");
        Check(ovrig_scene_bounds(scene, nullptr) == OVRIG_INVALID_ARGUMENT &&
                  ovrig_scene_bounds(nullptr, &bounds) ==
                      OVRIG_INVALID_ARGUMENT,
              "bounds need a scene and somewhere to write");
    }
    static_assert(sizeof(ovrig_bounds_t) == 48, "ovrig_bounds_t layout");

    ovrig_frame_state_t state = OVRIG_FRAME_EMPTY;
    Check(ovrig_scene_frame_states(scene, packet.time, 1.0, &state, 1) ==
                  OVRIG_OK &&
              state == OVRIG_FRAME_READY,
          "the displayed frame is ready");

    // The control frame: world = avars * channel_space.
    ovrig_control_frame_t rest;
    Check(ovrig_scene_control_frame(scene, shoulder, &rest) == OVRIG_OK,
          "ShoulderFK has a control frame");
    Check(Near(rest.world, before, 16), "the frame's world is the packet's");
    Check(ovrig_scene_control_frame(scene, shoulderJoint, &rest) ==
              OVRIG_NOT_FOUND,
          "a joint has no control frame");
    ovrig_scene_control_frame(scene, shoulder, &rest);

    // An override moves the pose without authoring.
    const ovrig_path_id_t rz =
        Id(scene, "/ArmAsset/Rig/Controls/ShoulderFK.avars:rz");
    const double thirty = 30.0;
    const ovrig_value_override_t over{rz, &thirty, 1};
    Check(ovrig_scene_set_overrides(scene, &over, 1) == OVRIG_OK,
          "an avar takes an override");
    Check(ovrig_scene_acquire_pose(scene, &packet) == OVRIG_OK &&
              packet.generation > first,
          "an override makes a newer packet");
    double turned[16];
    Check(PacketMatrix(packet, shoulder, turned) && !Near(turned, before, 16),
          "the override turns ShoulderFK");
    ovrig_control_frame_t moved;
    Check(ovrig_scene_control_frame(scene, shoulder, &moved) == OVRIG_OK &&
              moved.rotate[2] == 30.0,
          "the control frame reads the override");
    Check(Near(moved.channel_space, rest.channel_space, 16, 1e-5),
          "a rotation leaves the channel space where it was");
    Check(Keys(scene, shoulder).empty(), "an override authors no key");
    const ovrig_path_id_t ty =
        Id(scene, "/ArmAsset/Rig/Controls/ShoulderFK.avars:ty");
    const double many[2] = {1.0, 2.0};
    const ovrig_value_override_t wrong{ty, many, 2};
    Check(ovrig_scene_set_overrides(scene, &wrong, 1) == OVRIG_INVALID_ARGUMENT,
          "a scalar avar refuses two numbers");
    Check(ovrig_scene_set_overrides(scene, nullptr, 0) == OVRIG_OK,
          "overrides clear");
    Check(ovrig_scene_acquire_pose(scene, &packet) == OVRIG_OK &&
              PacketMatrix(packet, shoulder, turned) &&
              Near(turned, before, 16),
          "clearing the override restores the pose");

    // Edits: a key, undo and redo.
    uint32_t drained = 0;
    ovrig_change_t changes[64];
    ovrig_scene_poll_changes(scene, changes, 64, &drained);
    ovrig_edit_t *edit = nullptr;
    Check(ovrig_scene_begin_edit(scene, Str("Key ShoulderFK"), &edit) ==
              OVRIG_OK,
          "an edit begins");
    const double fortyFive = 45.0;
    Check(ovrig_edit_set_doubles(edit, rz, 1001.0, &fortyFive, 1) == OVRIG_OK,
          "the edit takes a key");
    Check(ovrig_edit_commit(edit) == OVRIG_OK, "the key commits");
    Check(Has(Keys(scene, shoulder), 1001.0), "ShoulderFK has a key at 1001");
    Check(Keys(scene, rz) == std::vector<double>{1001.0},
          "the rz attribute has its one key");
    Check(ovrig_scene_poll_changes(scene, changes, 64, &drained) == OVRIG_OK &&
              drained > 0,
          "the key is reported as a change");
    Check(ovrig_scene_frame_states(scene, packet.time, 1.0, &state, 1) ==
                  OVRIG_OK &&
              state == OVRIG_FRAME_STALE,
          "an edit makes the displayed frame stale");
    Check(ovrig_scene_undo(scene) == OVRIG_OK && Keys(scene, shoulder).empty(),
          "undo takes the key away");
    Check(ovrig_scene_redo(scene) == OVRIG_OK &&
              Has(Keys(scene, shoulder), 1001.0),
          "redo puts the key back");
    Check(ovrig_scene_undo(scene) == OVRIG_OK, "undo again");
    Check(ovrig_scene_undo(scene) == OVRIG_NOT_FOUND, "nothing more to undo");

    // A failing edit leaves the layer as it was.
    edit = nullptr;
    ovrig_scene_begin_edit(scene, Str("Two keys"), &edit);
    ovrig_edit_set_doubles(edit, rz, 1002.0, &fortyFive, 1);
    ovrig_edit_set_doubles(edit, ty, 1002.0, many, 2);
    Check(ovrig_edit_commit(edit) == OVRIG_INVALID_ARGUMENT,
          "a bad value fails the commit");
    Check(Keys(scene, shoulder).empty(), "the failed commit left no key");

    // Prims: define and remove, undone.
    edit = nullptr;
    ovrig_scene_begin_edit(scene, Str("Add a scope"), &edit);
    Check(ovrig_edit_define_prim(edit, Str("/ArmAsset/Rig/Extra"),
                                 Str("Scope")) == OVRIG_OK,
          "the edit takes a new prim");
    Check(ovrig_edit_define_prim(edit, Str("relative"), Str("Scope")) ==
              OVRIG_INVALID_ARGUMENT,
          "a relative path is refused");
    Check(ovrig_edit_commit(edit) == OVRIG_OK, "the new prim commits");
    const ovrig_path_id_t extra = Id(scene, "/ArmAsset/Rig/Extra");
    uint32_t after = 0;
    ovrig_scene_mover_count(scene, root, &after);
    Check(after == movers, "a scope is not a mover");
    edit = nullptr;
    ovrig_scene_begin_edit(scene, Str("Remove the scope"), &edit);
    ovrig_edit_remove_prim(edit, extra);
    Check(ovrig_edit_commit(edit) == OVRIG_OK, "the prim is removed");
    Check(ovrig_scene_undo(scene) == OVRIG_OK &&
              ovrig_scene_undo(scene) == OVRIG_OK,
          "both prim edits undo");

    // Layers.
    uint32_t layers = 0;
    Check(ovrig_scene_layer_count(scene, &layers) == OVRIG_OK && layers >= 1,
          "the stage has layers");
    ovrig_str_t identifier{nullptr, 0};
    Check(ovrig_scene_layer_identifier(scene, 0, &identifier) == OVRIG_OK &&
              identifier.size > 0,
          "the strongest layer has an identifier");
    Check(ovrig_scene_set_layer_muted(scene, 0, true) == OVRIG_INVALID_ARGUMENT,
          "the root layer stays on");
    Check(ovrig_scene_set_edit_target(scene, layers) == OVRIG_NOT_FOUND,
          "no layer past the stack");

    ovrig_scene_close(scene);
    CheckDeformers(argv[1]);
    CheckOperators(argv[1]);
    CheckCurves(argv[1]);
    CheckTimeRange(argv[1]);
    if (argc >= 4) {
        CheckLimbs(argv[3]);
        CheckLayers(argv[3]);
        CheckOpinions(argv[3]);
        CheckPrims(argv[3]);
    }
    if (argc >= 5) {
        CheckSpaces(argv[4]);
    }
    if (argc >= 6) {
        CheckArcs(argv[5]);
    }
    if (argc >= 7) {
        CheckTouch(argv[6]);
        std::string proxies = argv[6];
        const size_t slash = proxies.find_last_of("/\\");
        proxies = (slash == std::string::npos ? std::string(".")
                                              : proxies.substr(0, slash)) +
                  "/proxy_avars.usda";
        CheckProxyAvars(proxies);
    }
    if (argc >= 8) {
        CheckAnimLayers(argv[7]);
    }
    if (argc >= 9) {
        CheckPoseInterpolators(argv[8]);
    }
    if (argc >= 10) {
        CheckWarming(argv[9]);
    }
    if (argc >= 11) {
        CheckFiles(argv[10]);
    }
    if (argc >= 11) {
        CheckLayerText(argv[10], argv[3]);
    }
    if (argc >= 11) {
        CheckLive(argv[10]);
        CheckWeakerKeys(argv[10]);
    }
    {
        const std::string arm = argv[1];
        const size_t slash = arm.find_last_of("/\\");
        const std::string examples =
            slash == std::string::npos ? "." : arm.substr(0, slash);
        const char *biped = argc >= 4 ? argv[3] : nullptr;
        CheckWeights(examples, biped);
        CheckSurface(argc >= 11 ? argv[10] : nullptr, biped);
        CheckSkinWeights(examples, biped);
        CheckSelection(examples, argc >= 11 ? argv[10] : nullptr);
        CheckRingsAndMirror(argc >= 11 ? argv[10] : nullptr);
        if (argc >= 11) {
            CheckSubsets(argv[10]);
        }
    }
    if (argc >= 3) {
        CheckPicker(argv[2]);
    }
    if (gFailures) {
        std::fprintf(stderr, "%d failure(s)\n", gFailures);
        return 1;
    }
    std::printf("testOvrigScene: ok\n");
    return 0;
}
