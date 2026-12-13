// The scene library's contract on examples/ArmRig.usda, through its C header
// only: rigs and movers, pose packets and their generations, overrides and
// the control frame's convention, keys, edits with undo and redo, layers and
// change notices. With docs/examples/picker.usda as a second argument it also
// reads that stage's control picker, and with examples/biped/Biped_stack.usda
// as a third it switches a limb between IK and FK, matched.
#include "ovrig/scene.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <limits>
#include <string>
#include <thread>
#include <vector>

// The Rust mirror in ovrig-sys asserts the same sizes.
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

int
main(int argc, char **argv)
{
    if (argc < 2) {
        std::fprintf(stderr, "usage: testOvrigScene ArmRig.usda [picker.usda "
                             "[Biped_stack.usda [space_switch.usda [arcs.usda "
                             "[touch.usda [anim_layers.usda "
                             "[pose_interpolator.usda]]]]]]]\n");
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
    CheckCurves(argv[1]);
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
