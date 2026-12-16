// The ovrtx backend (Windows, Linux): NVIDIA Omniverse RTX through its C API,
// with ovstage as the runtime scene store. See ovrig/docs/architecture.md,
// "ovrtx backend", for the call mapping and ovrig/docs/ovrtx.md for building.
//
// This translation unit builds everywhere and reports the backend unavailable
// until OVRIG_HAVE_OVRTX is defined, which ovrig/CMakeLists.txt does when
// OVRIG_WITH_OVRTX finds the SDK. The SDK is NVIDIA-licensed and is never
// vendored: the build points at packages the developer unpacked.
//
// Shape: one ovstage instance and one ovrtx renderer per ovRig renderer. The
// root layer is populated into ovstage, and a small layer of our own adds a
// camera and a RenderProduct under /OvRig. Every change lands at an ovstage
// ordinal; Frame seals the newest ordinal (advances the write floor), steps
// the renderer at it, and copies LdrColor back for read_color. With a
// presenter attached it also maps LdrColor as a CUDA array on the
// presenter's stream (presenter.h), and the CPU copy becomes optional.
#include "backend.h"
#include "cudaDriver.h"

#include <memory>

#if defined(OVRIG_HAVE_OVRTX)
#include <ovrtx/ovrtx.h>
#include <ovrtx/ovrtx_config.h>
#include <ovstage/ovstage.h>
#include <ovstage/ovstage_population.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <utility>
#include <vector>

#endif

namespace ovrig::render {

#if defined(OVRIG_HAVE_OVRTX)
namespace {

// Where the packages' bin/ directories are at run time. CMake bakes in the
// build's packages; the environment overrides them for a moved install.
#if !defined(OVRIG_OVRTX_BIN_DIR)
#define OVRIG_OVRTX_BIN_DIR ""
#endif
#if !defined(OVRIG_OVSTAGE_BIN_DIR)
#define OVRIG_OVSTAGE_BIN_DIR ""
#endif

constexpr const char *kViewRoot = "/OvRig";
constexpr const char *kCameraPath = "/OvRig/Camera";
constexpr const char *kProductPath = "/OvRig/View";
constexpr const char *kColorVarPath = "/OvRig/View/LdrColor";
constexpr const char *kPickVarName = OVRTX_RENDER_VAR_PICK_HIT;
// Our own sensor aperture, in USD's tenths of a scene unit. Only the ratio
// to the focal length matters for a perspective view.
constexpr double kVerticalAperture = 24.0;
constexpr double kPi = 3.14159265358979323846;

std::string
EnvOr(const char *name, const char *fallback)
{
    const char *value = std::getenv(name);
    return (value && *value) ? std::string(value) : std::string(fallback);
}

ovx_string_t
Ovx(const std::string &text)
{
    return ovx_string_t{text.data(), text.size()};
}

ovx_string_t
Ovx(const char *text)
{
    return ovx_string_t{text, std::strlen(text)};
}

std::string
FromOvx(ovx_string_t text)
{
    return text.ptr ? std::string(text.ptr, text.length) : std::string();
}

std::string
WithDetail(const std::string &what, ovx_string_t detail)
{
    const std::string text = FromOvx(detail);
    return "ovrtx backend: " + what + (text.empty() ? "" : ": " + text);
}

std::string
OvrtxError(const std::string &what)
{
    return WithDetail(what, ovrtx_get_last_error());
}

std::string
OvstageError(const std::string &what)
{
    return WithDetail(what, ovstage_get_last_error());
}

std::string
PopulationError(const std::string &what)
{
    return WithDetail(what, ovstage_population_get_last_error());
}

ovrig_status_t
Fail(std::string message)
{
    SetLastError(std::move(message));
    return OVRIG_ERROR;
}

// The view layer: a camera and the RenderProduct that renders it. It is
// referenced at kViewRoot, so its targets name /OvRig paths.
std::string
ViewLayer(uint32_t width, uint32_t height)
{
    return "#usda 1.0\n"
           "(\n    defaultPrim = \"OvRig\"\n)\n\n"
           "def Scope \"OvRig\"\n{\n"
           "    def Camera \"Camera\"\n    {\n"
           "        token projection = \"perspective\"\n"
           "        float focalLength = 24\n"
           "        float verticalAperture = 24\n"
           "        float horizontalAperture = 32\n"
           "        float2 clippingRange = (0.1, 100000)\n"
           "    }\n\n"
           "    def RenderProduct \"View\"\n    {\n"
           "        rel camera = </OvRig/Camera>\n"
           "        int2 resolution = (" +
           std::to_string(width) + ", " + std::to_string(height) +
           ")\n"
           "        rel orderedVars = [</OvRig/View/LdrColor>]\n"
           "        token omni:rtx:rendermode = \"RealTimePathTracing\"\n"
           "        uint omni:rtx:rtpt:extraSpecularAndTransmissiveBounces = "
           "24\n"
           "        uint[] deviceIds = [0]\n\n"
           "        def RenderVar \"LdrColor\"\n        {\n"
           "            uniform string sourceName = \"LdrColor\"\n"
           "        }\n"
           "    }\n"
           "}\n";
}

// Lighting for a stage with none of its own, in ovrtx's physical units: a
// sky and a key light from above and to the side.
constexpr const char *kDefaultLightsPath = "/OvRig/DefaultLights";
constexpr const char *kGhostsPath = "/OvRig/Ghosts";
constexpr const char *kHeatPath = "/OvRig/Heat";
constexpr const char *kDefaultLights = R"(#usda 1.0
(
    defaultPrim = "DefaultLights"
)

def Scope "DefaultLights"
{
    def DomeLight "Sky"
    {
        float inputs:intensity = 300
    }

    def DistantLight "Key"
    {
        float inputs:intensity = 1000
        float3 xformOp:rotateXYZ = (-35, 25, 0)
        uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
    }
}
)";

// The config entries ovrtx is initialized with; renderers must match them.
std::vector<ovrtx_config_entry_t>
RendererEntries(const std::string &ovrtxBin)
{
    std::vector<ovrtx_config_entry_t> entries;
    if (!ovrtxBin.empty()) {
        entries.push_back(
            ovrtx_config_entry_binary_package_root_path(Ovx(ovrtxBin)));
    }
    entries.push_back(ovrtx_config_entry_keep_system_alive(true));
    return entries;
}

// ovstage and ovrtx are initialized once per process and shut down when the
// last renderer goes.
class Runtime {
public:
    static bool Acquire(std::string *error)
    {
        std::lock_guard<std::mutex> lock(Mutex());
        if (Users() > 0) {
            ++Users();
            return true;
        }
        const std::string ovstageBin =
            EnvOr("OVRIG_OVSTAGE_BIN", OVRIG_OVSTAGE_BIN_DIR);
        std::vector<ovstage_config_entry_t> stageEntries;
        if (!ovstageBin.empty()) {
            stageEntries.push_back(
                ovstage_config_entry_binary_package_root_path(Ovx(ovstageBin)));
        }
        const ovstage_config_t stageConfig{stageEntries.data(),
                                           stageEntries.size()};
        if (ovstage_initialize(&stageConfig) != OVSTAGE_OK) {
            *error = OvstageError("ovstage_initialize");
            return false;
        }

        const std::string ovrtxBin =
            EnvOr("OVRIG_OVRTX_BIN", OVRIG_OVRTX_BIN_DIR);
        const std::vector<ovrtx_config_entry_t> entries =
            RendererEntries(ovrtxBin);
        const ovrtx_config_t config{entries.data(), entries.size()};
        // Registers ovrtx's schemas with ovstage too; before any population.
        ovrtx_register_schema_paths(&config);
        if (ovrtx_initialize(&config).status != OVRTX_API_SUCCESS) {
            *error = OvrtxError("ovrtx_initialize");
            ovstage_shutdown();
            return false;
        }
        ++Users();
        return true;
    }

    static void Release()
    {
        std::lock_guard<std::mutex> lock(Mutex());
        if (Users() == 0 || --Users() > 0) {
            return;
        }
        ovrtx_shutdown();
        ovstage_shutdown();
    }

private:
    static std::mutex &Mutex()
    {
        static std::mutex mutex;
        return mutex;
    }
    static int &Users()
    {
        static int users = 0;
        return users;
    }
};

DLTensor
CpuTensor(const void *data, int64_t *rows, DLDataType dtype)
{
    DLTensor tensor{};
    tensor.data = const_cast<void *>(data);
    tensor.device.device_type = kDLCPU;
    tensor.device.device_id = 0;
    tensor.ndim = 1;
    tensor.dtype = dtype;
    tensor.shape = rows;
    tensor.strides = nullptr; // compact
    tensor.byte_offset = 0;
    return tensor;
}

DLDataType
Dtype(uint8_t code, uint8_t bits, uint16_t lanes)
{
    DLDataType dtype{};
    dtype.code = code;
    dtype.bits = bits;
    dtype.lanes = lanes;
    return dtype;
}

const DLDataType kMatrix4d = Dtype(kDLFloat, 64, 16);
const DLDataType kFloat3 = Dtype(kDLFloat, 32, 3);
const DLDataType kFloat4 = Dtype(kDLFloat, 32, 4);
const DLDataType kFloat2 = Dtype(kDLFloat, 32, 2);
const DLDataType kFloat = Dtype(kDLFloat, 32, 1);
const DLDataType kInt2 = Dtype(kDLInt, 32, 2);
const DLDataType kBool = Dtype(kDLBool, 8, 1);
const DLDataType kTokenId = Dtype(kDLUInt, 64, 1);

// A uint32 param of a mapped render var.
bool
ParamU32(const ovrtx_render_var_output_t &output, const char *name,
         uint32_t *value)
{
    for (size_t i = 0; i < output.num_params; ++i) {
        const ovrtx_render_var_param_t &param = output.params[i];
        if (FromOvx(param.name) != name || !param.dl.data) {
            continue;
        }
        const auto *bytes =
            static_cast<const uint8_t *>(param.dl.data) + param.dl.byte_offset;
        if (param.dl.dtype.bits == 32) {
            std::memcpy(value, bytes, sizeof(uint32_t));
            return true;
        }
        if (param.dl.dtype.bits == 64) {
            uint64_t wide = 0;
            std::memcpy(&wide, bytes, sizeof(wide));
            *value = uint32_t(wide);
            return true;
        }
    }
    return false;
}

const DLTensor *
NamedTensor(const ovrtx_render_var_output_t &output, const char *name)
{
    for (size_t i = 0; i < output.num_tensors; ++i) {
        const ovrtx_render_var_tensor_t &tensor = output.tensors[i];
        if (tensor.name && tensor.dl && FromOvx(*tensor.name) == name) {
            return tensor.dl;
        }
    }
    return nullptr;
}

// Element `row`, component `component` of a compact CPU tensor of
// `components`-wide rows, as a double.
double
Component(const DLTensor &tensor, int64_t row, int64_t component,
          int64_t components)
{
    const auto *base =
        static_cast<const uint8_t *>(tensor.data) + tensor.byte_offset;
    const int64_t index = row * components + component;
    if (tensor.dtype.code == kDLFloat && tensor.dtype.bits == 64) {
        double value = 0.0;
        std::memcpy(&value, base + index * 8, 8);
        return value;
    }
    if (tensor.dtype.code == kDLFloat && tensor.dtype.bits == 32) {
        float value = 0.0f;
        std::memcpy(&value, base + index * 4, 4);
        return value;
    }
    return 0.0;
}

bool
EndsWith(const std::string &text, const char *suffix)
{
    const size_t n = std::strlen(suffix);
    return text.size() >= n && text.compare(text.size() - n, n, suffix) == 0;
}

class OvrtxBackend final : public Backend {
public:
    ~OvrtxBackend() override
    {
        DropDeviceColor(nullptr);
        for (auto &entry : _mappings) {
            ReleaseMapping(&entry.second);
        }
        for (auto &entry : _queries) {
            ReleaseQuery(&entry.second);
        }
        ReleaseQuery(&_camera);
        ReleaseQuery(&_product);
        if (_renderer) {
            if (_attached) {
                ovrtx_detach_ovstage(_renderer);
            }
            ovrtx_destroy_renderer(_renderer);
        }
        if (_stage) {
            ovstage_destroy_instance(_stage);
        }
        if (_runtime) {
            Runtime::Release();
        }
    }

    ovrig_status_t Open(const ovrig_render_desc_t &desc)
    {
        std::string error;
        if (!Runtime::Acquire(&error)) {
            SetLastError(error);
            return OVRIG_UNAVAILABLE;
        }
        _runtime = true;
        _width = std::max<uint32_t>(desc.width, 1);
        _height = std::max<uint32_t>(desc.height, 1);

        const ovstage_instance_desc_t stageDesc{"ovRig", nullptr};
        if (ovstage_create_instance(&stageDesc, &_stage) != OVSTAGE_OK) {
            _stage = nullptr;
            SetLastError(OvstageError("ovstage_create_instance"));
            return OVRIG_UNAVAILABLE;
        }
        _dictionary = ovstage_get_path_dictionary(_stage);

        // The entries point into ovrtxBin; keep it alive past the call.
        const std::string ovrtxBin =
            EnvOr("OVRIG_OVRTX_BIN", OVRIG_OVRTX_BIN_DIR);
        const std::vector<ovrtx_config_entry_t> entries =
            RendererEntries(ovrtxBin);
        const ovrtx_config_t config{entries.data(), entries.size()};
        if (ovrtx_create_renderer(&config, &_renderer).status !=
            OVRTX_API_SUCCESS) {
            _renderer = nullptr;
            SetLastError(OvrtxError("ovrtx_create_renderer"));
            return OVRIG_UNAVAILABLE;
        }
        if (ovrtx_attach_ovstage(_renderer, _stage).status !=
            OVRTX_API_SUCCESS) {
            return Fail(OvrtxError("ovrtx_attach_ovstage"));
        }
        _attached = true;

        const ovrig_status_t populated = Populate(desc.root_layer);
        if (populated != OVRIG_OK) {
            return populated;
        }
        if (!MakeQuery({kCameraPath}, &_camera) ||
            !MakeQuery({kProductPath}, &_product)) {
            return OVRIG_ERROR;
        }
        return OVRIG_OK;
    }

    ovrig_render_backend_t Kind() const override
    {
        return OVRIG_RENDER_OVRTX;
    }

    ovrig_status_t Resize(uint32_t width, uint32_t height) override
    {
        _width = std::max<uint32_t>(width, 1);
        _height = std::max<uint32_t>(height, 1);
        const int32_t resolution[2] = {int32_t(_width), int32_t(_height)};
        const ovrig_status_t status =
            Write(_product.handle, "resolution", resolution, 1, kInt2,
                  OVSTAGE_SEMANTIC_NONE);
        if (status != OVRIG_OK) {
            return status;
        }
        // The aperture follows the aspect ratio.
        return _hasCamera ? WriteCamera() : OVRIG_OK;
    }

    ovrig_status_t SetMode(ovrig_render_mode_t mode) override
    {
        _mode = mode;
        _hasMode = true;
        const char *name = mode == OVRIG_RENDER_MODE_PATH_TRACED
                               ? "PathTracing"
                               : "RealTimePathTracing";
        ovx_token_t token{};
        if (!Intern(name, &token)) {
            return Fail("ovrtx backend: could not intern the render mode");
        }
        return Write(_product.handle, "omni:rtx:rendermode", &token.raw_id, 1,
                     kTokenId, OVSTAGE_SEMANTIC_TOKEN_ID);
    }

    ovrig_status_t SetCamera(const ovrig_camera_t &camera) override
    {
        _cameraState = camera;
        _hasCamera = true;
        return WriteCamera();
    }

    ovrig_status_t PublishPose(const ovrig_pose_packet_t &packet,
                               const PathTable &paths) override
    {
        const ovrig_status_t placed =
            WriteXforms(packet.xform_prims, packet.xform_matrices,
                        packet.xform_count, paths);
        if (placed != OVRIG_OK) {
            return placed;
        }
        const ovrig_status_t moved =
            WritePoints(packet.points, packet.points_count, paths);
        if (moved != OVRIG_OK) {
            return moved;
        }
        // A material reads a constant primvar one float4 at a time, so
        // value i of a primvar goes to `primvars:NAMEi`.
        bool joined = false;
        for (uint32_t i = 0; i < packet.primvar_count; ++i) {
            const ovrig_primvar_span_t &span = packet.primvars[i];
            if (span.components != 4 || !span.values) {
                continue;
            }
            joined |= _shaded.insert(paths.at(span.prim)).second;
            Query *query =
                QueryFor({paths.at(span.prim)}, /*worldXforms=*/false);
            if (!query) {
                return OVRIG_ERROR;
            }
            const std::string name =
                "primvars:" + std::string(span.name.data, span.name.size);
            for (uint32_t value = 0; value < span.value_count; ++value) {
                const ovrig_status_t status = Write(
                    query->handle, (name + std::to_string(value)).c_str(),
                    span.values + 4 * value, 1, kFloat4, OVSTAGE_SEMANTIC_NONE);
                if (status != OVRIG_OK) {
                    return status;
                }
            }
        }
        return joined && _hasCamera ? WriteViewer() : OVRIG_OK;
    }

    ovrig_status_t WriteXforms(const ovrig_path_id_t *prims,
                               const double *matrices, uint32_t count,
                               const PathTable &paths) override
    {
        if (count == 0) {
            return OVRIG_OK;
        }
        std::vector<std::string> names;
        names.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            names.push_back(paths.at(prims[i]));
        }
        Query *query = QueryFor(names, /*worldXforms=*/true);
        if (!query) {
            return OVRIG_ERROR;
        }
        return Write(query->handle, "omni:xform", matrices, count, kMatrix4d,
                     OVSTAGE_SEMANTIC_MATRIX);
    }

    ovrig_status_t WritePoints(const ovrig_points_span_t *points,
                               uint32_t count, const PathTable &paths) override
    {
        if (count == 0) {
            return OVRIG_OK;
        }
        std::vector<std::string> prims;
        std::vector<int64_t> counts;
        prims.reserve(count);
        counts.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            prims.push_back(paths.at(points[i].prim));
            counts.push_back(points[i].point_count);
        }
        Query *query = QueryFor(prims, /*worldXforms=*/false);
        if (!query) {
            return OVRIG_ERROR;
        }
        // One tensor per prim: the meshes have different point counts.
        std::vector<DLTensor> tensors;
        tensors.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            tensors.push_back(CpuTensor(points[i].points, &counts[i], kFloat3));
        }
        return WriteTensors(query->handle, "points", tensors, true,
                            OVSTAGE_SEMANTIC_POINT);
    }

    ovrig_status_t WriteColors(const ovrig_points_span_t *colors,
                               uint32_t count, const PathTable &paths) override
    {
        if (count == 0) {
            return OVRIG_OK;
        }
        std::vector<std::string> prims;
        std::vector<int64_t> counts;
        prims.reserve(count);
        counts.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            prims.push_back(paths.at(colors[i].prim));
            counts.push_back(colors[i].point_count);
        }
        Query *query = QueryFor(prims, /*worldXforms=*/false);
        if (!query) {
            return OVRIG_ERROR;
        }
        std::vector<DLTensor> tensors;
        tensors.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            tensors.push_back(CpuTensor(colors[i].points, &counts[i], kFloat3));
        }
        return WriteTensors(query->handle, "primvars:displayColor", tensors,
                            true, OVSTAGE_SEMANTIC_COLOR);
    }

    // The ghosts are a layer of their own beside the stage's, so they come
    // and go without touching it.
    ovrig_status_t SetGhosts(const std::string &usda) override
    {
        return SetLayer(&_ghosts, kGhostsPath, usda);
    }

    // As is the weight heat mesh.
    ovrig_status_t SetHeat(const std::string &usda) override
    {
        return SetLayer(&_heat, kHeatPath, usda);
    }

    // A layer added beside the stage's at a path of its own, and its text,
    // to add again when the stage is reloaded.
    struct Beside {
        ovstage_population_usd_reference_handle_t handle{};
        bool present = false;
        std::string usda;
    };

    ovrig_status_t SetLayer(Beside *layer, const char *path,
                            const std::string &usda)
    {
        layer->usda = usda;
        if (!layer->present && usda.empty()) {
            return OVRIG_OK;
        }
        const int64_t ordinal = NextOrdinal();
        // The queries name prims by path, and these prims are about to go.
        for (auto &entry : _queries) {
            ReleaseQuery(&entry.second);
        }
        _queries.clear();
        if (layer->present) {
            layer->present = false;
            const ovrig_status_t status = WaitPopulation(
                ovstage_population_remove_usd_reference(_stage, layer->handle),
                "remove a layer beside the stage");
            if (status != OVRIG_OK) {
                return status;
            }
        }
        if (!usda.empty()) {
            const ovrig_status_t status = WaitPopulation(
                ovstage_population_add_usd_reference_from_string(
                    _stage, Ovx(usda), Ovx(path), &layer->handle),
                "add a layer beside the stage");
            if (status != OVRIG_OK) {
                return status;
            }
            layer->present = true;
        }
        return WaitPopulation(
            ovstage_population_apply_usd_changes(_stage, ordinal),
            "apply a layer beside the stage");
    }

    ovrig_status_t NotifyEdits(const std::vector<std::string> &primPaths,
                               bool structural) override
    {
        (void)primPaths;
        // Our queries name prims by path, so a structural edit may have
        // removed what they address. Rebuild them lazily.
        if (structural) {
            for (auto &entry : _queries) {
                ReleaseQuery(&entry.second);
            }
            _queries.clear();
        }
        // Republish the edited layers at a fresh ordinal so the renderer
        // sees composed edits, not only the values we write.
        return WaitPopulation(
            ovstage_population_apply_usd_changes(_stage, NextOrdinal()),
            "apply_usd_changes");
    }

    // ovstage reads the stage with a USD of its own, from the files on
    // disk: it sees the application's edits only as a flattened copy.
    bool ReadsOwnStage() const override
    {
        return true;
    }

    // ovstage removes nothing when it opens new content over old, so the
    // old is cleared first, as ovstage_population.h lays out. That takes
    // the view, the lights and the layers beside the stage with it: they
    // are added again, and the render settings written onto them.
    ovrig_status_t ReloadStage(const std::string &usda) override
    {
        for (auto &entry : _queries) {
            ReleaseQuery(&entry.second);
        }
        _queries.clear();
        ReleaseQuery(&_camera);
        ReleaseQuery(&_product);
        _shaded.clear();
        ovrig_status_t status = WaitPopulation(
            ovstage_population_reset_usd(_stage), "clear the stage");
        if (status != OVRIG_OK) {
            return status;
        }
        status = WaitPopulation(
            ovstage_population_apply_usd_changes(_stage, NextOrdinal()),
            "remove the old stage");
        if (status != OVRIG_OK) {
            return status;
        }
        _ghosts.present = false;
        _heat.present = false;
        status = PopulateFrom(usda, /*fromFile=*/false);
        if (status != OVRIG_OK) {
            return status;
        }
        if (!MakeQuery({kCameraPath}, &_camera) ||
            !MakeQuery({kProductPath}, &_product)) {
            return OVRIG_ERROR;
        }
        for (auto [layer, path] : {std::make_pair(&_ghosts, kGhostsPath),
                                   std::make_pair(&_heat, kHeatPath)}) {
            const std::string text = layer->usda;
            status = SetLayer(layer, path, text);
            if (status != OVRIG_OK) {
                return status;
            }
        }
        if (_hasMode) {
            status = SetMode(_mode);
            if (status != OVRIG_OK) {
                return status;
            }
        }
        return Resize(_width, _height);
    }

    ovrig_status_t SetOverlay(const ovrig_overlay_draw_list_t &) override
    {
        // The host composites the overlay over read_color's pixels.
        return OVRIG_OK;
    }

    ovrig_status_t Frame() override
    {
        const ovrig_status_t sealed = Seal();
        if (sealed != OVRIG_OK) {
            return sealed;
        }

        const bool picking = !_pickQueue.empty();
        if (picking) {
            const Pick &pick = _pickQueue.front();
            ovrtx_pick_query_desc_t query{};
            query.render_product_path = Ovx(kProductPath);
            query.left_ndc = pick.left;
            query.top_ndc = pick.top;
            query.right_ndc = pick.right;
            query.bottom_ndc = pick.bottom;
            query.flags = OVRTX_PICK_FLAG_INCLUDE_TRACKED_INFO;
            if (ovrtx_enqueue_pick_query(_renderer, &query).status !=
                OVRTX_API_SUCCESS) {
                return Fail(OvrtxError("enqueue_pick_query"));
            }
        }

        if (ovrtx_update_from_stage(_renderer, _sealed).status !=
            OVRTX_API_SUCCESS) {
            return Fail(OvrtxError("update_from_stage"));
        }
        const ovx_string_t product = Ovx(kProductPath);
        const ovrtx_render_product_set_t products{&product, 1};
        ovrtx_step_result_handle_t step{};
        const ovrtx_enqueue_result_t stepped = ovrtx_step_with_stage(
            _renderer, products, 1.0 / 60.0, _sealed, &step);
        if (stepped.status != OVRTX_API_SUCCESS) {
            return Fail(OvrtxError("step_with_stage"));
        }
        const ovrig_status_t waited =
            WaitRenderer(stepped.op_index, "wait for the step");
        if (waited != OVRIG_OK) {
            return waited;
        }
        ovrtx_render_product_set_outputs_t outputs{};
        if (ovrtx_fetch_results(_renderer, step, ovrtx_timeout_infinite,
                                &outputs)
                .status != OVRTX_API_SUCCESS) {
            return Fail(OvrtxError("fetch_results"));
        }
        ovrig_status_t status = OVRIG_OK;
        if (outputs.status == OVRTX_EVENT_FAILURE) {
            status = Fail("ovrtx backend: the frame failed: " +
                          FromOvx(outputs.error_message));
        } else {
            status = ReadOutputs(outputs, picking);
        }
        ovrtx_destroy_results(_renderer, step);
        if (picking && status == OVRIG_OK) {
            _pickQueue.pop_front();
        }
        return status;
    }

    ovrig_status_t ReadColor(std::vector<uint8_t> *rgba, uint32_t *width,
                             uint32_t *height) override
    {
        if (_presentStream && !_keepCpuColor) {
            SetLastError("ovrtx backend: a presenter takes the colour on the "
                         "GPU and no CPU copy was asked for");
            return OVRIG_UNAVAILABLE;
        }
        if (_color.empty()) {
            SetLastError("ovrtx backend: no frame rendered yet");
            return OVRIG_PENDING;
        }
        *rgba = _color;
        *width = _colorWidth;
        *height = _colorHeight;
        return OVRIG_OK;
    }

    ovrig_status_t AttachDeviceColor(void *stream, bool keepCpuColor) override
    {
        if (!stream) {
            DropDeviceColor(_presentStream);
        }
        _presentStream = stream;
        _keepCpuColor = !stream || keepCpuColor;
        return OVRIG_OK;
    }

    ovrig_status_t AcquireDeviceColor(DeviceColor *color) override
    {
        if (!_deviceColorHeld) {
            return OVRIG_PENDING;
        }
        *color = _deviceColor;
        return OVRIG_OK;
    }

    void ReleaseDeviceColor(void *stream) override
    {
        DropDeviceColor(stream);
    }

    ovrig_status_t EnqueuePick(float left, float top, float right, float bottom,
                               uint32_t ticket) override
    {
        // ovRig's rectangle is NDC (-1..1, y up); ovrtx's is the
        // RenderProduct's unit square with the origin top left.
        auto x = [](float v) {
            return std::clamp((v + 1.0f) * 0.5f, 0.0f, 1.0f);
        };
        auto y = [](float v) {
            return std::clamp((1.0f - v) * 0.5f, 0.0f, 1.0f);
        };
        Pick pick{ticket, x(left), y(top), x(right), y(bottom)};
        // One pixel at least, so a click picks what is under it.
        pick.right = std::max(pick.right,
                              std::min(1.0f, pick.left + 1.0f / float(_width)));
        pick.bottom = std::max(
            pick.bottom, std::min(1.0f, pick.top + 1.0f / float(_height)));
        _pickQueue.push_back(pick);
        _pickResults.erase(ticket);
        return OVRIG_OK;
    }

    ovrig_status_t FetchPick(uint32_t ticket,
                             std::vector<ovrig_pick_hit_t> *hits) override
    {
        const auto it = _pickResults.find(ticket);
        if (it == _pickResults.end()) {
            const bool queued =
                std::any_of(_pickQueue.begin(), _pickQueue.end(),
                            [&](const Pick &p) { return p.ticket == ticket; });
            if (queued) {
                return OVRIG_PENDING;
            }
            SetLastError("ovrtx backend: unknown pick ticket");
            return OVRIG_NOT_FOUND;
        }
        // The strings stay valid until the next fetch.
        _servedPaths = std::move(it->second.paths);
        std::vector<ovrig_pick_hit_t> served = std::move(it->second.hits);
        _pickResults.erase(it);
        for (size_t i = 0; i < served.size(); ++i) {
            served[i].prim_path =
                ovrig_str_t{_servedPaths[i].data(), _servedPaths[i].size()};
        }
        *hits = std::move(served);
        return OVRIG_OK;
    }

    ovrig_status_t
    SetSelection(uint32_t group,
                 const std::vector<std::string> &primPaths) override
    {
        if (group > 255) {
            SetLastError("ovrtx backend: selection groups run from 0 to 255");
            return OVRIG_INVALID_ARGUMENT;
        }
        // A group's old members that are not in the new list go back to
        // group 0, which draws no outline.
        std::vector<std::string> paths;
        std::vector<uint8_t> groups;
        std::vector<std::string> &members = _selection[group];
        for (const std::string &old : members) {
            if (std::find(primPaths.begin(), primPaths.end(), old) ==
                primPaths.end()) {
                paths.push_back(old);
                groups.push_back(0);
            }
        }
        for (const std::string &path : primPaths) {
            paths.push_back(path);
            groups.push_back(uint8_t(group));
        }
        members = group == 0 ? std::vector<std::string>() : primPaths;
        if (paths.empty()) {
            return OVRIG_OK;
        }
        std::vector<ovx_string_t> texts;
        texts.reserve(paths.size());
        for (const std::string &path : paths) {
            texts.push_back(Ovx(path));
        }
        const ovrtx_enqueue_result_t result =
            ovrtx_set_selection_outline_group_strings(
                _renderer, texts.data(), texts.size(), groups.data());
        if (result.status != OVRTX_API_SUCCESS) {
            return Fail(OvrtxError("set_selection_outline_group"));
        }
        return WaitRenderer(result.op_index, "set_selection_outline_group");
    }

    ovrig_status_t SetSelectionStyle(uint32_t group, ovrig_rgba_t outline,
                                     ovrig_rgba_t fill,
                                     float widthPixels) override
    {
        if (group == 0 || group > 255) {
            SetLastError("ovrtx backend: style groups run from 1 to 255");
            return OVRIG_INVALID_ARGUMENT;
        }
        const uint8_t id = uint8_t(group);
        ovrtx_selection_group_style_t style{};
        const float outlineColor[4] = {outline.r, outline.g, outline.b,
                                       outline.a};
        const float fillColor[4] = {fill.r, fill.g, fill.b, fill.a};
        std::memcpy(style.outline_color, outlineColor, sizeof(outlineColor));
        std::memcpy(style.fill_color, fillColor, sizeof(fillColor));
        style.outline_width = widthPixels;
        const ovrtx_enqueue_result_t result =
            ovrtx_set_selection_group_styles(_renderer, &id, &style, 1);
        if (result.status != OVRTX_API_SUCCESS) {
            return Fail(OvrtxError("set_selection_group_styles"));
        }
        return WaitRenderer(result.op_index, "set_selection_group_styles");
    }

    // ovstage 0.4 cannot stage arrays on CUDA, so a mapping is our own buffer,
    // written back by copy-in at unmap; it lands with the next Frame.
    ovrig_status_t MapPoints(const std::string &primPath, ovrig_memory_t memory,
                             ovrig_generation_t,
                             ovrig_mapped_points_t *out) override
    {
        if (memory != OVRIG_MEMORY_CPU && memory != OVRIG_MEMORY_CUDA) {
            SetLastError("ovrtx backend: points map to CPU or CUDA memory");
            return OVRIG_INVALID_ARGUMENT;
        }
        Query *query = QueryFor({primPath}, /*worldXforms=*/false);
        if (!query) {
            return OVRIG_ERROR;
        }
        // Reads see sealed data only.
        const ovrig_status_t sealed = Seal();
        if (sealed != OVRIG_OK) {
            return sealed;
        }
        Mapping mapping;
        mapping.prim = primPath;
        mapping.memory = memory;
        const ovrig_status_t read = ReadPoints(*query, &mapping.host);
        if (read != OVRIG_OK) {
            return read;
        }
        const size_t bytes = mapping.host.size() * sizeof(float);
        mapping.bytes = bytes;
        void *data = mapping.host.data();
        if (memory == OVRIG_MEMORY_CUDA) {
            std::string error;
            CudaDriver *cuda = CudaDriver::Get(&error);
            if (!cuda) {
                SetLastError("ovrtx backend: " + error);
                return OVRIG_UNAVAILABLE;
            }
            if (!cuda->Alloc(std::max<size_t>(bytes, 1), &mapping.device) ||
                (bytes > 0 &&
                 !cuda->CopyIn(mapping.device, mapping.host.data(), bytes))) {
                if (mapping.device) {
                    cuda->Free(mapping.device);
                }
                return Fail("ovrtx backend: could not stage points on CUDA "
                            "device 0");
            }
            mapping.host.clear();
            mapping.host.shrink_to_fit();
            data = reinterpret_cast<void *>(uintptr_t(mapping.device));
        }
        const uint64_t handle = _nextMapping++;
        out->handle = handle;
        out->point_count = uint32_t(bytes / (3 * sizeof(float)));
        out->points.data = data;
        out->points.size_bytes = bytes;
        out->points.memory = memory;
        out->points.device = memory == OVRIG_MEMORY_CUDA ? 0 : -1;
        _mappings.emplace(handle, std::move(mapping));
        return OVRIG_OK;
    }

    ovrig_status_t UnmapPoints(uint64_t handle, void *stream) override
    {
        const auto it = _mappings.find(handle);
        if (it == _mappings.end()) {
            SetLastError("ovrtx backend: unknown points mapping");
            return OVRIG_NOT_FOUND;
        }
        if (it->second.memory == OVRIG_MEMORY_CPU && stream) {
            SetLastError("ovrtx backend: a CPU mapping takes no CUDA stream");
            return OVRIG_INVALID_ARGUMENT;
        }
        Mapping mapping = std::move(it->second);
        _mappings.erase(it);
        Query *query = QueryFor({mapping.prim}, /*worldXforms=*/false);
        ovrig_status_t status = query ? OVRIG_OK : OVRIG_ERROR;
        if (status == OVRIG_OK) {
            status = WriteMapping(*query, mapping, stream);
        }
        ReleaseMapping(&mapping);
        return status;
    }

private:
    struct Query {
        ovstage_query_handle_t handle{};
        ovx_primpath_list_t list{};
    };

    struct Pick {
        uint32_t ticket;
        float left, top, right, bottom;
    };

    struct PickResult {
        std::vector<std::string> paths;
        std::vector<ovrig_pick_hit_t> hits;
    };

    struct Mapping {
        std::string prim;
        ovrig_memory_t memory = OVRIG_MEMORY_CPU;
        std::vector<float> host;  // xyz; CPU mappings
        cu::DevicePtr device = 0; // CUDA mappings
        size_t bytes = 0;
    };

    // The prim's current points, as xyz floats.
    ovrig_status_t ReadPoints(const Query &query, std::vector<float> *out)
    {
        ovx_token_t points{};
        if (!Intern("points", &points)) {
            return Fail("ovrtx backend: could not intern points");
        }
        ovstage_ordinal_range_t range{};
        range.end_ordinal = OVSTAGE_ORDINAL_MAX;
        ovstage_read_handle_t read{};
        const ovstage_enqueue_result_t enqueued = ovstage_read_attributes(
            _stage, query.handle, &points, 1, range, &read);
        if (enqueued.status != OVSTAGE_OK) {
            return Fail(OvstageError("read points"));
        }
        ovrig_status_t status = OVRIG_OK;
        bool found = false;
        for (;;) {
            ovstage_read_group_t group{};
            size_t count = 0;
            const ovstage_api_status_t fetched = ovstage_fetch_read_next(
                _stage, read, OVSTAGE_TIMEOUT_INFINITE, &group, 1, &count);
            if (fetched == OVSTAGE_ERROR_END_OF_ITERATION) {
                break;
            }
            if (fetched != OVSTAGE_OK) {
                status = Fail(OvstageError("read points"));
                break;
            }
            if (count == 0) {
                continue;
            }
            for (size_t c = 0; c < group.column_count && !found; ++c) {
                const ovstage_data_t &data = group.columns[c].data;
                if (data.tensor_count == 0) {
                    continue;
                }
                const DLTensor &tensor = data.tensors[0];
                if (tensor.device.device_type != kDLCPU ||
                    tensor.dtype.code != kDLFloat || tensor.dtype.bits != 32) {
                    status = Fail("ovrtx backend: points are not host float3");
                    break;
                }
                int64_t floats = tensor.dtype.lanes;
                for (int32_t d = 0; d < tensor.ndim; ++d) {
                    floats *= tensor.shape[d];
                }
                const auto *base = static_cast<const uint8_t *>(tensor.data) +
                                   tensor.byte_offset;
                out->resize(size_t(floats));
                std::memcpy(out->data(), base, size_t(floats) * sizeof(float));
                found = true;
            }
            ovstage_release_groups(_stage, &group, 1);
        }
        ovstage_release_read(_stage, read);
        if (status == OVRIG_OK && (!found || out->size() % 3 != 0)) {
            SetLastError("ovrtx backend: the prim has no points to map");
            return OVRIG_NOT_FOUND;
        }
        return status;
    }

    ovrig_status_t WriteMapping(const Query &query, const Mapping &mapping,
                                void *stream)
    {
        int64_t rows = 0;
        const void *data = mapping.host.data();
        ovstage_cuda_sync_t sync{};
        DLTensor tensor{};
        if (mapping.memory == OVRIG_MEMORY_CUDA) {
            rows = int64_t(mapping.bytes / (3 * sizeof(float)));
            data = reinterpret_cast<const void *>(uintptr_t(mapping.device));
            // 1 is the default stream, which also orders a NULL-stream kernel.
            sync.stream = stream ? uintptr_t(stream) : 1;
        } else {
            rows = int64_t(mapping.host.size() / 3);
        }
        tensor = CpuTensor(data, &rows, kFloat3);
        if (mapping.memory == OVRIG_MEMORY_CUDA) {
            tensor.device.device_type = kDLCUDA;
        }
        return WriteTensors(query.handle, "points", {tensor}, true,
                            OVSTAGE_SEMANTIC_POINT, sync);
    }

    void ReleaseMapping(Mapping *mapping)
    {
        if (mapping->device) {
            std::string error;
            // The write has completed, so ovstage holds no borrow.
            if (CudaDriver *cuda = CudaDriver::Get(&error)) {
                cuda->Free(mapping->device);
            }
            mapping->device = 0;
        }
    }

    ovrig_status_t Seal()
    {
        if (_ordinal <= _sealed) {
            return OVRIG_OK;
        }
        ovstage_write_floor_desc_t floor{};
        floor.ordinal = _ordinal;
        floor.scope = OVSTAGE_SCOPE_ALL;
        const ovstage_enqueue_result_t advanced =
            ovstage_advance_write_floor(_stage, &floor);
        if (advanced.status != OVSTAGE_OK ||
            !WaitStage(advanced.op_index, "advance_write_floor")) {
            return Fail(OvstageError("advance_write_floor"));
        }
        _sealed = _ordinal;
        return OVRIG_OK;
    }

    // The ordinal open for writes: above the last sealed one.
    int64_t NextOrdinal()
    {
        if (_ordinal <= _sealed) {
            _ordinal = _sealed + 1;
        }
        return _ordinal;
    }

    bool Intern(const char *text, ovx_token_t *token)
    {
        const ovx_string_t string = Ovx(text);
        return path_dictionary_create_tokens_from_strings(_dictionary, &string,
                                                          1, token)
                   .status == OVX_API_SUCCESS;
    }

    bool WaitStage(ovstage_op_id_t op, const char *what)
    {
        ovstage_op_wait_result_t waited{};
        if (ovstage_wait_op(_stage, op, OVSTAGE_TIMEOUT_INFINITE, &waited) !=
                OVSTAGE_OK ||
            waited.error_op_id_count > 0) {
            SetLastError(OvstageError(what));
            return false;
        }
        return true;
    }

    ovrig_status_t WaitRenderer(ovrtx_op_id_t op, const char *what)
    {
        ovrtx_op_wait_result_t waited{};
        if (ovrtx_wait_op(_renderer, op, ovrtx_timeout_infinite, &waited)
                    .status != OVRTX_API_SUCCESS ||
            waited.num_error_ops > 0) {
            return Fail(OvrtxError(what));
        }
        return OVRIG_OK;
    }

    ovrig_status_t WaitPopulation(ovstage_population_enqueue_result_t enqueued,
                                  const char *what)
    {
        if (enqueued.status != OVSTAGE_OK) {
            return Fail(PopulationError(what));
        }
        ovstage_population_op_wait_result_t waited{};
        if (ovstage_population_wait_op(_stage, enqueued.op_index,
                                       OVSTAGE_TIMEOUT_INFINITE,
                                       &waited) != OVSTAGE_OK ||
            waited.error_op_id_count > 0) {
            return Fail(PopulationError(what));
        }
        return OVRIG_OK;
    }

    ovrig_status_t Populate(ovrig_str_t rootLayer)
    {
        return PopulateFrom(rootLayer.data
                                ? std::string(rootLayer.data, rootLayer.size)
                                : std::string(),
                            /*fromFile=*/true);
    }

    // Opens `source`, a root layer's path or a layer's usda text (none
    // opens an empty stage), and adds the view and, when the stage has
    // none, lights.
    ovrig_status_t PopulateFrom(const std::string &source, bool fromFile)
    {
        const int64_t ordinal = NextOrdinal();
        const std::string empty = "#usda 1.0\n";
        const ovstage_population_enqueue_result_t opened =
            fromFile && !source.empty()
                ? ovstage_population_open_usd_from_file(
                      _stage, Ovx(source), ordinal,
                      OVSTAGE_POPULATION_DEFAULT_TIME,
                      OVSTAGE_POPULATION_DOMAIN_RENDERING)
                : ovstage_population_open_usd_from_string(
                      _stage, Ovx(source.empty() ? empty : source), ordinal,
                      OVSTAGE_POPULATION_DEFAULT_TIME,
                      OVSTAGE_POPULATION_DOMAIN_RENDERING);
        ovrig_status_t status = WaitPopulation(opened, "open the root layer");
        if (status != OVRIG_OK) {
            return status;
        }

        const std::string view = ViewLayer(_width, _height);
        ovstage_population_usd_reference_handle_t reference{};
        status =
            WaitPopulation(ovstage_population_add_usd_reference_from_string(
                               _stage, Ovx(view), Ovx(kViewRoot), &reference),
                           "add the view layer");
        if (status != OVRIG_OK) {
            return status;
        }
        status = WaitPopulation(
            ovstage_population_apply_usd_changes(_stage, ordinal),
            "apply the view layer");
        if (status != OVRIG_OK) {
            return status;
        }

        // ovrtx renders an unlit stage black, and rig assets rarely carry
        // lights.
        bool lit = false;
        status = StageHasLights(&lit);
        if (status != OVRIG_OK || lit) {
            return status;
        }
        ovstage_population_usd_reference_handle_t lights{};
        status = WaitPopulation(
            ovstage_population_add_usd_reference_from_string(
                _stage, Ovx(kDefaultLights), Ovx(kDefaultLightsPath), &lights),
            "add the default lights");
        if (status != OVRIG_OK) {
            return status;
        }
        return WaitPopulation(
            ovstage_population_apply_usd_changes(_stage, ordinal),
            "apply the default lights");
    }

    // Lights are prims of a UsdLux type or prims with a light API applied;
    // one filter ANDs its predicates, so each is its own query.
    ovrig_status_t StageHasLights(bool *lit)
    {
        static const std::vector<const char *> kLightTypes = {
            "CylinderLight", "DiskLight",     "DistantLight", "DomeLight",
            "DomeLight_1",   "GeometryLight", "PluginLight",  "PortalLight",
            "RectLight",     "SphereLight"};
        static const std::vector<const char *> kLightSchemas = {
            "LightAPI", "MeshLightAPI", "VolumeLightAPI"};
        size_t count = 0;
        ovrig_status_t status = CountPrims(
            "usd-prim-type", OVSTAGE_FILTER_OP_IN, kLightTypes, &count);
        if (status == OVRIG_OK && count == 0) {
            status = CountPrims("usd-schemas", OVSTAGE_FILTER_OP_CONTAINS,
                                kLightSchemas, &count);
        }
        *lit = count > 0;
        return status;
    }

    ovrig_status_t CountPrims(const char *attribute, ovstage_filter_op_t op,
                              const std::vector<const char *> &values,
                              size_t *count)
    {
        std::vector<ovx_string_t> texts;
        for (const char *value : values) {
            texts.push_back(Ovx(value));
        }
        ovstage_predicate_t predicate{};
        predicate.attribute.token = OVX_INVALID_TOKEN;
        predicate.attribute.string = Ovx(attribute);
        predicate.op = op;
        predicate.values = texts.data();
        predicate.value_count = texts.size();
        const ovstage_filter_t filter{&predicate, 1};
        ovstage_query_handle_t handle{};
        if (ovstage_query(_stage, &filter, nullptr, 0, &handle).status !=
            OVSTAGE_OK) {
            return Fail(OvstageError("query the stage's lights"));
        }
        ovstage_query_result_t result{};
        const bool fetched =
            ovstage_fetch_query_result(_stage, handle, OVSTAGE_TIMEOUT_INFINITE,
                                       &result) == OVSTAGE_OK;
        if (fetched) {
            *count = result.total_prim_count;
            ovstage_release_query_result(_stage, &result);
        }
        ovstage_release_query(_stage, handle);
        return fetched ? OVRIG_OK
                       : Fail(OvstageError("query the stage's lights"));
    }

    bool MakeQuery(const std::vector<std::string> &prims, Query *query)
    {
        std::vector<ovx_string_t> texts;
        texts.reserve(prims.size());
        for (const std::string &prim : prims) {
            texts.push_back(Ovx(prim));
        }
        if (path_dictionary_create_path_list_from_strings(
                _dictionary, texts.data(), texts.size(), &query->list)
                .status != OVX_API_SUCCESS) {
            SetLastError("ovrtx backend: could not intern prim paths");
            return false;
        }
        if (ovstage_query_from_path_list(_stage, query->list, &query->handle) !=
            OVSTAGE_OK) {
            SetLastError(OvstageError("query_from_path_list"));
            path_dictionary_release_path_list_reference(_dictionary,
                                                        query->list);
            query->list = ovx_primpath_list_t{};
            return false;
        }
        return true;
    }

    void ReleaseQuery(Query *query)
    {
        if (query->handle.raw_id != 0) {
            ovstage_release_query(_stage, query->handle);
        }
        if (query->list.raw_id != 0) {
            path_dictionary_release_path_list_reference(_dictionary,
                                                        query->list);
        }
        *query = Query{};
    }

    // A query per distinct prim list; poses publish the same lists frame
    // after frame. Xform queries also mark their prims' transforms as world
    // space, which is what the pose packet carries.
    Query *QueryFor(const std::vector<std::string> &prims, bool worldXforms)
    {
        const auto key = std::make_pair(worldXforms, prims);
        auto it = _queries.find(key);
        if (it != _queries.end()) {
            return &it->second;
        }
        Query query;
        if (!MakeQuery(prims, &query)) {
            return nullptr;
        }
        if (worldXforms) {
            const std::vector<uint8_t> reset(prims.size(), 1);
            if (Write(query.handle, "omni:resetXformStack", reset.data(),
                      int64_t(prims.size()), kBool,
                      OVSTAGE_SEMANTIC_NONE) != OVRIG_OK) {
                ReleaseQuery(&query);
                return nullptr;
            }
        }
        return &_queries.emplace(key, query).first->second;
    }

    // Writes fixed-size rows, one per prim of the query, at the open
    // ordinal.
    ovrig_status_t Write(ovstage_query_handle_t query, const char *attribute,
                         const void *data, int64_t rows, DLDataType dtype,
                         ovstage_attribute_semantic_t semantic)
    {
        int64_t shape = rows;
        const std::vector<DLTensor> tensors{CpuTensor(data, &shape, dtype)};
        return WriteTensors(query, attribute, tensors, false, semantic);
    }

    // Waits for the write: the caller's memory is only borrowed.
    ovrig_status_t WriteTensors(ovstage_query_handle_t query,
                                const char *attribute,
                                const std::vector<DLTensor> &tensors,
                                bool isArray,
                                ovstage_attribute_semantic_t semantic,
                                ovstage_cuda_sync_t sync = {})
    {
        ovstage_write_data_t data{};
        data.tensors = tensors.data();
        data.tensor_count = uint32_t(tensors.size());
        data.cuda_sync = sync;
        data.semantic = semantic;
        data.is_array = isArray;
        data.attribute_mode = OVSTAGE_ATTRIBUTE_MODE_REJECT;
        ovx_token_or_string_t name{};
        name.token = OVX_INVALID_TOKEN;
        name.string = Ovx(attribute);
        const ovstage_enqueue_result_t written = ovstage_write_attribute(
            _stage, query, name, NextOrdinal(), data, OVSTAGE_PRIM_MODE_UPSERT);
        if (written.status != OVSTAGE_OK ||
            !WaitStage(written.op_index, attribute)) {
            return Fail(OvstageError(std::string("write ") + attribute));
        }
        return OVRIG_OK;
    }

    ovrig_status_t WriteCamera()
    {
        const ovrig_camera_t &camera = _cameraState;
        const double aspect = double(_width) / double(_height);
        const bool ortho = camera.projection == OVRIG_PROJECTION_ORTHOGRAPHIC;
        float focal = 24.0f;
        float vertical = float(kVerticalAperture);
        if (ortho) {
            // Orthographic apertures are the view's size in tenths of a
            // scene unit.
            vertical = float(camera.ortho_height * 10.0);
        } else {
            const double half =
                std::max(camera.vertical_fov_degrees, 1e-3) * kPi / 360.0;
            focal = float(kVerticalAperture * 0.5 / std::tan(half));
        }
        const float horizontal = float(vertical * aspect);
        const float clipping[2] = {float(camera.near_clip),
                                   float(camera.far_clip)};
        ovx_token_t projection{};
        if (!Intern(ortho ? "orthographic" : "perspective", &projection)) {
            return Fail("ovrtx backend: could not intern the projection");
        }

        // The camera's transform is world space, like the poses'.
        if (!_cameraWorld) {
            const uint8_t reset = 1;
            const ovrig_status_t status =
                Write(_camera.handle, "omni:resetXformStack", &reset, 1, kBool,
                      OVSTAGE_SEMANTIC_NONE);
            if (status != OVRIG_OK) {
                return status;
            }
            _cameraWorld = true;
        }
        ovrig_status_t status =
            Write(_camera.handle, "omni:xform", camera.world_from_camera, 1,
                  kMatrix4d, OVSTAGE_SEMANTIC_MATRIX);
        if (status == OVRIG_OK) {
            status = Write(_camera.handle, "projection", &projection.raw_id, 1,
                           kTokenId, OVSTAGE_SEMANTIC_TOKEN_ID);
        }
        if (status == OVRIG_OK) {
            status = Write(_camera.handle, "focalLength", &focal, 1, kFloat,
                           OVSTAGE_SEMANTIC_NONE);
        }
        if (status == OVRIG_OK) {
            status = Write(_camera.handle, "verticalAperture", &vertical, 1,
                           kFloat, OVSTAGE_SEMANTIC_NONE);
        }
        if (status == OVRIG_OK) {
            status = Write(_camera.handle, "horizontalAperture", &horizontal, 1,
                           kFloat, OVSTAGE_SEMANTIC_NONE);
        }
        if (status == OVRIG_OK) {
            status = Write(_camera.handle, "clippingRange", clipping, 1,
                           kFloat2, OVSTAGE_SEMANTIC_NONE);
        }
        if (status == OVRIG_OK) {
            status = WriteViewer();
        }
        return status;
    }

    // A material is not told where it is seen from, so the meshes whose
    // shaders take rig primvars get it as one too: `primvars:viewer0` is
    // the camera's position with w 1, or the direction toward an
    // orthographic camera with w 0.
    ovrig_status_t WriteViewer()
    {
        if (_shaded.empty()) {
            return OVRIG_OK;
        }
        const bool ortho =
            _cameraState.projection == OVRIG_PROJECTION_ORTHOGRAPHIC;
        const double *row = _cameraState.world_from_camera + (ortho ? 8 : 12);
        const float viewer[4] = {float(row[0]), float(row[1]), float(row[2]),
                                 ortho ? 0.0f : 1.0f};
        for (const std::string &prim : _shaded) {
            Query *query = QueryFor({prim}, /*worldXforms=*/false);
            if (!query) {
                return OVRIG_ERROR;
            }
            const ovrig_status_t status =
                Write(query->handle, "primvars:viewer0", viewer, 1, kFloat4,
                      OVSTAGE_SEMANTIC_NONE);
            if (status != OVRIG_OK) {
                return status;
            }
        }
        return OVRIG_OK;
    }

    ovrig_status_t
    ReadOutputs(const ovrtx_render_product_set_outputs_t &outputs, bool picking)
    {
        bool sawColor = false;
        for (size_t p = 0; p < outputs.output_count; ++p) {
            const ovrtx_render_product_output_t &product = outputs.outputs[p];
            if (product.output_frame_count == 0) {
                continue;
            }
            // The newest frame of the step.
            const ovrtx_render_product_frame_output_t &frame =
                product.output_frames[product.output_frame_count - 1];
            for (size_t v = 0; v < frame.render_var_count; ++v) {
                const ovrtx_render_product_render_var_output_t &var =
                    frame.output_render_vars[v];
                const std::string path = FromOvx(var.render_var_path);
                const std::string source = FromOvx(var.source_name);
                ovrig_status_t status = OVRIG_OK;
                if (path == kColorVarPath) {
                    if (_keepCpuColor) {
                        status = ReadColorVar(var.output_handle);
                    }
                    if (status == OVRIG_OK && _presentStream) {
                        status = MapDeviceColor(var.output_handle);
                    }
                    sawColor = sawColor || status == OVRIG_OK;
                } else if (picking && (source == kPickVarName ||
                                       EndsWith(path, kPickVarName))) {
                    status = ReadPickVar(var.output_handle);
                }
                if (status != OVRIG_OK) {
                    return status;
                }
            }
        }
        if (!sawColor) {
            return Fail("ovrtx backend: the frame had no LdrColor output");
        }
        if (picking && _pickResults.count(_pickQueue.front().ticket) == 0) {
            // No pick output means nothing was under the rectangle.
            _pickResults[_pickQueue.front().ticket] = PickResult{};
        }
        return OVRIG_OK;
    }

    // Maps a render var to the CPU, hands it to `read`, and unmaps it.
    template <typename Read>
    ovrig_status_t WithCpuOutput(ovrtx_render_var_output_handle_t handle,
                                 Read read)
    {
        ovrtx_map_output_description_t mapping{};
        mapping.device_type = OVRTX_MAP_DEVICE_TYPE_CPU;
        ovrtx_render_var_output_t output{};
        if (ovrtx_map_render_var_output(_renderer, handle, &mapping,
                                        ovrtx_timeout_infinite, &output)
                .status != OVRTX_API_SUCCESS) {
            return Fail(OvrtxError("map_render_var_output"));
        }
        ovrig_status_t status = OVRIG_OK;
        if (output.status == OVRTX_EVENT_FAILURE) {
            status = Fail("ovrtx backend: " + FromOvx(output.error_message));
        } else {
            status = read(output);
        }
        const ovrtx_cuda_sync_t noSync{0, 0};
        ovrtx_unmap_render_var_output(_renderer, output.map_handle, noSync);
        return status;
    }

    ovrig_status_t ReadColorVar(ovrtx_render_var_output_handle_t handle)
    {
        return WithCpuOutput(handle, [&](const ovrtx_render_var_output_t &out) {
            if (out.num_tensors == 0 || !out.tensors[0].dl) {
                return Fail("ovrtx backend: LdrColor had no image");
            }
            // [height, width, 4] uint8, or [height, width] with 4 lanes.
            const DLTensor &image = *out.tensors[0].dl;
            if (image.ndim < 2 || image.dtype.bits != 8) {
                return Fail("ovrtx backend: LdrColor is not 8-bit RGBA");
            }
            const int64_t height = image.shape[0];
            const int64_t width = image.shape[1];
            const int64_t channels =
                image.ndim >= 3 ? image.shape[2] : image.dtype.lanes;
            if (channels != 4 || width <= 0 || height <= 0) {
                return Fail("ovrtx backend: LdrColor is not 8-bit RGBA");
            }
            const auto *base =
                static_cast<const uint8_t *>(image.data) + image.byte_offset;
            // DLPack strides count elements, which are bytes here.
            const int64_t pixelStride =
                image.strides ? image.strides[1] * (image.ndim >= 3 ? 1 : 4)
                              : 4;
            const int64_t rowStride =
                image.strides ? image.strides[0] * (image.ndim >= 3 ? 1 : 4)
                              : width * 4;
            _colorWidth = uint32_t(width);
            _colorHeight = uint32_t(height);
            _color.resize(size_t(width) * size_t(height) * 4);
            for (int64_t y = 0; y < height; ++y) {
                const uint8_t *row = base + y * rowStride;
                uint8_t *to = _color.data() + size_t(y) * size_t(width) * 4;
                if (pixelStride == 4) {
                    std::memcpy(to, row, size_t(width) * 4);
                    continue;
                }
                for (int64_t x = 0; x < width; ++x) {
                    std::memcpy(to + x * 4, row + x * pixelStride, 4);
                }
            }
            return OVRIG_OK;
        });
    }

    // Maps the colour as a CUDA array that is ready on the presenter's
    // stream, and holds it until the presenter releases it.
    ovrig_status_t MapDeviceColor(ovrtx_render_var_output_handle_t handle)
    {
        DropDeviceColor(_presentStream);
        ovrtx_map_output_description_t mapping{};
        mapping.device_type = OVRTX_MAP_DEVICE_TYPE_CUDA_ARRAY;
        mapping.sync_stream = reinterpret_cast<uintptr_t>(_presentStream);
        ovrtx_render_var_output_t output{};
        if (ovrtx_map_render_var_output(_renderer, handle, &mapping,
                                        ovrtx_timeout_infinite, &output)
                .status != OVRTX_API_SUCCESS) {
            return Fail(OvrtxError("map_render_var_output (CUDA array)"));
        }
        const DLTensor *image =
            output.num_tensors > 0 ? output.tensors[0].dl : nullptr;
        std::string problem;
        if (output.status == OVRTX_EVENT_FAILURE) {
            problem = FromOvx(output.error_message);
        } else if (!image || !image->data || image->ndim < 2 ||
                   image->shape[0] <= 0 || image->shape[1] <= 0) {
            problem = "LdrColor mapped with no CUDA array";
        }
        if (!problem.empty()) {
            const ovrtx_cuda_sync_t noSync{0, 0};
            ovrtx_unmap_render_var_output(_renderer, output.map_handle, noSync);
            return Fail("ovrtx backend: " + problem);
        }
        _deviceColorMap = output.map_handle;
        _deviceColor.array = image->data;
        _deviceColor.width = uint32_t(image->shape[1]);
        _deviceColor.height = uint32_t(image->shape[0]);
        _deviceColorHeld = true;
        return OVRIG_OK;
    }

    void DropDeviceColor(void *stream)
    {
        if (!_deviceColorHeld) {
            return;
        }
        const ovrtx_cuda_sync_t after{reinterpret_cast<uintptr_t>(stream), 0};
        ovrtx_unmap_render_var_output(_renderer, _deviceColorMap, after);
        _deviceColorHeld = false;
        _deviceColor = DeviceColor{};
    }

    ovrig_status_t ReadPickVar(ovrtx_render_var_output_handle_t handle)
    {
        const uint32_t ticket = _pickQueue.front().ticket;
        return WithCpuOutput(handle, [&](const ovrtx_render_var_output_t &out) {
            uint32_t magic = 0;
            uint32_t version = 0;
            uint32_t count = 0;
            if (!ParamU32(out, "magic", &magic) ||
                !ParamU32(out, "version", &version) ||
                magic != OVRTX_PICK_HIT_MAGIC ||
                version != OVRTX_PICK_HIT_VERSION) {
                return Fail("ovrtx backend: unknown pick-hit layout");
            }
            ParamU32(out, "hitCount", &count);
            const DLTensor *primPaths = NamedTensor(out, "primPath");
            const DLTensor *positions = NamedTensor(out, "worldPositionM");
            const DLTensor *normals = NamedTensor(out, "worldNormal");
            PickResult result;
            if (primPaths && primPaths->ndim >= 1) {
                count = uint32_t(std::min<int64_t>(count, primPaths->shape[0]));
                const auto *ids =
                    static_cast<const uint8_t *>(primPaths->data) +
                    primPaths->byte_offset;
                for (uint32_t i = 0; i < count; ++i) {
                    uint64_t id = 0;
                    std::memcpy(&id, ids + size_t(i) * 8, 8);
                    std::string path = ResolvePath(ovx_primpath_t{id});
                    if (path.empty()) {
                        continue;
                    }
                    ovrig_pick_hit_t hit{};
                    hit.instance_id = i;
                    for (int c = 0; c < 3; ++c) {
                        if (positions && positions->shape[0] > i) {
                            hit.world_position[c] =
                                Component(*positions, i, c, 3);
                        }
                        if (normals && normals->shape[0] > i) {
                            hit.world_normal[c] =
                                float(Component(*normals, i, c, 3));
                        }
                    }
                    result.paths.push_back(std::move(path));
                    result.hits.push_back(hit);
                }
            }
            _pickResults[ticket] = std::move(result);
            return OVRIG_OK;
        });
    }

    // A prim path id from a pick, as text.
    std::string ResolvePath(ovx_primpath_t path)
    {
        path_dictionary_instance_t dictionary{};
        if (ovrtx_get_path_dictionary(_renderer, &dictionary).status !=
            OVRTX_API_SUCCESS) {
            return std::string();
        }
        constexpr size_t kMaxDepth = 256;
        ovx_token_t buffer[kMaxDepth];
        ovx_token_t *tokens = nullptr;
        size_t tokenCount = 0;
        size_t processed = 0;
        if (path_dictionary_get_tokens_from_paths(&dictionary, &path, 1, buffer,
                                                  kMaxDepth, &tokens,
                                                  &tokenCount, &processed)
                    .status != OVX_API_SUCCESS ||
            processed != 1) {
            return std::string();
        }
        std::vector<ovx_string_t> names(tokenCount);
        if (tokenCount > 0 && path_dictionary_get_strings_from_tokens(
                                  &dictionary, tokens, tokenCount, names.data())
                                      .status != OVX_API_SUCCESS) {
            return std::string();
        }
        std::string text;
        for (const ovx_string_t &name : names) {
            text += '/';
            text += FromOvx(name);
        }
        return text.empty() ? std::string("/") : text;
    }

    bool _runtime = false;
    bool _attached = false;
    ovstage_instance_t *_stage = nullptr;
    path_dictionary_instance_t *_dictionary = nullptr;
    ovrtx_renderer_t *_renderer = nullptr;
    uint32_t _width = 1;
    uint32_t _height = 1;
    // _ordinal is open for writes; _sealed is the write floor the renderer
    // last stepped at.
    int64_t _ordinal = 0;
    int64_t _sealed = 0;
    Query _camera;
    Query _product;
    ovrig_camera_t _cameraState{};
    bool _hasCamera = false;
    // The last render mode set, to write again onto a reloaded stage.
    ovrig_render_mode_t _mode{};
    bool _hasMode = false;
    bool _cameraWorld = false;
    // Meshes that have been sent rig primvars.
    std::set<std::string> _shaded;
    Beside _ghosts;
    Beside _heat;
    std::map<std::pair<bool, std::vector<std::string>>, Query> _queries;
    std::map<uint32_t, std::vector<std::string>> _selection;
    std::deque<Pick> _pickQueue;
    std::map<uint32_t, PickResult> _pickResults;
    std::vector<std::string> _servedPaths;
    std::map<uint64_t, Mapping> _mappings;
    uint64_t _nextMapping = 1;
    void *_presentStream = nullptr;
    bool _keepCpuColor = true;
    bool _deviceColorHeld = false;
    DeviceColor _deviceColor;
    ovrtx_render_var_output_map_handle_t _deviceColorMap{};
    std::vector<uint8_t> _color;
    uint32_t _colorWidth = 0;
    uint32_t _colorHeight = 0;
};

} // namespace
#endif

bool
OvrtxAvailable()
{
#if defined(OVRIG_HAVE_OVRTX)
    // The SDK is linked. Whether a GPU and driver are present is known only
    // once the runtime starts, so create reports that.
    return true;
#else
    return false;
#endif
}

std::unique_ptr<Backend>
CreateOvrtx(const ovrig_render_desc_t &desc)
{
#if defined(OVRIG_HAVE_OVRTX)
    if (desc.native_window) {
        SetLastError("ovrtx backend: presenting to a window is not supported "
                     "yet; create it offscreen and use read_color");
        return nullptr;
    }
    auto backend = std::make_unique<OvrtxBackend>();
    if (backend->Open(desc) != OVRIG_OK) {
        return nullptr;
    }
    return backend;
#else
    (void)desc;
    SetLastError(
        "ovrtx backend: built without the ovrtx SDK (OVRIG_WITH_OVRTX)");
    return nullptr;
#endif
}

} // namespace ovrig::render
