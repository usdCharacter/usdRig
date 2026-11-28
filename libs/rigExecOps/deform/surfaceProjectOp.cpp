#include "rigExecOps/deform/surfaceProjectOp.h"

#include "rigExecMath/surfaceProjectKernel.h"
#include "rigExecOps/deform/weightPacket.h"
#include "rigExecOps/fieldIo.h"
#include "rigExecOps/opIo.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

namespace rigExecOps {

RIGEXEC_DEFINE_OP_HANDLE(SurfaceProject)

RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectPoints)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectSurface)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectCounts)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectIndices)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectStrength)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectTargetToSurface)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectSurfaceToTarget)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectSurfaceToMetric)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectEnvelope)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectOut)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectEnabled)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectDefaultWeight)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectPacket)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectMode)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectOffset)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectMask)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectTriangles)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectSurfaceMatrix)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectTargetMatrix)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectPointSpace)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectSurfaceFrame)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectTargetFrame)

namespace {

using namespace opIo;
using namespace fieldIo;
using rigExecStd::Mat4d;
using rigExecStd::RigExecArray;
using rigExecStd::Vec3f;
using Ints = RigExecArray<int>;

enum SurfaceProjectField : uint32_t {
    kMode,
    kOffset,
    kMaskCount,
    kMask,
    kTriangleCount,
    kTriangles,
};

/// Instance \p k's settings.
rigExec::RigExecSurfaceSnapSettingsView
SettingsAt(const rigExec::RigExecOpBatch &batch, size_t k)
{
    rigExec::RigExecSurfaceSnapSettingsView s;
    s.mode = EnumAt<rigExec::RigExecSurfaceSnapMode>(batch, kMode, k);
    s.offset = ValueAt<float>(batch, kOffset, k);
    const auto mask = ListAt<float>(batch, kMask, k);
    s.mask = {mask.data, mask.Size()};
    const auto triangles = ListAt<int32_t>(batch, kTriangles, k);
    s.triangles = {triangles.data, triangles.Size()};
    return s;
}

/// A surface's snap triangulation, from its faces or authored triangles,
/// and what it was built from.
struct SnapTriangles {
    size_t surfacePoints = 0;
    std::vector<int> counts, indices, authored;
    bool valid = false;
    std::vector<int> triangles;
};

/// A node's snap triangulation and the buffers the snap kernel refills;
/// this frame's pass through, settings, maps and the weight at every point
/// when a default weight or a packet gives them, written by prepare.
struct SurfaceProjectState {
    std::shared_ptr<const SnapTriangles> snap;
    rigExec::RigExecSurfaceSnapScratch<Vec3f> scratch;
    bool pass = false;
    bool legacy = false;
    rigExec::RigExecSurfaceSnapSettingsView settings;
    std::vector<float> mask;
    std::vector<int> triangles;
    Mat4d toSurface = Mat4d(1.0), toTarget = Mat4d(1.0), toMetric = Mat4d(1.0);
    std::vector<float> dense;
    std::vector<Vec3f> points;
};

/// The triangulation of \p surfacePoints points by these faces or
/// triangles, rebuilt only when one of them moves. Null when the faces do
/// not triangulate.
const std::vector<int> *
TrianglesOf(SurfaceProjectState &state, size_t surfacePoints,
            const Ints &counts, const Ints &indices,
            const rigExec::RigExecSurfaceSnapSettingsView &settings)
{
    const auto same = [](const std::vector<int> &held, const int *data,
                         size_t size) {
        return held.size() == size &&
               std::equal(data, data + size, held.begin());
    };
    const SnapTriangles *snap = state.snap.get();
    if (!snap || snap->surfacePoints != surfacePoints ||
        !same(snap->counts, counts.Data(), counts.Size()) ||
        !same(snap->indices, indices.Data(), indices.Size()) ||
        !same(snap->authored, settings.triangles.data(),
              settings.triangles.size())) {
        auto built = std::make_shared<SnapTriangles>();
        built->surfacePoints = surfacePoints;
        built->counts = ToVector(counts);
        built->indices = ToVector(indices);
        built->authored.assign(settings.triangles.begin(),
                               settings.triangles.end());
        built->valid = rigExec::RigExecBuildSurfaceSnapTriangles(
            surfacePoints, built->counts, built->indices, built->authored,
            &built->triangles);
        state.snap = std::move(built);
        snap = state.snap.get();
    }
    return snap->valid ? &snap->triangles : nullptr;
}

/// This frame's settings and maps: the payload's, each overridden by the
/// input that feeds it; maps from the surface and target matrices, carried
/// by their frames, when SurfaceMatrix is fed.
bool
ResolveSettings(const rigExec::RigExecOpBatch &batch, size_t k,
                const rigExec::RigExecOpIo &io, SurfaceProjectState *state,
                std::string *error)
{
    rigExec::RigExecSurfaceSnapSettingsView &s = state->settings;
    s = SettingsAt(batch, k);
    if (const int32_t *mode = In<int32_t>(io, SurfaceProjectMode())) {
        if (*mode < 0 ||
            *mode > int32_t(rigExec::RigExecSurfaceSnapMode::OutsideSurface))
            return Fail(error, "SurfaceProject", "the snap mode names no mode");
        s.mode = rigExec::RigExecSurfaceSnapMode(*mode);
    }
    if (const float *offset = In<float>(io, SurfaceProjectOffset()))
        s.offset = *offset;
    if (const auto *mask = In<RigExecArray<float>>(io, SurfaceProjectMask())) {
        state->mask = ToVector(*mask);
        s.mask = {state->mask.data(), state->mask.size()};
    }
    if (const auto *triangles = In<Ints>(io, SurfaceProjectTriangles())) {
        state->triangles = ToVector(*triangles);
        s.triangles = {state->triangles.data(), state->triangles.size()};
    }
    const Mat4d identity(1.0);
    const Mat4d *surfaceMatrix = In<Mat4d>(io, SurfaceProjectSurfaceMatrix());
    if (!surfaceMatrix) {
        state->toSurface = InOr(io, SurfaceProjectTargetToSurface(), identity);
        state->toTarget = InOr(io, SurfaceProjectSurfaceToTarget(), identity);
        state->toMetric = InOr(io, SurfaceProjectSurfaceToMetric(), identity);
        return true;
    }
    Mat4d surface = *surfaceMatrix;
    Mat4d target = InOr(io, SurfaceProjectTargetMatrix(), identity);
    const Mat4d *surfaceFrame = In<Mat4d>(io, SurfaceProjectSurfaceFrame());
    const Mat4d *targetFrame = In<Mat4d>(io, SurfaceProjectTargetFrame());
    const int32_t *space = In<int32_t>(io, SurfaceProjectPointSpace());
    bool usable = rigExec::RigExecSurfaceSnapValidMatrix(surface) &&
                  rigExec::RigExecSurfaceSnapValidMatrix(target) &&
                  !surfaceFrame == !targetFrame && space &&
                  (*space == 0 || *space == 1);
    if (usable && surfaceFrame) {
        surface *= *surfaceFrame;
        target *= *targetFrame;
        usable = rigExec::RigExecSurfaceSnapCanonicalComputedMatrix(&surface) &&
                 rigExec::RigExecSurfaceSnapCanonicalComputedMatrix(&target);
    }
    if (!usable)
        return Fail(error, "SurfaceProject",
                    "the surface's, the target's or the point space is "
                    "unusable");
    state->toMetric = identity;
    if (*space == 0) {
        state->toSurface =
            target * rigExec::RigExecSurfaceSnapAffineInverse(surface);
        state->toTarget =
            surface * rigExec::RigExecSurfaceSnapAffineInverse(target);
    } else {
        state->toSurface = rigExec::RigExecSurfaceSnapAffineInverse(surface);
        state->toMetric = rigExec::RigExecSurfaceSnapAffineInverse(surface);
        state->toTarget = surface;
    }
    return true;
}

bool
Prepare(const rigExec::RigExecOpBatch &batch, size_t k, size_t count,
        std::string *error)
{
    const rigExec::RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    SurfaceProjectState &state = *static_cast<SurfaceProjectState *>(
        rigExec::RigExecBatchState(batch, k));
    const uint8_t *enabled = In<uint8_t>(io, SurfaceProjectEnabled());
    state.pass = enabled && !*enabled;
    state.dense.clear();
    if (state.pass)
        return true;
    const Envelope *envelope = In<Envelope>(io, SurfaceProjectEnvelope());
    if (envelope && envelope->Size() != count)
        return Fail(error, "SurfaceProject",
                    "envelope length differs from the points");
    if (!ResolveSettings(batch, k, io, &state, error))
        return false;
    const rigExec::RigExecSurfaceSnapSettingsView &s = state.settings;
    const Points &surface = *In<Points>(io, SurfaceProjectSurface());
    const Ints &counts = *In<Ints>(io, SurfaceProjectCounts());
    if (surface.Size() == 0 || (counts.Size() == 0 && s.triangles.empty()) ||
        !std::isfinite(s.offset) || (!s.mask.empty() && s.mask.size() != count))
        return Fail(error, "SurfaceProject",
                    "needs a surface, its faces or triangles, a finite offset "
                    "and a mask over the points");
    state.legacy = rigExec::RigExecSurfaceSnapIsLegacy(
        s, state.toSurface, state.toTarget, state.toMetric);
    if (!state.legacy &&
        !TrianglesOf(state, surface.Size(), counts,
                     *In<Ints>(io, SurfaceProjectIndices()), s))
        return Fail(error, "SurfaceProject", "the faces do not triangulate");
    const float *weight = In<float>(io, SurfaceProjectDefaultWeight());
    const weightPacket::PointWeights *packet =
        In<weightPacket::PointWeights>(io, SurfaceProjectPacket());
    if (weight && *weight != 1.0f) {
        if (!std::isfinite(*weight) || *weight < 0.0f || *weight > 1.0f)
            return Fail(error, "SurfaceProject",
                        "a default weight is not finite or outside [0, 1]");
        state.dense.assign(count, *weight);
    }
    if (packet &&
        !rigExec::eval::EnvelopeIsFullStrength(
            weightPacket::PacketView(*packet)) &&
        !weightPacket::ResolvePacket(*packet, count, &state.dense))
        return Fail(error, "SurfaceProject",
                    "the weight packet does not resolve over the points");
    return true;
}

/// The whole projection: every point reads the one surface.
rigExec::RigExecRangePlan
Plan(const rigExec::RigExecOpBatch &, size_t)
{
    return rigExec::RigExecRangePlan::Whole;
}

bool
ProjectRange(const rigExec::RigExecOpBatch &batch, size_t k,
             const rigExec::RigExecOpRange &range, std::string *error)
{
    const rigExec::RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    SurfaceProjectState &state = *static_cast<SurfaceProjectState *>(
        rigExec::RigExecBatchState(batch, k));
    const size_t n = range.end - range.begin;
    const Vec3f *from = RangeIn<Vec3f>(io, range, SurfaceProjectPoints());
    Vec3f *out = RangeOut<Vec3f>(io, range, SurfaceProjectOut());
    if (state.pass) {
        std::copy(from, from + n, out);
        return true;
    }
    if (range.begin != 0 || range.end != range.count)
        return Fail(error, "SurfaceProject", "projects the whole points");
    const Points &surface = *In<Points>(io, SurfaceProjectSurface());
    const Ints &counts = *In<Ints>(io, SurfaceProjectCounts());
    const Ints &indices = *In<Ints>(io, SurfaceProjectIndices());
    state.points.assign(from, from + n);
    if (state.legacy) {
        rigExec::RigExecApplySurfaceProjectKernel(
            &state.points, surface.Data(), surface.Size(), counts.Data(),
            counts.Size(), indices.Data(), indices.Size(),
            InOr(io, SurfaceProjectStrength(), 1.0f));
    } else if (!rigExec::RigExecApplySurfaceSnapKernel<Vec3f,
                                                       rigExecStd::Vec3d>(
                   &state.points, ToVector(surface), {}, {}, state.settings,
                   state.toSurface, state.toTarget, state.toMetric,
                   &state.snap->triangles, nullptr, &state.scratch)) {
        return Fail(error, "SurfaceProject",
                    "unusable surface, settings or spaces");
    }
    std::copy(state.points.begin(), state.points.end(), out);
    BlendEnvelopeAt(from,
                    state.dense.empty()
                        ? RangeIn<float>(io, range, SurfaceProjectEnvelope())
                        : state.dense.data(),
                    out, n);
    return true;
}

bool
Check(const rigExec::RigExecOpCheck &check, std::string *error)
{
    const int envelopes = int(Fed(check, SurfaceProjectEnvelope())) +
                          int(Fed(check, SurfaceProjectDefaultWeight())) +
                          int(Fed(check, SurfaceProjectPacket()));
    if (envelopes > 1)
        return Fail(error, "SurfaceProject",
                    "one of an envelope, a default weight and a weight "
                    "packet");
    return EnvelopeFits(check, SurfaceProjectPoints(), SurfaceProjectEnvelope(),
                        "SurfaceProject", error);
}

void
Values(const void *payload, rigExec::RigExecFieldValues &out)
{
    const rigExec::RigExecSurfaceSnapSettings &s =
        static_cast<const SurfaceProjectPayload *>(payload)->settings;
    SetEnum(out, kMode, s.mode);
    out.Set(kOffset, s.offset);
    SetList(out, kMaskCount, s.mask);
    SetList(out, kTriangleCount, s.triangles);
}

const rigExec::RigExecFieldDesc kFields[] = {
    Enum("mode", rigExec::RigExecSurfaceSnapMode::OutsideSurface),
    Value("offset", rigExecStd::FloatType()),
    Count("maskCount"),
    Items("mask", rigExecStd::FloatType(), kMaskCount),
    Count("triangleCount"),
    Items("triangles", rigExecStd::IntType(), kTriangleCount),
};

} // namespace

namespace {

using rigExec::kRigExecPortInput;
using rigExec::kRigExecPortOptional;
using rigExec::kRigExecPortOutput;
constexpr uint32_t kOptional = kRigExecPortInput | kRigExecPortOptional;

const rigExec::RigExecPortDesc kPorts[] = {
    {&SurfaceProjectPoints(), &rigExecStd::Vec3fArray(),
     kRigExecPortInput | rigExec::kRigExecPortPointwise, "points"},
    {&SurfaceProjectSurface(), &rigExecStd::Vec3fArray(), kRigExecPortInput,
     "surface"},
    {&SurfaceProjectCounts(), &rigExecStd::IntArray(), kRigExecPortInput,
     "faceVertexCounts"},
    {&SurfaceProjectIndices(), &rigExecStd::IntArray(), kRigExecPortInput,
     "faceVertexIndices"},
    {&SurfaceProjectStrength(), &rigExecStd::FloatType(), kOptional,
     "strength"},
    {&SurfaceProjectTargetToSurface(), &rigExecStd::Mat4dType(), kOptional,
     "targetToSurface"},
    {&SurfaceProjectSurfaceToTarget(), &rigExecStd::Mat4dType(), kOptional,
     "surfaceToTarget"},
    {&SurfaceProjectSurfaceToMetric(), &rigExecStd::Mat4dType(), kOptional,
     "surfaceToMetric"},
    {&SurfaceProjectEnvelope(), &rigExecStd::FloatArray(),
     kOptional | rigExec::kRigExecPortPointwise, "envelope"},
    {&SurfaceProjectOut(), &rigExecStd::Vec3fArray(),
     kRigExecPortOutput | rigExec::kRigExecPortPointwise, "out",
     rigExec::RigExecOutputBound::Input, &SurfaceProjectPoints()},
    {&SurfaceProjectEnabled(), &rigExecStd::BoolType(), kOptional, "enabled"},
    {&SurfaceProjectDefaultWeight(), &rigExecStd::FloatType(), kOptional,
     "defaultWeight"},
    {&SurfaceProjectPacket(), &rigExecRig::PointWeightsType(), kOptional,
     "packet"},
    {&SurfaceProjectMode(), &rigExecStd::IntType(), kOptional, "mode"},
    {&SurfaceProjectOffset(), &rigExecStd::FloatType(), kOptional, "offset"},
    {&SurfaceProjectMask(), &rigExecStd::FloatArray(), kOptional, "mask"},
    {&SurfaceProjectTriangles(), &rigExecStd::IntArray(), kOptional,
     "triangles"},
    {&SurfaceProjectSurfaceMatrix(), &rigExecStd::Mat4dType(), kOptional,
     "surfaceMatrix"},
    {&SurfaceProjectTargetMatrix(), &rigExecStd::Mat4dType(), kOptional,
     "targetMatrix"},
    {&SurfaceProjectPointSpace(), &rigExecStd::IntType(), kOptional,
     "pointSpace"},
    {&SurfaceProjectSurfaceFrame(), &rigExecStd::Mat4dType(), kOptional,
     "surfaceFrame"},
    {&SurfaceProjectTargetFrame(), &rigExecStd::Mat4dType(), kOptional,
     "targetFrame"},
};

const rigExec::RigExecOpDesc kDesc = [] {
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = "SurfaceProject";
    d.ports = kPorts;
    d.portCount = std::size(kPorts);
    d.validate = &Check;
    d.range.plan = &Plan;
    d.range.prepare = &Prepare;
    d.range.run = &ProjectRange;
    d.capabilities = rigExec::kRigExecOpBakeable |
                     rigExec::kRigExecOpFreezable |
                     rigExec::kRigExecOpSeparateBlend |
                     rigExec::kRigExecOpRanged | rigExec::kRigExecOpFromLeaves;
    d.payloadFields = kFields;
    d.payloadFieldCount = std::size(kFields);
    d.payloadVersion = 1;
    d.payloadValues = &Values;
    d.state = StateOf<SurfaceProjectState>();
    return d;
}();

} // namespace

void
RegisterSurfaceProjectOps(rigExec::RigExecOpRegistrar &registrar)
{
    registrar.Add(SurfaceProject(), kDesc);
}

} // namespace rigExecOps
