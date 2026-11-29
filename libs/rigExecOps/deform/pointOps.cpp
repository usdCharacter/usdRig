#include "rigExecOps/deform/pointOps.h"

#include "rigExecOps/authoring.h"
#include "rigExecOps/deform/weightPacket.h"
#include "rigExecOps/fieldIo.h"
#include "rigExecOps/internalOps.h"
#include "rigExecOps/opIo.h"
#include "rigExecSchema/schemaNames.h"
#include "rigExecMath/meshConnectivity.h"
#include "rigExecMath/smoothKernel.h"
#include "rigExecMath/meshBoundsKernel.h"

#include <algorithm>
#include <array>
#include <iterator>
#include <vector>
#include <string>

namespace rigExecOps {

RIGEXEC_DEFINE_OP_HANDLE(Smooth)
RIGEXEC_DEFINE_OP_HANDLE(VolumeCorrect)
RIGEXEC_DEFINE_OP_HANDLE(MoverBlend)

RIGEXEC_DEFINE_PORT_HANDLE(MoverBlendCandidate)
RIGEXEC_DEFINE_PORT_HANDLE(MoverBlendPoints)
RIGEXEC_DEFINE_PORT_HANDLE(MoverBlendEnvelope)
RIGEXEC_DEFINE_PORT_HANDLE(MoverBlendEnabled)
RIGEXEC_DEFINE_PORT_HANDLE(MoverBlendDefaultWeight)
RIGEXEC_DEFINE_PORT_HANDLE(MoverBlendPacket)
RIGEXEC_DEFINE_PORT_HANDLE(MoverBlendOut)

RIGEXEC_DEFINE_PORT_HANDLE(SmoothPoints)
RIGEXEC_DEFINE_PORT_HANDLE(SmoothCounts)
RIGEXEC_DEFINE_PORT_HANDLE(SmoothIndices)
RIGEXEC_DEFINE_PORT_HANDLE(SmoothStrength)
RIGEXEC_DEFINE_PORT_HANDLE(SmoothEnvelope)
RIGEXEC_DEFINE_PORT_HANDLE(SmoothOut)
RIGEXEC_DEFINE_PORT_HANDLE(SmoothEnabled)
RIGEXEC_DEFINE_PORT_HANDLE(SmoothDefaultWeight)
RIGEXEC_DEFINE_PORT_HANDLE(SmoothPacket)

RIGEXEC_DEFINE_PORT_HANDLE(VolumeCorrectPoints)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeCorrectReference)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeCorrectStrength)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeCorrectEnvelope)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeCorrectOut)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeCorrectBase)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeCorrectEnabled)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeCorrectDefaultWeight)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeCorrectPacket)
RIGEXEC_DEFINE_PORT_HANDLE(VolumeCorrectWritten)

namespace {

using rigExec::RigExecOpIo;
using rigExec::RigExecPortHandle;
using rigExecStd::RigExecArray;
using rigExecStd::Vec3f;
using Points = RigExecArray<Vec3f>;
using namespace opIo;
using namespace fieldIo;

enum SmoothField : uint32_t { kSmoothWhole };

rigExec::RigExecRangePlan
SmoothPlan(const rigExec::RigExecOpBatch &batch, size_t k)
{
    return FlagAt(batch, kSmoothWhole, k) ? rigExec::RigExecRangePlan::Whole
                                          : rigExec::RigExecRangePlan::Ranges;
}

void
SmoothValues(const void *payload, rigExec::RigExecFieldValues &out)
{
    SetFlag(out, kSmoothWhole,
            static_cast<const SmoothPayload *>(payload)->whole);
}

const rigExec::RigExecFieldDesc kSmoothFields[] = {Flag("whole")};

float
StrengthOr1(const float *strength)
{
    return strength ? *strength : 1.0f;
}

/// A node's edge adjacency, rebuilt only when its topology or point count
/// moves; this frame's pass through and the weight at every point when a
/// default weight or a packet gives them, written by prepare.
struct SmoothState {
    rigExec::RigExecMeshAdjacency adjacency;
    bool pass = false;
    std::vector<float> dense;
    std::vector<int> counts;
    std::vector<int> indices;
    size_t pointCount = SIZE_MAX;
    /// Per range index: the range and the points it reads.
    std::vector<std::array<size_t, 4>> reads;
};

bool
SmoothValidate(const rigExec::RigExecOpCheck &check, std::string *error)
{
    const int envelopes = int(Fed(check, SmoothEnvelope())) +
                          int(Fed(check, SmoothDefaultWeight())) +
                          int(Fed(check, SmoothPacket()));
    if (envelopes > 1)
        return Fail(error, "Smooth",
                    "one of an envelope, a default weight and a weight "
                    "packet");
    return EnvelopeFits(check, SmoothPoints(), SmoothEnvelope(), "Smooth",
                        error);
}

bool
SmoothPrepare(const rigExec::RigExecOpBatch &batch, size_t k, size_t count,
              std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    if (!EnvelopeFits(*In<Points>(io, SmoothPoints()),
                      In<RigExecArray<float>>(io, SmoothEnvelope()), "Smooth",
                      error))
        return false;
    SmoothState &state =
        *static_cast<SmoothState *>(rigExec::RigExecBatchState(batch, k));
    const uint8_t *enabled = In<uint8_t>(io, SmoothEnabled());
    const float *weight = In<float>(io, SmoothDefaultWeight());
    const weightPacket::PointWeights *packet =
        In<weightPacket::PointWeights>(io, SmoothPacket());
    state.pass = enabled && !*enabled;
    state.dense.clear();
    if (weight && !state.pass && *weight != 1.0f) {
        if (!std::isfinite(*weight) || *weight < 0.0f || *weight > 1.0f)
            return Fail(error, "Smooth",
                        "a default weight is not finite or outside [0, 1]");
        state.dense.assign(count, *weight);
    }
    if (packet && !state.pass &&
        !rigExec::eval::EnvelopeIsFullStrength(
            weightPacket::PacketView(*packet)) &&
        !weightPacket::ResolvePacket(*packet, count, &state.dense))
        return Fail(error, "Smooth",
                    "the weight packet does not resolve over the points");
    const auto &counts = *In<RigExecArray<int>>(io, SmoothCounts());
    const auto &indices = *In<RigExecArray<int>>(io, SmoothIndices());
    if (state.pointCount == count &&
        std::equal(counts.begin(), counts.end(), state.counts.begin(),
                   state.counts.end()) &&
        std::equal(indices.begin(), indices.end(), state.indices.begin(),
                   state.indices.end()))
        return true;
    state.counts.assign(counts.begin(), counts.end());
    state.indices.assign(indices.begin(), indices.end());
    state.pointCount = count;
    state.reads.clear();
    // An adjacency that fails to build covers nothing, so the group kernel
    // passes the points through, as the whole kernel does.
    state.adjacency = rigExec::RigExecMeshAdjacency();
    rigExec::RigExecBuildMeshAdjacency(count, counts.Data(), counts.Size(),
                                       indices.Data(), indices.Size(),
                                       &state.adjacency);
    return true;
}

void
SmoothReads(const rigExec::RigExecOpBatch &batch, size_t k,
            const rigExec::RigExecOpRange &range, size_t *begin, size_t *end)
{
    SmoothState &state =
        *static_cast<SmoothState *>(rigExec::RigExecBatchState(batch, k));
    if (state.reads.size() <= range.index)
        state.reads.resize(range.index + 1, {SIZE_MAX, 0, 0, 0});
    std::array<size_t, 4> &memo = state.reads[range.index];
    if (memo[0] != range.begin || memo[1] != range.end) {
        size_t lo = range.begin, hi = range.end;
        if (!state.adjacency.Covers(range.count)) {
            lo = 0;
            hi = range.count;
        } else {
            for (size_t i = range.begin; i < range.end; ++i)
                for (const int n : state.adjacency.neighbors[i]) {
                    lo = std::min(lo, size_t(n));
                    hi = std::max(hi, size_t(n) + 1);
                }
        }
        memo = {range.begin, range.end, lo, hi};
    }
    *begin = memo[2];
    *end = memo[3];
}

bool
SmoothRange(const rigExec::RigExecOpBatch &batch, size_t k,
            const rigExec::RigExecOpRange &range, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const SmoothState &state =
        *static_cast<const SmoothState *>(rigExec::RigExecBatchState(batch, k));
    const rigExec::RigExecGroupPoints<Vec3f> groups =
        RangeGroups<Vec3f>(range, SmoothPoints());
    Vec3f *out = RangeOut<Vec3f>(io, range, SmoothOut());
    if (state.pass) {
        const Vec3f *in = groups.At(range.begin);
        std::copy(in, in + (range.end - range.begin), out);
        return true;
    }
    if (!rigExec::RigExecApplyLaplacianSmoothGroup(
            state.adjacency, StrengthOr1(In<float>(io, SmoothStrength())),
            range.count, groups, range.begin, range.end, out))
        return Fail(error, "Smooth", "topology addresses no point");
    BlendEnvelopeAt(groups.At(range.begin),
                    state.dense.empty()
                        ? RangeIn<float>(io, range, SmoothEnvelope())
                        : state.dense.data() + range.begin,
                    out, range.end - range.begin);
    return true;
}

/// This frame's pass through and the weight at every point when a default
/// weight or a packet gives them, written by prepare.
struct MoverBlendState {
    bool pass = false;
    std::vector<float> dense;
};

bool
MoverBlendValidate(const rigExec::RigExecOpCheck &check, std::string *error)
{
    const int envelopes = int(Fed(check, MoverBlendEnvelope())) +
                          int(Fed(check, MoverBlendDefaultWeight())) +
                          int(Fed(check, MoverBlendPacket()));
    if (envelopes > 1)
        return Fail(error, "MoverBlend",
                    "one of an envelope, a default weight and a weight "
                    "packet");
    if (!SameCount(CheckElements(check, MoverBlendCandidate()),
                   CheckElements(check, MoverBlendPoints())))
        return Fail(error, "MoverBlend",
                    "the candidate's length differs from the points");
    return EnvelopeFits(check, MoverBlendCandidate(), MoverBlendEnvelope(),
                        "MoverBlend", error);
}

bool
MoverBlendPrepare(const rigExec::RigExecOpBatch &batch, size_t k, size_t count,
                  std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    if (In<Points>(io, MoverBlendPoints())->Size() != count)
        return Fail(error, "MoverBlend",
                    "the candidate's length differs from the points");
    if (!EnvelopeFits(*In<Points>(io, MoverBlendCandidate()),
                      In<RigExecArray<float>>(io, MoverBlendEnvelope()),
                      "MoverBlend", error))
        return false;
    MoverBlendState &state =
        *static_cast<MoverBlendState *>(rigExec::RigExecBatchState(batch, k));
    const uint8_t *enabled = In<uint8_t>(io, MoverBlendEnabled());
    const float *weight = In<float>(io, MoverBlendDefaultWeight());
    const weightPacket::PointWeights *packet =
        In<weightPacket::PointWeights>(io, MoverBlendPacket());
    state.pass = enabled && !*enabled;
    state.dense.clear();
    if (weight && !state.pass && *weight != 1.0f) {
        if (!std::isfinite(*weight) || *weight < 0.0f || *weight > 1.0f)
            return Fail(error, "MoverBlend",
                        "a default weight is not finite or outside [0, 1]");
        state.dense.assign(count, *weight);
    }
    if (packet && !state.pass &&
        !rigExec::eval::EnvelopeIsFullStrength(
            weightPacket::PacketView(*packet)) &&
        !weightPacket::ResolvePacket(*packet, count, &state.dense))
        return Fail(error, "MoverBlend",
                    "the weight packet does not resolve over the points");
    return true;
}

bool
MoverBlendRange(const rigExec::RigExecOpBatch &batch, size_t k,
                const rigExec::RigExecOpRange &range, std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const MoverBlendState &state = *static_cast<const MoverBlendState *>(
        rigExec::RigExecBatchState(batch, k));
    const size_t n = range.end - range.begin;
    const Vec3f *in = RangeIn<Vec3f>(io, range, MoverBlendPoints());
    const Vec3f *candidate = RangeIn<Vec3f>(io, range, MoverBlendCandidate());
    Vec3f *out = RangeOut<Vec3f>(io, range, MoverBlendOut());
    if (state.pass) {
        std::copy(in, in + n, out);
        return true;
    }
    for (size_t i = 0; i < n; ++i)
        if (!std::isfinite(candidate[i][0]) ||
            !std::isfinite(candidate[i][1]) || !std::isfinite(candidate[i][2]))
            return Fail(error, "MoverBlend", "a candidate point is not finite");
    std::copy(candidate, candidate + n, out);
    BlendEnvelopeAt(in,
                    state.dense.empty()
                        ? RangeIn<float>(io, range, MoverBlendEnvelope())
                        : state.dense.data() + range.begin,
                    out, n);
    return true;
}

/// This frame's pass through, reference volume and weights, and the
/// points the kernel scales.
struct VolumeState {
    bool pass = false;
    double reference = 0.0;
    std::vector<float> dense;
    std::vector<Vec3f> points;
};

rigExec::RigExecRangePlan
VolumePlan(const rigExec::RigExecOpBatch &, size_t)
{
    // The scale is about the centroid of every point.
    return rigExec::RigExecRangePlan::Whole;
}

bool
VolumeValidate(const rigExec::RigExecOpCheck &check, std::string *error)
{
    if (Fed(check, VolumeCorrectReference()) == Fed(check, VolumeCorrectBase()))
        return Fail(error, "VolumeCorrect",
                    "one of a reference volume and base points");
    const int envelopes = int(Fed(check, VolumeCorrectEnvelope())) +
                          int(Fed(check, VolumeCorrectDefaultWeight())) +
                          int(Fed(check, VolumeCorrectPacket()));
    if (envelopes > 1)
        return Fail(error, "VolumeCorrect",
                    "one of an envelope, a default weight and a weight "
                    "packet");
    return EnvelopeFits(check, VolumeCorrectPoints(), VolumeCorrectEnvelope(),
                        "VolumeCorrect", error);
}

bool
VolumePrepare(const rigExec::RigExecOpBatch &batch, size_t k, size_t count,
              std::string *error)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    VolumeState &state =
        *static_cast<VolumeState *>(rigExec::RigExecBatchState(batch, k));
    const uint8_t *enabled = In<uint8_t>(io, VolumeCorrectEnabled());
    state.pass = enabled && !*enabled;
    state.dense.clear();
    if (state.pass)
        return true;
    if (!EnvelopeFits(*In<Points>(io, VolumeCorrectPoints()),
                      In<RigExecArray<float>>(io, VolumeCorrectEnvelope()),
                      "VolumeCorrect", error))
        return false;
    const Points *base = In<Points>(io, VolumeCorrectBase());
    state.reference =
        base ? rigExec::RigExecBoundVolumeKernel(base->Data(), base->Size())
             : *In<double>(io, VolumeCorrectReference());
    const char *why = "";
    if (!weightPacket::ResolveMemberWeights(
            In<float>(io, VolumeCorrectDefaultWeight()),
            In<weightPacket::PointWeights>(io, VolumeCorrectPacket()),
            In<RigExecArray<int32_t>>(io, VolumeCorrectWritten()), count,
            &state.dense, &why))
        return Fail(error, "VolumeCorrect", why);
    return true;
}

bool
VolumeRange(const rigExec::RigExecOpBatch &batch, size_t k,
            const rigExec::RigExecOpRange &range, std::string *)
{
    const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    VolumeState &state =
        *static_cast<VolumeState *>(rigExec::RigExecBatchState(batch, k));
    const Vec3f *from = RangeIn<Vec3f>(io, range, VolumeCorrectPoints());
    Vec3f *out = RangeOut<Vec3f>(io, range, VolumeCorrectOut());
    const size_t n = range.end - range.begin;
    if (state.pass || !n) {
        std::copy(from, from + n, out);
        return true;
    }
    state.points.assign(from, from + n);
    rigExec::RigExecApplyVolumeCorrectKernel(
        &state.points, state.reference,
        StrengthOr1(In<float>(io, VolumeCorrectStrength())));
    std::copy(state.points.begin(), state.points.end(), out);
    BlendEnvelopeAt(from,
                    state.dense.empty()
                        ? RangeIn<float>(io, range, VolumeCorrectEnvelope())
                        : state.dense.data() + range.begin,
                    out, n);
    return true;
}

rigExec::RigExecOpDesc
PointDesc(const char *name, const rigExec::RigExecPortDesc *ports,
          size_t portCount, rigExec::RigExecOpBatchFn runBatch,
          uint32_t capabilities)
{
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = name;
    d.ports = ports;
    d.portCount = portCount;
    d.runBatch = runBatch;
    d.capabilities = rigExec::kRigExecOpBakeable |
                     rigExec::kRigExecOpFreezable |
                     rigExec::kRigExecOpFromLeaves | capabilities;
    return d;
}

} // namespace

namespace {

using rigExec::kRigExecPortInput;
using rigExec::kRigExecPortOptional;
using rigExec::kRigExecPortOutput;
constexpr uint32_t kOptional = kRigExecPortInput | kRigExecPortOptional;

const rigExec::RigExecSchemaPlugInfo kSmoothPlugInfo[] = {
    {authoring::kNodeGraphIcon, "icons/smooth_mover.png"}};
const rigExec::RigExecSchemaInfo kSmoothSchema{
    rigExec::SchemaTypeName::RigExecSmoothMover,
    R"(Moves exactly one exact native UsdGeomPointBased points property through
one iteration of uniform-weight Laplacian smoothing with fixed edge
adjacency taken from the destination's standard topology. The common
MoverAPI envelope blends the full Laplacian step over the incoming
points; an authored inputs:strength is a compile error.)",
    authoring::kTyped,
    rigExec::RigExecSchemaMode::Generated,
    "SmoothMover",
    kSmoothPlugInfo,
    1};

const rigExec::RigExecSchemaPlugInfo kVolumePlugInfo[] = {
    {authoring::kNodeGraphIcon, "icons/volume_correct_mover.png"}};
const rigExec::RigExecSchemaInfo kVolumeSchema{
    rigExec::SchemaTypeName::RigExecVolumeCorrectMover,
    R"(Moves exactly one exact native UsdGeomPointBased points property by
uniform centroid scaling toward the axis-aligned bound volume of the
target's authored base points. The common MoverAPI envelope blends full
bound-volume restoration over the incoming points; an authored
inputs:strength is a compile error.)",
    authoring::kTyped,
    rigExec::RigExecSchemaMode::Generated,
    "VolumeCorrectMover",
    kVolumePlugInfo,
    1};

const rigExec::RigExecPortDesc kSmoothPorts[] = {
    {&SmoothPoints(), &rigExecStd::Vec3fArray(),
     kRigExecPortInput | rigExec::kRigExecPortNeighbourhood, "points"},
    {&SmoothCounts(), &rigExecStd::IntArray(), kRigExecPortInput,
     "faceVertexCounts"},
    {&SmoothIndices(), &rigExecStd::IntArray(), kRigExecPortInput,
     "faceVertexIndices"},
    {&SmoothStrength(), &rigExecStd::FloatType(), kOptional, "strength"},
    {&SmoothEnvelope(), &rigExecStd::FloatArray(),
     kOptional | rigExec::kRigExecPortPointwise, "envelope"},
    {&SmoothOut(), &rigExecStd::Vec3fArray(),
     kRigExecPortOutput | rigExec::kRigExecPortPointwise, "out",
     rigExec::RigExecOutputBound::Input, &SmoothPoints()},
    {&SmoothEnabled(), &rigExecStd::BoolType(), kOptional, "enabled"},
    {&SmoothDefaultWeight(), &rigExecStd::FloatType(), kOptional,
     "defaultWeight"},
    {&SmoothPacket(), &rigExecRig::PointWeightsType(), kOptional, "packet"},
};

const rigExec::RigExecPortDesc kMoverBlendPorts[] = {
    {&MoverBlendCandidate(), &rigExecStd::Vec3fArray(),
     kRigExecPortInput | rigExec::kRigExecPortPointwise, "candidate"},
    {&MoverBlendPoints(), &rigExecStd::Vec3fArray(),
     kRigExecPortInput | rigExec::kRigExecPortPointwise, "points"},
    {&MoverBlendEnvelope(), &rigExecStd::FloatArray(),
     kOptional | rigExec::kRigExecPortPointwise, "envelope"},
    {&MoverBlendEnabled(), &rigExecStd::BoolType(), kOptional, "enabled"},
    {&MoverBlendDefaultWeight(), &rigExecStd::FloatType(), kOptional,
     "defaultWeight"},
    {&MoverBlendPacket(), &rigExecRig::PointWeightsType(), kOptional, "packet"},
    {&MoverBlendOut(), &rigExecStd::Vec3fArray(),
     kRigExecPortOutput | rigExec::kRigExecPortPointwise, "out",
     rigExec::RigExecOutputBound::Input, &MoverBlendCandidate()},
};

const rigExec::RigExecPortDesc kVolumePorts[] = {
    {&VolumeCorrectPoints(), &rigExecStd::Vec3fArray(),
     kRigExecPortInput | rigExec::kRigExecPortPointwise, "points"},
    {&VolumeCorrectReference(), &rigExecStd::DoubleType(), kOptional,
     "referenceVolume"},
    {&VolumeCorrectStrength(), &rigExecStd::FloatType(), kOptional, "strength"},
    {&VolumeCorrectEnvelope(), &rigExecStd::FloatArray(),
     kOptional | rigExec::kRigExecPortPointwise, "envelope"},
    {&VolumeCorrectOut(), &rigExecStd::Vec3fArray(),
     kRigExecPortOutput | rigExec::kRigExecPortPointwise, "out",
     rigExec::RigExecOutputBound::Input, &VolumeCorrectPoints()},
    {&VolumeCorrectBase(), &rigExecStd::Vec3fArray(), kOptional, "base"},
    {&VolumeCorrectEnabled(), &rigExecStd::BoolType(), kOptional, "enabled"},
    {&VolumeCorrectDefaultWeight(), &rigExecStd::FloatType(), kOptional,
     "defaultWeight"},
    {&VolumeCorrectPacket(), &rigExecRig::PointWeightsType(), kOptional,
     "packet"},
    {&VolumeCorrectWritten(), &rigExecStd::IntArray(), kOptional, "written"},
};

const rigExec::RigExecOpDesc kSmoothDesc = [] {
    rigExec::RigExecOpDesc d =
        PointDesc("Smooth", kSmoothPorts, std::size(kSmoothPorts), nullptr,
                  rigExec::kRigExecOpSeparateBlend | rigExec::kRigExecOpRanged |
                      rigExec::kRigExecOpGate);
    d.validate = &SmoothValidate;
    d.schema = &kSmoothSchema;
    d.range.prepare = &SmoothPrepare;
    d.range.run = &SmoothRange;
    d.range.reads = &SmoothReads;
    d.range.plan = &SmoothPlan;
    d.state = StateOf<SmoothState>();
    d.payloadFields = kSmoothFields;
    d.payloadFieldCount = std::size(kSmoothFields);
    d.payloadVersion = 1;
    d.payloadValues = &SmoothValues;
    return d;
}();

const rigExec::RigExecOpDesc kMoverBlendDesc = [] {
    rigExec::RigExecOpDesc d = PointDesc(
        "MoverBlend", kMoverBlendPorts, std::size(kMoverBlendPorts), nullptr,
        rigExec::kRigExecOpSeparateBlend | rigExec::kRigExecOpRanged);
    d.validate = &MoverBlendValidate;
    d.schema = &internalOps::kMoverBlend;
    d.range.prepare = &MoverBlendPrepare;
    d.range.run = &MoverBlendRange;
    d.state = StateOf<MoverBlendState>();
    return d;
}();

const rigExec::RigExecOpDesc kVolumeDesc = [] {
    rigExec::RigExecOpDesc d = PointDesc(
        "VolumeCorrect", kVolumePorts, std::size(kVolumePorts), nullptr,
        rigExec::kRigExecOpSeparateBlend | rigExec::kRigExecOpRanged);
    d.validate = &VolumeValidate;
    d.schema = &kVolumeSchema;
    d.range.prepare = &VolumePrepare;
    d.range.run = &VolumeRange;
    d.range.plan = &VolumePlan;
    d.state = StateOf<VolumeState>();
    return d;
}();

} // namespace

void
RegisterPointOps(rigExec::RigExecOpRegistrar &registrar)
{
    registrar.Add(Smooth(), kSmoothDesc);
    registrar.Add(VolumeCorrect(), kVolumeDesc);
    registrar.Add(MoverBlend(), kMoverBlendDesc);
}

} // namespace rigExecOps
