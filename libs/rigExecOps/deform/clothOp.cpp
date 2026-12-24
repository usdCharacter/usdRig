#include "rigExecOps/deform/clothOp.h"

#include "rigExecGraph/windowHistory.h"
#include "rigExecOps/opIo.h"
#include "rigExecOps/payloadIo.h"
#include "rigExecOps/authoring.h"
#include "rigExecSchema/schemaNames.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

namespace rigExecOps {

RIGEXEC_DEFINE_OP_HANDLE(Cloth)

RIGEXEC_DEFINE_PORT_HANDLE(ClothPoints)
RIGEXEC_DEFINE_PORT_HANDLE(ClothStretchCompliance)
RIGEXEC_DEFINE_PORT_HANDLE(ClothBendCompliance)
RIGEXEC_DEFINE_PORT_HANDLE(ClothGravity)
RIGEXEC_DEFINE_PORT_HANDLE(ClothDamping)
RIGEXEC_DEFINE_PORT_HANDLE(ClothAttract)
RIGEXEC_DEFINE_PORT_HANDLE(ClothThickness)
RIGEXEC_DEFINE_PORT_HANDLE(ClothCollisionDepth)
RIGEXEC_DEFINE_PORT_HANDLE(ClothFriction)
RIGEXEC_DEFINE_PORT_HANDLE(ClothColliders)
RIGEXEC_DEFINE_PORT_HANDLE(ClothOut)
RIGEXEC_DEFINE_PORT_HANDLE(ClothEnabled)

namespace {

using namespace opIo;
using rigExec::RigExecClothPrepared;
using rigExec::RigExecWindowPacket;
using rigExec::RigExecWindowPacketPtr;
using rigExecStd::Vec3f;

constexpr char kPointCount[] = "its points differ from its compiled rig's";
constexpr char kColliderCount[] =
    "its collider points differ from its compiled rig's";
constexpr char kUnusable[] = "its compiled rig is unusable";

/// A node's prepared compiled rig, built on its first solve from the
/// payload, which does not change for the node's life, and the states its
/// solves passed.
struct ClothState {
    std::shared_ptr<const RigExecClothPrepared> prepared;
    rigExec::RigExecClothCarry carry;
    bool unusable = false;
};

const RigExecClothPrepared *
PreparedOf(const ClothPayload &p, ClothState &state)
{
    if (!state.prepared && !state.unusable) {
        auto prepared = std::make_shared<RigExecClothPrepared>();
        if (rigExec::RigExecPrepareCloth(p.compiledRig, prepared.get(),
                                         nullptr))
            state.prepared = std::move(prepared);
        else
            state.unusable = true;
    }
    return state.prepared.get();
}

size_t
ColliderPoints(const ClothPayload &p)
{
    size_t total = 0;
    for (const auto &collider : p.compiledRig.colliders)
        total += collider.pointCount;
    return total;
}

float
FloatIn(const rigExec::RigExecOpIo &io, const rigExec::RigExecPortHandle &port)
{
    return *In<float>(io, port);
}

/// This tick's packet: the entering points, the collider points and the
/// parameters in packet order. Null where the colliders do not match.
RigExecWindowPacketPtr
Capture(const rigExec::RigExecOpIo &io, const ClothPayload &p,
        const std::vector<Vec3f> &points)
{
    const Vec3f gravity = *In<Vec3f>(io, ClothGravity());
    const float parameters[rigExec::RigExecClothParameterCount] = {
        FloatIn(io, ClothStretchCompliance()),
        FloatIn(io, ClothBendCompliance()),
        gravity[0],
        gravity[1],
        gravity[2],
        FloatIn(io, ClothDamping()),
        FloatIn(io, ClothAttract()),
        FloatIn(io, ClothThickness()),
        FloatIn(io, ClothCollisionDepth()),
        FloatIn(io, ClothFriction())};
    const Points *joined = In<Points>(io, ClothColliders());
    const size_t colliders = p.compiledRig.colliders.size();
    if ((joined ? joined->Size() : 0) != ColliderPoints(p))
        return nullptr;
    std::vector<const float *> colliderPoints(colliders);
    std::vector<size_t> colliderCounts(colliders);
    size_t at = 0;
    for (size_t k = 0; k < colliders; ++k) {
        colliderPoints[k] =
            reinterpret_cast<const float *>(joined->Data() + at);
        colliderCounts[k] = p.compiledRig.colliders[k].pointCount;
        at += colliderCounts[k];
    }
    auto packet = std::make_shared<RigExecWindowPacket>();
    rigExec::RigExecClothCapturePacket(
        reinterpret_cast<const float *>(points.data()), points.size(),
        colliderPoints.data(), colliderCounts.data(), colliders, parameters,
        packet.get());
    return packet;
}

bool
RunRange(const rigExec::RigExecOpBatch &batch, size_t k,
         const rigExec::RigExecOpRange &range, std::string *error)
{
    const rigExec::RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const ClothPayload &p = *static_cast<const ClothPayload *>(
        rigExec::RigExecBatchPayload(batch, k));
    if (!io.window)
        return Fail(error, "Cloth", "runs only with a window");
    const rigExec::RigExecWindowRun &window = *io.window;
    std::vector<Vec3f> points;
    GatherWhole(io, range, ClothPoints(), &points);
    const auto passThrough = [&] {
        std::copy(points.begin() + std::ptrdiff_t(range.begin),
                  points.begin() + std::ptrdiff_t(range.end),
                  RangeOut<Vec3f>(io, range, ClothOut()));
        return true;
    };
    const uint8_t *enabled = In<uint8_t>(io, ClothEnabled());
    if (enabled && !*enabled) {
        if (window.capture)
            window.capture->reset();
        return passThrough();
    }
    // Shares the packets it solves over: the capture slot keeps the packet it
    // holds when the two are equal, and the node's kept states name theirs.
    rigExec::RigExecWindowRing ticks;
    if (window.solveTicks) {
        ticks = *window.solveTicks;
        if (ticks.empty() || !ticks.back())
            return Fail(error, "Cloth", "the deferred solve holds no tick");
    } else {
        const RigExecWindowPacketPtr captured = Capture(io, p, points);
        if (window.capture &&
            !rigExec::RigExecWindowPacketsEqual(*window.capture, captured))
            *window.capture = captured;
        if (window.captureOnly)
            return passThrough();
        if (!captured)
            return Fail(error, "Cloth", kColliderCount);
        if (window.ring) {
            size_t begin = window.ring->size();
            while (begin > 0 && (*window.ring)[begin - 1])
                --begin;
            ticks.assign(window.ring->begin() + std::ptrdiff_t(begin),
                         window.ring->end());
        }
        ticks.push_back(captured);
        if (window.deferred) {
            // The solve waits for the publication boundary; the points pass
            // through until then.
            *window.deferred = std::move(ticks);
            return passThrough();
        }
    }
    ClothState &state =
        *static_cast<ClothState *>(rigExec::RigExecBatchState(batch, k));
    const RigExecClothPrepared *prepared = PreparedOf(p, state);
    if (!prepared)
        return Fail(error, "Cloth", kUnusable);
    if (points.size() != prepared->compiledRig.pointCount)
        return Fail(error, "Cloth", kPointCount);
    bool solved = false;
    if (window.device && window.deviceSolve) {
        std::vector<const RigExecWindowPacket *> packets;
        packets.reserve(ticks.size());
        for (const RigExecWindowPacketPtr &tick : ticks)
            packets.push_back(tick.get());
        solved = window.deviceSolve(
            window.deviceContext, prepared, packets.data(), packets.size(),
            reinterpret_cast<float *>(points.data()), points.size());
    }
    if (!solved)
        solved = state.carry.Solve(*prepared, ticks,
                                   reinterpret_cast<float *>(points.data()),
                                   nullptr);
    if (!solved || !AllFinite(points))
        return Fail(error, "Cloth",
                    "the solve failed or gave a point that is not finite");
    return passThrough();
}

rigExec::RigExecRangePlan
Plan(const rigExec::RigExecOpBatch &, size_t)
{
    return rigExec::RigExecRangePlan::Whole;
}

bool
Check(const rigExec::RigExecOpCheck &check, std::string *error)
{
    const auto &p = *static_cast<const ClothPayload *>(
        rigExec::RigExecBatchPayload(check.batch, check.k));
    if (!SameCount(CheckElements(check, ClothPoints()),
                   p.compiledRig.pointCount))
        return Fail(error, "Cloth", kPointCount);
    if (Fed(check, ClothColliders()) &&
        !SameCount(CheckElements(check, ClothColliders()), ColliderPoints(p)))
        return Fail(error, "Cloth", kColliderCount);
    if (ClothState *state = CheckState<ClothState>(check);
        state && !PreparedOf(p, *state))
        return Fail(error, "Cloth", kUnusable);
    return true;
}

uint32_t
WindowFrames(const void *payload)
{
    return payload ? uint32_t(rigExec::RigExecClothHistoryFrames(
                         static_cast<const ClothPayload *>(payload)
                             ->compiledRig.settings))
                   : 0;
}

} // namespace

namespace {

using rigExec::kRigExecPortInput;
using rigExec::kRigExecPortOptional;
using rigExec::kRigExecPortOutput;

const rigExec::RigExecPortDesc kPorts[] = {
    {&ClothPoints(), &rigExecStd::Vec3fArray(),
     kRigExecPortInput | rigExec::kRigExecPortNeighbourhood, "points"},
    {&ClothStretchCompliance(), &rigExecStd::FloatType(), kRigExecPortInput,
     "stretchCompliance"},
    {&ClothBendCompliance(), &rigExecStd::FloatType(), kRigExecPortInput,
     "bendCompliance"},
    {&ClothGravity(), &rigExecStd::Vec3fType(), kRigExecPortInput, "gravity"},
    {&ClothDamping(), &rigExecStd::FloatType(), kRigExecPortInput, "damping"},
    {&ClothAttract(), &rigExecStd::FloatType(), kRigExecPortInput, "attract"},
    {&ClothThickness(), &rigExecStd::FloatType(), kRigExecPortInput,
     "thickness"},
    {&ClothCollisionDepth(), &rigExecStd::FloatType(), kRigExecPortInput,
     "collisionDepth"},
    {&ClothFriction(), &rigExecStd::FloatType(), kRigExecPortInput, "friction"},
    {&ClothColliders(), &rigExecStd::Vec3fArray(),
     kRigExecPortInput | kRigExecPortOptional, "colliders"},
    {&ClothOut(), &rigExecStd::Vec3fArray(),
     kRigExecPortOutput | rigExec::kRigExecPortPointwise, "out",
     rigExec::RigExecOutputBound::Input, &ClothPoints()},
    {&ClothEnabled(), &rigExecStd::BoolType(),
     kRigExecPortInput | kRigExecPortOptional, "enabled"},
};

using payloadIo::Reader;
using payloadIo::Writer;

void
Save(Writer &w, const ClothPayload &p)
{
    w.Version(1);
    std::vector<uint8_t> bytes;
    rigExec::RigExecEncodeClothCompiledData(p.compiledRig, &bytes);
    payloadIo::PutList(w, bytes);
}

void
Load(Reader &r, ClothPayload &p)
{
    r.Version(1);
    std::vector<uint8_t> bytes;
    payloadIo::GetList(r, bytes);
    if (!r.Ok())
        return;
    bool legacy = false;
    if (!rigExec::RigExecDecodeClothCompiledData(
            bytes.data(), bytes.size(), &p.compiledRig, nullptr, &legacy) ||
        legacy)
        r.Fail("not a cloth compiled rig");
}

constexpr rigExec::RigExecSchemaInfo kSchema =
    authoring::HandAuthored(rigExec::SchemaTypeName::RigExecClothMover);

const rigExec::RigExecOpDesc kDesc = [] {
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = "Cloth";
    d.schema = &kSchema;
    d.ports = kPorts;
    d.portCount = std::size(kPorts);
    d.range.plan = &Plan;
    d.range.run = &RunRange;
    d.validate = &Check;
    d.threading = rigExec::RigExecOpThreading::Windowed;
    d.capabilities = rigExec::kRigExecOpBakeable | rigExec::kRigExecOpRanged;
    d.payload =
        rigExec::RigExecPayloadHandlingFor<ClothPayload, &Save, &Load>();
    d.state.size = sizeof(ClothState);
    d.state.align = alignof(ClothState);
    d.state.create = [](void *dst) {
        std::uninitialized_value_construct_n(static_cast<ClothState *>(dst), 1);
    };
    d.state.copy = [](void *dst, const void *src) {
        std::uninitialized_copy_n(static_cast<const ClothState *>(src), 1,
                                  static_cast<ClothState *>(dst));
    };
    d.state.reset = [](void *dst) {
        *static_cast<ClothState *>(dst) = ClothState();
    };
    d.state.destroy = [](void *dst) {
        std::destroy_at(static_cast<ClothState *>(dst));
    };
    d.windowFrames = &WindowFrames;
    return d;
}();

} // namespace

void
RegisterClothOps(rigExec::RigExecOpRegistrar &registrar)
{
    registrar.Add(Cloth(), kDesc);
}

} // namespace rigExecOps
