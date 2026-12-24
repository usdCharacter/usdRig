// RigExecClothMover's compiled rig, per-tick packet and windowed solve, shared
// by the native mover (libs/rigExec/internal/movers/clothMover.cpp), which
// builds the compiled rig, and the Cloth op (rigExecOps/deform/clothOp.h),
// which every evaluator runs. Header-only: the op packs the same packets and
// runs the same solve (rigExecMath/clothKernel.h) everywhere, so their points
// agree bit for bit.
//
// The compiled rig is what a compile fixes: the cloth's topology, rest points and
// pins, the solver settings, the time between frames, and each collider's
// topology. A tick's packet is what a frame supplies: the cloth's entering
// points, every collider's points, and the parameters.
#ifndef RIGEXEC_BINARY_CLOTH_PLAYBACK_H
#define RIGEXEC_BINARY_CLOTH_PLAYBACK_H

#include "rigExecSchema/schemaNames.h"
#include "rigExecGraph/windowHistory.h"
#include "rigExecMath/clothKernel.h"
#include "rigExecMath/real.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace rigExec {

/// The cloth mover's schema type. An array
/// reference, so the spelling's extent stays part of its type: sizeof, array
/// reference deduction and std::size all report it.
inline constexpr std::size_t kClothMoverTypeExtent =
    sizeof(SchemaTypeName::RigExecClothMover);
inline constexpr const char (&RigExecClothMoverType)[kClothMoverTypeExtent] =
    SchemaTypeName::RigExecClothMover;

/// The declared inputs, in declaration order. The compiled rig's come first and
/// read at Default (rigExec:frameRate 0 takes the stage's time codes per
/// second, which the binding carries as its compile data); then the
/// per-frame parameters; then four per collider: its points (at the frame,
/// at the relationship's read phase), and its face counts, indices and
/// orientation (at Default).
enum RigExecClothInput : size_t {
    RigExecClothCounts = 0,
    RigExecClothIndices,
    RigExecClothOrientation,
    RigExecClothRest,
    RigExecClothPins,
    RigExecClothWindowFrames,
    RigExecClothMaxWindow,
    RigExecClothSubsteps,
    RigExecClothIterations,
    RigExecClothTethers,
    RigExecClothTetherSlack,
    RigExecClothFrameRate,
    RigExecClothStretchCompliance,
    RigExecClothBendCompliance,
    RigExecClothGravity,
    RigExecClothDamping,
    RigExecClothAttract,
    RigExecClothThickness,
    RigExecClothCollisionDepth,
    RigExecClothFriction,
    RigExecClothFirstCollider,
};
constexpr size_t RigExecClothInputsPerCollider = 4;

/// How many parameters a packet carries, in RigExecClothParameters order:
/// stretch and bend compliance, gravity xyz, damping, attract, thickness,
/// collision depth, friction.
constexpr size_t RigExecClothParameterCount = 10;

struct RigExecClothColliderTopology {
    std::string path;
    uint32_t pointCount = 0;
    std::vector<int32_t> counts, indices;
    bool leftHanded = false;

    bool operator==(const RigExecClothColliderTopology &o) const
    {
        return path == o.path && pointCount == o.pointCount &&
               counts == o.counts && indices == o.indices &&
               leftHanded == o.leftHanded;
    }
};

struct RigExecClothCompiledData {
    uint32_t pointCount = 0;
    std::vector<int32_t> counts, indices;
    bool leftHanded = false;
    std::vector<float> rest;
    /// Empty, or one per point.
    std::vector<float> pins;
    RigExecClothSettings settings;
    double frameSeconds = 1.0 / 24.0;
    std::vector<RigExecClothColliderTopology> colliders;
    RigExecClothModel model;

    bool operator==(const RigExecClothCompiledData &o) const
    {
        const auto bits = [](const std::vector<float> &a,
                             const std::vector<float> &b) {
            return a.size() == b.size() &&
                   (a.empty() || std::memcmp(a.data(), b.data(),
                                             a.size() * sizeof(float)) == 0);
        };
        return pointCount == o.pointCount && counts == o.counts &&
               indices == o.indices && leftHanded == o.leftHanded &&
               bits(rest, o.rest) && bits(pins, o.pins) &&
               settings == o.settings &&
               std::memcmp(&frameSeconds, &o.frameSeconds, sizeof(double)) ==
                   0 &&
               colliders == o.colliders && model == o.model;
    }
};

/// A compiled rig built into what a solve reads. \p serial is the builder's own
/// name for it, which a device keys its upload by; zero when unnamed.
struct RigExecClothPrepared {
    RigExecClothCompiledData compiledRig;
    RigExecClothMesh mesh;
    RigExecClothColliders colliders;
    uint64_t serial = 0;
};

namespace cloth_playback_detail {

/// The compiled rig a writer writes: RCL3 (format 26). Format 25 files hold RCL1,
/// which has no maxWindowFrames and no material model, and whose declared
/// inputs have no rigExec:maxWindowFrames slot (RigExecClothInputSlot).
constexpr char kTag[] = {'R', 'C', 'L', '3'};
constexpr char kLegacyRevision = '1';

inline void
PutU32(std::vector<uint8_t> *out, uint32_t v)
{
    const uint8_t *b = reinterpret_cast<const uint8_t *>(&v);
    out->insert(out->end(), b, b + sizeof(v));
}
inline void
PutBytes(std::vector<uint8_t> *out, const void *data, size_t size)
{
    const uint8_t *b = static_cast<const uint8_t *>(data);
    out->insert(out->end(), b, b + size);
}
template <class T>
inline void
PutVector(std::vector<uint8_t> *out, const std::vector<T> &v)
{
    PutU32(out, uint32_t(v.size()));
    if (!v.empty())
        PutBytes(out, v.data(), v.size() * sizeof(T));
}

struct Reader {
    const uint8_t *data = nullptr;
    size_t size = 0, at = 0;
    bool ok = true;
    template <class T> T Get()
    {
        T v{};
        if (!ok || at + sizeof(T) > size) {
            ok = false;
            return v;
        }
        std::memcpy(&v, data + at, sizeof(T));
        at += sizeof(T);
        return v;
    }
    template <class T> std::vector<T> GetVector()
    {
        const uint32_t n = Get<uint32_t>();
        std::vector<T> v;
        if (!ok || at + size_t(n) * sizeof(T) > size) {
            ok = false;
            return v;
        }
        v.resize(n);
        if (n)
            std::memcpy(v.data(), data + at, size_t(n) * sizeof(T));
        at += size_t(n) * sizeof(T);
        return v;
    }
    std::string GetString()
    {
        const std::vector<char> c = GetVector<char>();
        return std::string(c.begin(), c.end());
    }
};

} // namespace cloth_playback_detail

inline void
RigExecEncodeClothModel(const RigExecClothModel &model,
                        std::vector<uint8_t> *out)
{
    using namespace cloth_playback_detail;
    PutVector(out, model.triangleUV);
    PutU32(out, uint32_t(model.profiles.size()));
    for (const auto &p : model.profiles) {
        PutU32(out, uint32_t(p.kind));
        PutU32(out, p.hard ? 1 : 0);
        PutU32(out, p.twoSided ? 1 : 0);
        PutU32(out, uint32_t(p.targetCollider));
        const float values[] = {p.minStrength, p.maxStrength, p.compliance,
                                p.warp,        p.weft,        p.normal,
                                p.thickness,   p.friction,    p.restLength};
        PutBytes(out, values, sizeof(values));
        PutVector(out, p.forceCurve);
        for (const auto &map : p.maps)
            PutVector(out, map);
        for (const auto *samples : {&p.source, &p.target}) {
            PutU32(out, uint32_t(samples->size()));
            for (const auto &sample : *samples) {
                for (int32_t i : sample.vertices)
                    PutU32(out, uint32_t(i));
                PutBytes(out, sample.weights.data(), 3 * sizeof(float));
            }
        }
        PutVector(out, p.sourceMask);
        PutVector(out, p.targetMask);
    }
    // Last, and only when set: a cloth without it keeps its bytes.
    if (model.internalDamping != 0)
        PutBytes(out, &model.internalDamping, sizeof(float));
}

inline bool
RigExecDecodeClothModel(cloth_playback_detail::Reader *reader,
                        RigExecClothModel *model)
{
    auto &r = *reader;
    model->profiles.clear();
    model->triangleUV = r.GetVector<float>();
    const uint32_t count = r.Get<uint32_t>();
    for (uint32_t k = 0; r.ok && k < count; ++k) {
        RigExecClothProfile p;
        p.kind = RigExecClothProfileKind(r.Get<uint32_t>());
        const uint32_t hard = r.Get<uint32_t>();
        if (hard > 1)
            r.ok = false;
        p.hard = hard != 0;
        const uint32_t twoSided = r.Get<uint32_t>();
        if (twoSided > 1)
            r.ok = false;
        p.twoSided = twoSided != 0;
        p.targetCollider = int32_t(r.Get<uint32_t>());
        float *values[] = {&p.minStrength, &p.maxStrength, &p.compliance,
                           &p.warp,        &p.weft,        &p.normal,
                           &p.thickness,   &p.friction,    &p.restLength};
        for (float *value : values)
            *value = r.Get<float>();
        p.forceCurve = r.GetVector<float>();
        for (auto &map : p.maps)
            map = r.GetVector<float>();
        for (auto *samples : {&p.source, &p.target}) {
            const uint32_t n = r.Get<uint32_t>();
            for (uint32_t j = 0; r.ok && j < n; ++j) {
                RigExecClothSample sample;
                for (int32_t &i : sample.vertices)
                    i = int32_t(r.Get<uint32_t>());
                for (float &v : sample.weights)
                    v = r.Get<float>();
                samples->push_back(sample);
            }
        }
        p.sourceMask = r.GetVector<float>();
        p.targetMask = r.GetVector<float>();
        model->profiles.push_back(std::move(p));
    }
    model->internalDamping = r.ok && r.at < r.size ? r.Get<float>() : 0.0f;
    return r.ok;
}

/// The compiled rig's bytes, as a .rigexec file holds them.
inline void
RigExecEncodeClothCompiledData(const RigExecClothCompiledData &e,
                               std::vector<uint8_t> *out)
{
    using namespace cloth_playback_detail;
    out->assign(kTag, kTag + sizeof(kTag));
    PutU32(out, e.pointCount);
    PutVector(out, e.counts);
    PutVector(out, e.indices);
    PutU32(out, e.leftHanded ? 1u : 0u);
    PutVector(out, e.rest);
    PutVector(out, e.pins);
    PutU32(out, uint32_t(e.settings.windowFrames));
    PutU32(out, uint32_t(e.settings.maxWindowFrames));
    PutU32(out, uint32_t(e.settings.substeps));
    PutU32(out, uint32_t(e.settings.iterations));
    PutU32(out, e.settings.tethers ? 1u : 0u);
    PutBytes(out, &e.settings.tetherSlack, sizeof(float));
    PutBytes(out, &e.settings.pinThreshold, sizeof(float));
    PutBytes(out, &e.frameSeconds, sizeof(double));
    PutU32(out, uint32_t(e.colliders.size()));
    for (const RigExecClothColliderTopology &c : e.colliders) {
        PutVector(out, std::vector<char>(c.path.begin(), c.path.end()));
        PutU32(out, c.pointCount);
        PutVector(out, c.counts);
        PutVector(out, c.indices);
        PutU32(out, c.leftHanded ? 1u : 0u);
    }
    RigExecEncodeClothModel(e.model, out);
}

/// Decodes RigExecEncodeClothCompiledData's bytes, or a format-25 RCL1 compiled rig,
/// which plays as it was exported: maxWindowFrames equal to windowFrames
/// (no reach-back; the history is the window) and no material model.
/// \p legacy, when set, says whether the bytes were RCL1. False with \p why
/// on bytes neither wrote.
inline bool
RigExecDecodeClothCompiledData(const uint8_t *data, size_t size,
                               RigExecClothCompiledData *e, std::string *why,
                               bool *legacy = nullptr)
{
    using namespace cloth_playback_detail;
    if (size < sizeof(kTag) || std::memcmp(data, kTag, 3) != 0 ||
        (data[3] != kTag[3] && data[3] != kLegacyRevision)) {
        if (why)
            *why = "not a cloth mover compiled rig";
        return false;
    }
    const bool rcl1 = data[3] == kLegacyRevision;
    Reader r;
    r.data = data;
    r.size = size;
    r.at = sizeof(kTag);
    RigExecClothCompiledData out;
    out.pointCount = r.Get<uint32_t>();
    out.counts = r.GetVector<int32_t>();
    out.indices = r.GetVector<int32_t>();
    out.leftHanded = r.Get<uint32_t>() != 0;
    out.rest = r.GetVector<float>();
    out.pins = r.GetVector<float>();
    out.settings.windowFrames = int(r.Get<uint32_t>());
    out.settings.maxWindowFrames =
        rcl1 ? out.settings.windowFrames : int(r.Get<uint32_t>());
    out.settings.substeps = int(r.Get<uint32_t>());
    out.settings.iterations = int(r.Get<uint32_t>());
    out.settings.tethers = r.Get<uint32_t>() != 0;
    out.settings.tetherSlack = r.Get<float>();
    out.settings.pinThreshold = r.Get<float>();
    out.frameSeconds = r.Get<double>();
    const uint32_t colliders = r.Get<uint32_t>();
    for (uint32_t k = 0; r.ok && k < colliders; ++k) {
        RigExecClothColliderTopology c;
        c.path = r.GetString();
        c.pointCount = r.Get<uint32_t>();
        c.counts = r.GetVector<int32_t>();
        c.indices = r.GetVector<int32_t>();
        c.leftHanded = r.Get<uint32_t>() != 0;
        out.colliders.push_back(std::move(c));
    }
    if (!rcl1 && !RigExecDecodeClothModel(&r, &out.model)) {
        if (why)
            *why = "corrupt cloth material model";
        return false;
    }
    if (!r.ok || r.at != size) {
        if (why)
            *why = "corrupt cloth mover compiled rig";
        return false;
    }
    *e = std::move(out);
    if (legacy)
        *legacy = rcl1;
    return true;
}

/// Where a declared input \p k of RigExecClothInput sits in the inputs a
/// file's cloth revision carries: one slot earlier past windowFrames for a
/// format-25 (RCL1) compiled rig, which declared no rigExec:maxWindowFrames.
constexpr size_t
RigExecClothInputSlot(size_t k, bool legacy)
{
    return legacy && k > RigExecClothWindowFrames ? k - 1 : k;
}

/// Builds \p compiledRig's mesh and colliders. False with \p why when the cloth
/// topology, rest points or pins, or a collider's topology, are unusable.
inline bool
RigExecPrepareCloth(const RigExecClothCompiledData &compiledRig,
                    RigExecClothPrepared *out, std::string *why)
{
    const auto fail = [why](const std::string &text) {
        if (why)
            *why = text;
        return false;
    };
    if (compiledRig.rest.size() != size_t(compiledRig.pointCount) * 3)
        return fail("the cloth rest points do not match its point count");
    if (!compiledRig.pins.empty() &&
        compiledRig.pins.size() != compiledRig.pointCount)
        return fail("rigExec:pinWeights holds " +
                    std::to_string(compiledRig.pins.size()) + " weights for " +
                    std::to_string(compiledRig.pointCount) + " points");
    if (!(compiledRig.frameSeconds > 0.0) ||
        !std::isfinite(compiledRig.frameSeconds))
        return fail("the cloth frame rate is not positive");
    RigExecClothPrepared prepared;
    prepared.compiledRig = compiledRig;
    std::string reason;
    if (!RigExecBuildClothMesh(
            compiledRig.pointCount, compiledRig.counts.data(),
            compiledRig.counts.size(), compiledRig.indices.data(),
            compiledRig.indices.size(), compiledRig.leftHanded,
            compiledRig.rest.data(),
            compiledRig.pins.empty() ? nullptr : compiledRig.pins.data(),
            compiledRig.settings, &prepared.mesh, &reason)) {
        return fail(reason);
    }
    for (const RigExecClothColliderTopology &c : compiledRig.colliders) {
        if (!RigExecAppendClothCollider(c.pointCount, c.counts.data(),
                                        c.counts.size(), c.indices.data(),
                                        c.indices.size(), c.leftHanded,
                                        &prepared.colliders)) {
            return fail("collider " + c.path + " has invalid topology");
        }
    }
    std::vector<size_t> colliderCounts;
    for (const auto &c : compiledRig.colliders)
        colliderCounts.push_back(c.pointCount);
    if (!RigExecPrepareClothModel(&prepared.mesh, compiledRig.model,
                                  compiledRig.rest.data(), colliderCounts,
                                  &reason))
        return fail(reason);
    *out = std::move(prepared);
    return true;
}

/// One tick's packet: the entering points, then each collider's points in
/// compiled rig order, and the parameters as doubles. False when a count disagrees
/// with the compiled rig.
inline bool
RigExecClothPacket(const RigExecClothCompiledData &compiledRig,
                   const float *entering, size_t enteringCount,
                   const std::vector<const float *> &colliderPoints,
                   const std::vector<size_t> &colliderCounts,
                   const RigExecClothParameters &p, RigExecWindowPacket *out)
{
    if (enteringCount != compiledRig.pointCount || !entering ||
        colliderPoints.size() != compiledRig.colliders.size() ||
        colliderCounts.size() != compiledRig.colliders.size()) {
        return false;
    }
    size_t total = 3 * size_t(compiledRig.pointCount);
    for (size_t k = 0; k < compiledRig.colliders.size(); ++k) {
        if (colliderCounts[k] != compiledRig.colliders[k].pointCount ||
            !colliderPoints[k])
            return false;
        total += 3 * colliderCounts[k];
    }
    out->points.resize(total);
    float *at = out->points.data();
    std::memcpy(at, entering,
                3 * size_t(compiledRig.pointCount) * sizeof(float));
    at += 3 * size_t(compiledRig.pointCount);
    for (size_t k = 0; k < compiledRig.colliders.size(); ++k) {
        std::memcpy(at, colliderPoints[k],
                    3 * colliderCounts[k] * sizeof(float));
        at += 3 * colliderCounts[k];
    }
    out->scalars = {
        RigExecReal(p.stretchCompliance), RigExecReal(p.bendCompliance),
        RigExecReal(p.gravity[0]),        RigExecReal(p.gravity[1]),
        RigExecReal(p.gravity[2]),        RigExecReal(p.damping),
        RigExecReal(p.attract),           RigExecReal(p.thickness),
        RigExecReal(p.collisionDepth),    RigExecReal(p.friction)};
    return true;
}

/// What a windowed cloth records for one tick: the \p enteringCount
/// entering points, then each of the \p colliderCount colliders' points in
/// order, and the RigExecClothParameterCount \p parameters widened to
/// double. The counts are not checked here: a tick of another shape ends
/// the history at RigExecClothTicksFromPackets.
inline void
RigExecClothCapturePacket(const float *entering, size_t enteringCount,
                          const float *const *colliders,
                          const size_t *colliderCounts, size_t colliderCount,
                          const float *parameters, RigExecWindowPacket *packet)
{
    size_t total = 3 * enteringCount;
    for (size_t k = 0; k < colliderCount; ++k)
        total += 3 * colliderCounts[k];
    packet->points.resize(total);
    float *at = packet->points.data();
    if (enteringCount)
        std::memcpy(at, entering, 3 * enteringCount * sizeof(float));
    at += 3 * enteringCount;
    for (size_t k = 0; k < colliderCount; ++k) {
        if (colliderCounts[k])
            std::memcpy(at, colliders[k],
                        3 * colliderCounts[k] * sizeof(float));
        at += 3 * colliderCounts[k];
    }
    packet->scalars.assign(parameters, parameters + RigExecClothParameterCount);
}

/// The window a solve reads from packets \p ticks (oldest first, the last
/// the current frame, each a RigExecClothPacket): a null tick or one of
/// another shape ends the history before it, at most
/// RigExecClothHistoryFrames earlier ticks are read, and the window starts
/// at RigExecClothWindowStart of those. The ticks borrow the packets. False
/// when the current packet is unusable.
inline bool
RigExecClothTicksFromPackets(const RigExecClothPrepared &prepared,
                             const RigExecWindowPacket *const *ticks,
                             size_t count,
                             std::vector<RigExecClothTick> *window,
                             std::string *why)
{
    const RigExecClothCompiledData &compiledRig = prepared.compiledRig;
    const size_t expected =
        prepared.colliders.pointCount * 3 + 3 * size_t(compiledRig.pointCount);
    const auto usable = [&](const RigExecWindowPacket *t) {
        return t && t->points.size() == expected &&
               t->scalars.size() == RigExecClothParameterCount;
    };
    window->clear();
    if (!count || !usable(ticks[count - 1])) {
        if (why)
            *why = "the cloth's current inputs are unusable";
        return false;
    }
    size_t begin = count - 1;
    while (begin > 0 && usable(ticks[begin - 1]))
        --begin;
    // At most the history a window may reach back over, then the start.
    const size_t keep =
        size_t(RigExecClothHistoryFrames(compiledRig.settings)) + 1;
    if (count - begin > keep)
        begin = count - keep;
    window->reserve(count - begin);
    for (size_t k = begin; k < count; ++k) {
        const RigExecWindowPacket &t = *ticks[k];
        RigExecClothTick tick;
        tick.entering = t.points.data();
        tick.colliders =
            prepared.colliders.pointCount
                ? t.points.data() + 3 * size_t(compiledRig.pointCount)
                : nullptr;
        RigExecClothParameters &p = tick.parameters;
        p.stretchCompliance = float(t.scalars[0]);
        p.bendCompliance = float(t.scalars[1]);
        p.gravity[0] = float(t.scalars[2]);
        p.gravity[1] = float(t.scalars[3]);
        p.gravity[2] = float(t.scalars[4]);
        p.damping = float(t.scalars[5]);
        p.attract = float(t.scalars[6]);
        p.thickness = float(t.scalars[7]);
        p.collisionDepth = float(t.scalars[8]);
        p.friction = float(t.scalars[9]);
        window->push_back(tick);
    }
    const size_t start = RigExecClothWindowStart(
        prepared.mesh, prepared.colliders, compiledRig.settings, window->data(),
        window->size());
    window->erase(window->begin(), window->begin() + std::ptrdiff_t(start));
    return true;
}

/// Solves the window of packets \p ticks (RigExecClothTicksFromPackets)
/// into \p out (pointCount float3s) on the CPU kernel. False, with \p out
/// holding the current entering points when they are usable, when the
/// solve fails.
inline bool
RigExecClothSolvePackets(const RigExecClothPrepared &prepared,
                         const RigExecWindowPacket *const *ticks, size_t count,
                         float *out, std::string *why)
{
    const RigExecClothCompiledData &compiledRig = prepared.compiledRig;
    std::vector<RigExecClothTick> window;
    if (!RigExecClothTicksFromPackets(prepared, ticks, count, &window, why))
        return false;
    RigExecClothWorkspace workspace;
    return RigExecSolveCloth(prepared.mesh, prepared.colliders,
                             compiledRig.settings, window.data(), window.size(),
                             compiledRig.frameSeconds, &workspace, out, why);
}

/// The states a cloth's earlier solves passed, so the next solve does only the
/// ticks that are new. A state after a tick depends on the ticks up to it and
/// nothing else, so one is reused exactly where every earlier tick holds the
/// same bits, and what a solve returns never depends on what is kept here.
///
/// It pays off where windows share their first tick:
/// - a cloth whose history begins at a fixed frame (inputs:enabled keyed on
///   there, in a window that reaches back to it) solves one tick for the next
///   frame, and few for a frame already played;
/// - dragging a control at a frame changes only the newest tick.
/// A window that moves along with the frame starts at another tick each time
/// and is solved whole, as without this.
///
/// One evaluator's node owns one. Copies share the kept states, which never
/// change once kept.
class RigExecClothCarry {
public:
    /// States kept take at most this many bytes; past it, every second one
    /// goes, and again.
    static constexpr size_t MaxBytes = size_t(64) << 20;

    explicit RigExecClothCarry(size_t maxBytes = MaxBytes) : _maxBytes(maxBytes)
    {
    }

    /// RigExecClothSolvePackets over \p ticks, continuing from the latest
    /// usable state. \p solved, when given, takes the number of ticks solved.
    bool Solve(const RigExecClothPrepared &prepared,
               const RigExecWindowRing &ticks, float *out, std::string *why,
               size_t *solved = nullptr)
    {
        if (solved)
            *solved = 0;
        std::vector<const RigExecWindowPacket *> packets;
        packets.reserve(ticks.size());
        for (const RigExecWindowPacketPtr &tick : ticks)
            packets.push_back(tick.get());
        std::vector<RigExecClothTick> window;
        if (!RigExecClothTicksFromPackets(prepared, packets.data(),
                                          packets.size(), &window, why))
            return false;
        const size_t count = window.size();
        const RigExecWindowPacketPtr *first =
            ticks.data() + (ticks.size() - count);
        // The ticks from the window's start that earlier solves saw too.
        size_t common = 0;
        while (common < count && common < _ticks.size() &&
               RigExecWindowPacketsEqual(_ticks[common], first[common]))
            ++common;
        const _Kept *from = nullptr;
        for (const _Kept &kept : _kept)
            if (kept.tick < common && (!from || kept.tick > from->tick))
                from = &kept;
        const size_t n = 3 * size_t(prepared.compiledRig.pointCount);
        if (from && from->tick + 1 == count) {
            std::copy(from->state->position.begin(),
                      from->state->position.end(), out);
            return true;
        }
        const std::shared_ptr<const RigExecClothState> start =
            from ? from->state : nullptr;
        const size_t startTick = from ? from->tick : 0;
        // Only a history with a fixed beginning is solved again from its
        // middle. A full window's first tick is gone at the next frame.
        const bool begins =
            count <=
            size_t(std::max(1, prepared.compiledRig.settings.windowFrames));
        const bool longer = common + 1 >= count && _ticks.size() > count;
        std::vector<_Kept> passed;
        RigExecClothWorkspace workspace;
        const bool ok = RigExecSolveClothFrom(
            prepared.mesh, prepared.colliders, prepared.compiledRig.settings,
            window.data(), count, prepared.compiledRig.frameSeconds,
            start.get(), startTick,
            [&](size_t k, const std::vector<float> &position,
                const std::vector<float> &velocity) {
                if (solved)
                    ++*solved;
                if (longer ? k < common && k % _stride == 0
                           : k + 2 >= count || (begins && k % _stride == 0))
                    passed.push_back(
                        {k, std::make_shared<const RigExecClothState>(
                                RigExecClothState{position, velocity})});
            },
            &workspace, out, why);
        if (!ok)
            return false;
        if (!longer) {
            // Those ticks are the history now. Otherwise the longer one
            // stands: a frame inside it was solved, or a drag's newest tick.
            _ticks.assign(first, first + count);
            _kept.erase(std::remove_if(_kept.begin(), _kept.end(),
                                       [common](const _Kept &kept) {
                                           return kept.tick >= common;
                                       }),
                        _kept.end());
            if (!common)
                _stride = 1;
        }
        _kept.insert(_kept.end(), passed.begin(), passed.end());
        const auto drop = [this] {
            _kept.erase(std::remove_if(_kept.begin(), _kept.end(),
                                       [this](const _Kept &kept) {
                                           return kept.tick % _stride != 0 &&
                                                  kept.tick + 2 < _ticks.size();
                                       }),
                        _kept.end());
        };
        drop();
        const size_t bytes = 2 * n * sizeof(float);
        while (_kept.size() > 3 && _kept.size() * bytes > _maxBytes) {
            _stride *= 2;
            drop();
        }
        return true;
    }

    /// How many states are kept.
    size_t GetKeptCount() const
    {
        return _kept.size();
    }

private:
    struct _Kept {
        size_t tick;
        std::shared_ptr<const RigExecClothState> state;
    };
    RigExecWindowRing _ticks;
    std::vector<_Kept> _kept;
    size_t _stride = 1;
    size_t _maxBytes;
};

} // namespace rigExec

#endif // RIGEXEC_BINARY_CLOTH_PLAYBACK_H