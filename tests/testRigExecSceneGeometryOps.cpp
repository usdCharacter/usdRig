// A geometry op node goes stale exactly when a setting baked into its payload
// moves, and a combine weight's op gives the weight library's packet.
#include "rigExec/api/compile.h"
#include "rigExec/api/evaluator.h"
#include "rigExec/api/registry.h"
#include "rigExecBuiltins/builtins.h"
#include "opRunners/geometryOpRunner.h"
#include "rigExecScene/geometryOps.h"
#include "rigExecScene/geometryProgram.h"
#include "rigExec/internal/moverGraph.h"
#include "rigExec/internal/weightPackets.h"
#include "rigExecMath/geometryKernels.h"
#include "rigExecMath/weightFieldKernel.h"
#include "rigExecOps/deform/projectorOps.h"
#include "rigExecOps/weight/weightOps.h"
#include "rigExecRigTypes/rigTypes.h"
#include "rigExecStdTypes/stdTypes.h"

#include "pxr/base/gf/rotation.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace rigExec;

namespace {
int failures = 0;
/// Whether the ops and the native kernels take their SSE2 forms.
bool g_useSimd = true;
#define CHECK(value)                                                           \
    do {                                                                       \
        if (!(value)) {                                                        \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #value);       \
        }                                                                      \
    } while (0)

using rigExecStd::Mat4d;
using rigExecStd::RigExecArray;
using rigExecStd::Vec3f;

/// A bumpy quad grid with its topology.
struct Grid {
    std::vector<GfVec3f> points, rest;
    std::vector<int> counts, indices;

    Grid(int nx, int ny)
    {
        for (int y = 0; y < ny; ++y)
            for (int x = 0; x < nx; ++x) {
                const float fx = float(x), fy = float(y);
                rest.emplace_back(fx, fy, 0.0f);
                points.emplace_back(fx + 0.05f * std::sin(fy),
                                    fy + 0.03f * std::cos(fx),
                                    0.2f * std::sin(0.7f * fx + 0.3f * fy));
            }
        for (int y = 0; y + 1 < ny; ++y)
            for (int x = 0; x + 1 < nx; ++x) {
                const int a = y * nx + x;
                counts.push_back(4);
                indices.insert(indices.end(), {a, a + 1, a + nx + 1, a + nx});
            }
    }
};

RigExecMoverParameters
Packet(const char *kind)
{
    RigExecMoverParameters p;
    p.kind = TfToken(kind);
    p.valid = true;
    return p;
}

// Every setting baked into a payload makes its node stale when it moves,
// with or without a reused scratch; a per-frame value does not.
void
TestStaleSettings(const Grid &grid)
{
    using Op = RigExecRevisionOp;
    using Edit = void (*)(RigExecMoverParameters &);
    struct Case {
        const char *label;
        Op op;
        const char *kind;
        Edit setup, moved, perFrame;
    };
    const Case cases[] = {
        {"matrix", Op::Matrix, "matrix", [](RigExecMoverParameters &) {},
         [](RigExecMoverParameters &p) { p.radialWeight = true; },
         [](RigExecMoverParameters &p) {
             p.transform.SetTranslate(GfVec3d(1, 0, 0));
         }},
        {"skin method", Op::Skin, "skin",
         [](RigExecMoverParameters &p) {
             p.skinningMethod = TfToken("classicLinear");
             p.skinElementSize = 2;
         },
         [](RigExecMoverParameters &p) {
             p.skinningMethod = TfToken("dualQuaternion");
         },
         [](RigExecMoverParameters &p) { p.skinTransforms.resize(3); }},
        {"skin unknown method", Op::Skin, "skin",
         [](RigExecMoverParameters &p) {
             p.skinningMethod = TfToken("classicLinear");
         },
         [](RigExecMoverParameters &p) { p.skinningMethod = TfToken("bogus"); },
         [](RigExecMoverParameters &p) { p.skinWeights = {1.0f}; }},
        {"skin element size", Op::Skin, "skin",
         [](RigExecMoverParameters &p) {
             p.skinningMethod = TfToken("classicLinear");
             p.skinElementSize = 2;
         },
         [](RigExecMoverParameters &p) { p.skinElementSize = 3; },
         [](RigExecMoverParameters &p) { p.skinIndices = {0, 1}; }},
        {"deltaMush step", Op::DeltaMush, "deltaMush",
         [](RigExecMoverParameters &) {},
         [](RigExecMoverParameters &p) { p.mushStep = 0.25f; },
         [](RigExecMoverParameters &p) { p.strength = 0.5f; }},
        {"deltaMush settings", Op::DeltaMush, "deltaMush",
         [](RigExecMoverParameters &) {},
         [](RigExecMoverParameters &p) { p.mushSettings.edges = {0, 1}; },
         [](RigExecMoverParameters &p) {
             p.mushComputationToTarget.SetTranslate(GfVec3d(0, 1, 0));
         }},
        {"wrinkle", Op::Wrinkle, "wrinkle", [](RigExecMoverParameters &) {},
         [](RigExecMoverParameters &p) {
             p.wrinkleSettings.bendStiffness = 0.3f;
         },
         [](RigExecMoverParameters &p) { p.restPoints.resize(2); }},
        {"lattice divisions", Op::Lattice, "lattice",
         [](RigExecMoverParameters &p) { p.divisions = GfVec3i(2, 3, 2); },
         [](RigExecMoverParameters &p) { p.divisions = GfVec3i(2, 2, 2); },
         [](RigExecMoverParameters &p) { p.auxPointsB.resize(12); }},
        {"lattice settings", Op::Lattice, "lattice",
         [](RigExecMoverParameters &p) { p.divisions = GfVec3i(2, 2, 2); },
         [](RigExecMoverParameters &p) { p.latticeSettings.strength = 0.5f; },
         [](RigExecMoverParameters &p) { p.auxPoints.resize(8); }},
        {"surfaceProject", Op::SurfaceProject, "surfaceProject",
         [](RigExecMoverParameters &) {},
         [](RigExecMoverParameters &p) { p.surfaceSettings.offset = 0.1f; },
         [](RigExecMoverParameters &p) {
             p.targetToSurface.SetTranslate(GfVec3d(0, 0, 1));
         }},
        {"wire knots", Op::Wire, "wire",
         [](RigExecMoverParameters &p) {
             p.curveOrder = 2;
             p.curveKnots = {0, 0, 1, 1};
         },
         [](RigExecMoverParameters &p) { p.curveKnots = {0, 0, 2, 2}; },
         [](RigExecMoverParameters &p) { p.auxPoints.resize(2); }},
        {"wire order", Op::Wire, "wire",
         [](RigExecMoverParameters &p) { p.curveOrder = 2; },
         [](RigExecMoverParameters &p) { p.curveOrder = 3; },
         [](RigExecMoverParameters &p) { p.restPoints.resize(2); }},
        {"wire dropoff", Op::Wire, "wire", [](RigExecMoverParameters &) {},
         [](RigExecMoverParameters &p) { p.dropoffDistance = 0.5; },
         [](RigExecMoverParameters &p) {
             p.weights = RigExecWeightPacket::Constant(0.5f);
         }},
        {"normals", Op::RecomputeNormals, "recomputeNormals",
         [](RigExecMoverParameters &) {},
         [](RigExecMoverParameters &p) { p.normalsLeftHanded = true; },
         [](RigExecMoverParameters &p) { p.auxPoints.resize(3); }},
        {"normals per corner", Op::RecomputeNormals, "recomputeNormals",
         [](RigExecMoverParameters &) {},
         [](RigExecMoverParameters &p) { p.normalsPerCorner = true; },
         [](RigExecMoverParameters &p) { p.topologyCounts = {3}; }},
    };
    RigExecGeometryPayloadScratchPtr scratch =
        RigExecMakeGeometryPayloadScratch();
    for (const Case &c : cases) {
        RigExecMoverParameters p = Packet(c.kind);
        c.setup(p);
        RigExecRigDescBuilder builder;
        RigExecGeometryOpNode node;
        std::string error;
        const bool added =
            RigExecAddGeometryOp(c.op, p, &builder, nullptr, &node, &error);
        CHECK(added);
        if (!added) {
            std::printf("%s: %s\n", c.label, error.c_str());
            continue;
        }
        RigExecMoverParameters moved = p, perFrame = p;
        c.moved(moved);
        c.perFrame(perFrame);
        for (RigExecGeometryPayloadScratch *s :
             {static_cast<RigExecGeometryPayloadScratch *>(nullptr),
              scratch.get()}) {
            const bool same =
                !RigExecGeometryOpNodeStale(c.op, p, nullptr, node, s);
            const bool stale =
                RigExecGeometryOpNodeStale(c.op, moved, nullptr, node, s);
            const bool kept =
                !RigExecGeometryOpNodeStale(c.op, perFrame, nullptr, node, s);
            CHECK(same && stale && kept);
            if (!(same && stale && kept))
                std::printf("%s: same %d stale %d kept %d\n", c.label,
                            int(same), int(stale), int(kept));
        }
    }

    // An op without a payload is never stale from its settings.
    RigExecMoverParameters volume = Packet("volumeCorrect");
    RigExecRigDescBuilder builder;
    RigExecGeometryOpNode node;
    CHECK(RigExecAddGeometryOp(Op::VolumeCorrect, volume, &builder, nullptr,
                               &node));
    CHECK(!node.payload);
    volume.strength = 0.25f;
    volume.referenceVolume = 2.0;
    CHECK(!RigExecGeometryOpNodeStale(Op::VolumeCorrect, volume, nullptr, node,
                                      scratch.get()));
    CHECK(RigExecGeometryOpNodeStale(Op::Smooth, volume, nullptr, node));

    // A blend shape's surface frame is a payload setting.
    std::vector<RigExecBlendChannel> channels(1);
    RigExecBlendSampleData sample;
    sample.points = grid.rest;
    channels[0].samples = {sample};
    RigExecMoverParameters blend = Packet("blendShape");
    RigExecGeometryOpNode blendNode;
    CHECK(RigExecAddGeometryBlendOp(channels, blend, &builder, nullptr,
                                    &blendNode));
    CHECK(!RigExecGeometryOpNodeStale(Op::BlendShape, blend, &channels,
                                      blendNode, scratch.get()));
    blend.blendSurfaceFrame = true;
    CHECK(RigExecGeometryOpNodeStale(Op::BlendShape, blend, &channels,
                                     blendNode, scratch.get()));
    CHECK(RigExecGeometryOpNodeStale(Op::BlendShape, blend, &channels,
                                     blendNode));
}

rigExecRig::PointWeights
ToPointWeights(const RigExecWeightPacket &w)
{
    using rigExecRig::WeightRepresentation;
    rigExecRig::PointWeights out;
    out.values = RigExecArray<float>(w.values.data(), w.values.size());
    out.indices = RigExecArray<int32_t>(w.indices.data(), w.indices.size());
    out.defaultWeight = w.defaultWeight;
    out.representation = uint32_t(w.representation == TfToken("dense")
                                      ? WeightRepresentation::Dense
                                  : w.representation == TfToken("sparse")
                                      ? WeightRepresentation::Sparse
                                      : WeightRepresentation::Constant);
    out.valid = w.valid ? 1 : 0;
    return out;
}

/// One CombineWeights node with a host-written list of \p count inputs, or
/// a second node whose list takes the first node's output between two host
/// inputs.
struct Combine {
    std::unique_ptr<RigExecEvaluator> evaluator;
    std::vector<RigExecInputId> items;
    RigExecInputId target, strength, invert;
    RigExecOutputId out;

    Combine(const rigExecOps::CombineWeightsPayload &payload, size_t count)
    {
        using namespace rigExecOps;
        RigExecRigDescBuilder b;
        const RigExecNodeId node = b.AddOp(CombineWeights(), &payload);
        for (size_t k = 0; k < count; ++k)
            items.push_back(b.BindInput(node, CombineWeightsInputs()));
        Finish(b, node);
    }
    Combine(const rigExecOps::CombineWeightsPayload &inner,
            const rigExecOps::CombineWeightsPayload &outer)
    {
        using namespace rigExecOps;
        RigExecRigDescBuilder b;
        const RigExecNodeId first = b.AddOp(CombineWeights(), &inner);
        const RigExecNodeId second = b.AddOp(CombineWeights(), &outer);
        items.push_back(b.BindInput(first, CombineWeightsInputs()));
        items.push_back(b.BindInput(first, CombineWeightsInputs()));
        items.push_back(b.BindInput(second, CombineWeightsInputs()));
        b.Connect(first, CombineWeightsOut(), second, CombineWeightsInputs());
        items.push_back(b.BindInput(second, CombineWeightsInputs()));
        Finish(b, second);
    }
    void Finish(RigExecRigDescBuilder &b, RigExecNodeId node)
    {
        using namespace rigExecOps;
        target = b.BindInput(node, CombineWeightsTargetCount());
        strength = b.BindInput(node, CombineWeightsStrength());
        invert = b.BindInput(node, CombineWeightsInvert());
        out = b.BindOutput(node, CombineWeightsOut());
        std::string error;
        const auto desc = b.Build(&error);
        const auto program = desc ? RigExecCompile(*desc, {}, &error) : nullptr;
        evaluator =
            program ? RigExecEvaluator::Create(program, {}, &error) : nullptr;
        if (!evaluator)
            std::printf("combine: %s\n", error.c_str());
        CHECK(evaluator);
    }
    /// False where the op refused.
    bool Run(const std::vector<rigExecRig::PointWeights> &inputs,
             uint32_t targetCount, float s, float i,
             rigExecRig::PointWeights *result, std::string *error = nullptr)
    {
        if (!evaluator)
            return false;
        for (size_t k = 0; k < inputs.size(); ++k)
            CHECK(evaluator->SetInput(items[k], &inputs[k]));
        CHECK(evaluator->SetInput(target, &targetCount));
        CHECK(evaluator->SetInput(strength, &s));
        CHECK(evaluator->SetInput(invert, &i));
        if (!evaluator->Evaluate(error))
            return false;
        *result = *static_cast<const rigExecRig::PointWeights *>(
            evaluator->GetOutput(out));
        return true;
    }
};

bool
SameWeights(const std::vector<float> &a, const RigExecArray<float> &b)
{
    return a.size() == b.Size() &&
           (a.empty() || !std::memcmp(a.data(), b.Data(), a.size() * 4));
}

/// The op's outcome is the native packet: valid with the same bits, or,
/// where the native packet is invalid or bare (a range failure), an error of
/// the op's compile or evaluation.
bool
MatchesNative(const RigExecWeightPacket &native, bool ran,
              const rigExecRig::PointWeights &op, const std::string &error)
{
    if (native.representation.IsEmpty() || !native.valid)
        return !ran && error.find("CombineWeights: ") != std::string::npos;
    return ran && op.valid && SameWeights(native.values, op.values);
}

void
TestCombineWeights()
{
    using namespace rigExecOps;
    const size_t n = 23;
    const TfToken dense("dense"), sparse("sparse"), constant("constant"),
        strict("strict"), clamp("clamp");
    const auto make = [&](const TfToken &representation,
                          std::vector<float> values, std::vector<int> indices,
                          float defaultWeight, bool valid = true) {
        RigExecWeightPacket w;
        w.representation = representation;
        w.rangePolicy = strict;
        w.values = std::move(values);
        w.indices = std::move(indices);
        w.defaultWeight = defaultWeight;
        w.valid = valid;
        return w;
    };
    std::vector<float> a(n), b(n), negative(n, 0.5f);
    for (size_t i = 0; i < n; ++i) {
        a[i] = 0.07f * float(i % 13);
        b[i] = 1.0f - 0.043f * float((i * 7) % 19);
    }
    negative[4] = -0.25f;
    const RigExecWeightPacket A = make(dense, a, {}, 0.0f);
    const RigExecWeightPacket B = make(dense, b, {}, 0.0f);
    const RigExecWeightPacket S =
        make(sparse, {0.9f, 0.3f, 0.65f, 0.1f}, {1, 4, 9, 22}, 0.35f);
    const RigExecWeightPacket U =
        make(sparse, {0.2f, 0.8f, 0.5f}, {17, 2, 30}, 0.6f);
    const RigExecWeightPacket C = make(constant, {}, {}, 0.45f);
    const RigExecWeightPacket I = make(dense, a, {}, 0.0f, false);
    const RigExecWeightPacket M =
        make(dense, std::vector<float>(n + 1, 0.5f), {}, 0.0f);
    const RigExecWeightPacket N = make(dense, negative, {}, 0.0f);
    const std::vector<std::vector<const RigExecWeightPacket *>> cases = {
        {&A, &B},
        {&B, &A},
        {&A, &S, &C},
        {&S, &C},
        {&C, &S, &U},
        {&A},
        {&C},
        {},
        {&A, &I},
        {&A, &M},
        {&N, &A},
        {&U, &A, &S},
        {&S, &B, &A, &C, &U}};
    const std::pair<const char *, WeightCombineMode> modes[] = {
        {"multiply", WeightCombineMode::Multiply},
        {"add", WeightCombineMode::Add},
        {"subtract", WeightCombineMode::Subtract},
        {"max", WeightCombineMode::Max},
        {"min", WeightCombineMode::Min},
        {"average", WeightCombineMode::Average},
        {"overlay", WeightCombineMode::Overlay}};
    const std::pair<float, float> scales[] = {{1.0f, 0.0f}, {0.8f, 0.25f}};
    rigExecRig::PointWeights result;
    for (const auto &[token, mode] : modes)
        for (const bool clamped : {false, true}) {
            CombineWeightsPayload payload;
            payload.mode = mode;
            payload.clamp = clamped;
            for (const auto &inputs : cases)
                for (const uint32_t target : {uint32_t(0), uint32_t(n)})
                    for (const auto &[s, i] : scales) {
                        const RigExecWeightPacket native =
                            RigExecBuildCombineWeightPacket(
                                dense, clamped ? clamp : strict, TfToken(token),
                                inputs, target, s, i);
                        std::vector<rigExecRig::PointWeights> packed;
                        for (const RigExecWeightPacket *w : inputs)
                            packed.push_back(ToPointWeights(*w));
                        Combine node(payload, inputs.size());
                        std::string error;
                        const bool ran =
                            node.Run(packed, target, s, i, &result, &error);
                        CHECK(MatchesNative(native, ran, result, error));
                        if (!MatchesNative(native, ran, result, error))
                            std::printf("combine %s %zu inputs differs: %s\n",
                                        token, inputs.size(), error.c_str());
                    }
        }

    // Order matters: subtract of (A, B) is not of (B, A).
    CombineWeightsPayload subtract;
    subtract.mode = WeightCombineMode::Subtract;
    subtract.clamp = true;
    Combine pair(subtract, 2);
    rigExecRig::PointWeights ab, ba;
    CHECK(pair.Run({ToPointWeights(A), ToPointWeights(B)}, 0, 1.0f, 0.0f, &ab));
    CHECK(pair.Run({ToPointWeights(B), ToPointWeights(A)}, 0, 1.0f, 0.0f, &ba));
    CHECK(ab.valid && ba.valid &&
          std::memcmp(ab.values.Data(), ba.values.Data(), n * 4) != 0);

    // An upstream combine feeds the middle of a list.
    CombineWeightsPayload overlay;
    overlay.mode = WeightCombineMode::Overlay;
    overlay.clamp = true;
    Combine chained(subtract, overlay);
    const RigExecWeightPacket inner = RigExecBuildCombineWeightPacket(
        dense, clamp, TfToken("subtract"),
        std::vector<const RigExecWeightPacket *>{&B, &S}, n, 1.0f, 0.0f);
    const RigExecWeightPacket outer = RigExecBuildCombineWeightPacket(
        dense, clamp, TfToken("overlay"),
        std::vector<const RigExecWeightPacket *>{&C, &inner, &A}, n, 0.9f,
        0.1f);
    CHECK(inner.valid && outer.valid);
    CHECK(chained.Run({ToPointWeights(B), ToPointWeights(S), ToPointWeights(C),
                       ToPointWeights(A)},
                      uint32_t(n), 0.9f, 0.1f, &result));
    CHECK(MatchesNative(outer, true, result, std::string()));

    // Fields: folded as they are over the target count, as the field
    // resolver folds them, with no range policy.
    CombineWeightsPayload fields;
    fields.inputs = WeightCombineInputs::Fields;
    for (const auto &[token, mode] : modes) {
        fields.mode = mode;
        Combine node(fields, 3);
        const std::vector<float> *sources[] = {&b, &a, &negative};
        std::vector<float> expected;
        CHECK(RigExecCombineWeightFieldsStreamed(
            RigExecWeightCombine(int(mode)), 3, n,
            [&](size_t k, const float **data, size_t *size) {
                *data = sources[k]->data();
                *size = sources[k]->size();
                return true;
            },
            &expected));
        for (float &w : expected)
            w = (w + (1.0f - 2.0f * w) * 0.3f) * 1.7f;
        CHECK(
            node.Run({ToPointWeights(B), ToPointWeights(A), ToPointWeights(N)},
                     uint32_t(n), 1.7f, 0.3f, &result));
        CHECK(result.valid && SameWeights(expected, result.values));
        std::string error;
        CHECK(
            !node.Run({ToPointWeights(B), ToPointWeights(A), ToPointWeights(M)},
                      uint32_t(n), 1.0f, 0.0f, &result, &error));
        CHECK(error.find("disagree on element count") != std::string::npos);
    }
    Combine none(fields, 0);
    CHECK(none.Run({}, uint32_t(n), 1.0f, 0.0f, &result));
    CHECK(result.valid && result.values.Size() == n);
}

} // namespace

int
main()
{
    std::string registryError;
    if (!RigExecEnsureBuiltinRegistry(&registryError)) {
        std::printf("%s\n", registryError.c_str());
        return 1;
    }
    const Grid grid(9, 7);
    for (const bool simd : {true, false}) {
        g_useSimd = simd;
        TestStaleSettings(grid);
    }
    TestCombineWeights();
    if (failures) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    std::printf("ok\n");
    return 0;
}
