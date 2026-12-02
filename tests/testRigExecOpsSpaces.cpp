// The provider matrix, frame record and provider refresh ops evaluated
// through the core: the kernels' answers on hand-built frames, the
// fallbacks and record gates, and what fails compile or the evaluation;
// likewise the provider program's arithmetic and affine frame ops.
#include "rigExec/api/compile.h"
#include "rigExec/api/evaluator.h"
#include "rigExec/api/registry.h"
#include "rigExec/api/rigDesc.h"
#include "rigExecMath/affineFrameKernel.h"
#include "rigExecMath/providerMatrixKernel.h"
#include "rigExecMath/real.h"
#include "rigExecOps/space/providerOps.h"
#include "rigExecOps/space/spaceOps.h"
#include "rigExecRigTypes/rigTypes.h"

#include "opAllocationCount.h"

#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <vector>

using namespace rigExec;
using namespace rigExecOps;
using rigExecRig::PointFrame;
using rigExecStd::Mat3r;
using rigExecStd::Mat4r;
using rigExecStd::RigExecArray;
using rigExecStd::Vec3r;

namespace {
int failures = 0;
#define CHECK(value)                                                           \
    do {                                                                       \
        if (!(value)) {                                                        \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #value);       \
        }                                                                      \
    } while (0)

template <class T>
bool
SameBits(const T &a, const T &b)
{
    return std::memcmp(&a, &b, sizeof(T)) == 0;
}

bool
SameBits(const PointFrame &a, const PointFrame &b)
{
    return SameBits(a.points, b.points) && a.flags == b.flags;
}

/// One op node with the given inputs bound, compiled and ready to run.
struct Harness {
    std::unique_ptr<RigExecEvaluator> evaluator;
    std::vector<RigExecInputId> inputs;
    std::vector<RigExecOutputId> outputs;
    std::string error;

    Harness(const RigExecOpHandle &op, const void *payload,
            const std::vector<const RigExecPortHandle *> &ins,
            const std::vector<const RigExecPortHandle *> &outs)
    {
        RigExecRigDescBuilder b;
        const RigExecNodeId node = b.AddOp(op, payload);
        for (const RigExecPortHandle *port : ins)
            inputs.push_back(b.BindInput(node, *port));
        for (const RigExecPortHandle *port : outs)
            outputs.push_back(b.BindOutput(node, *port));
        auto desc = b.Build(&error);
        auto program = desc ? RigExecCompile(*desc, {}, &error) : nullptr;
        evaluator =
            program ? RigExecEvaluator::Create(program, {}, &error) : nullptr;
    }

    bool Run(const std::vector<const void *> &values)
    {
        if (!evaluator)
            return false;
        for (size_t i = 0; i < values.size(); ++i)
            if (!evaluator->SetInput(inputs[i], values[i], &error))
                return false;
        return evaluator->Evaluate(&error);
    }

    template <class T> T Out(size_t i) const
    {
        const void *value =
            evaluator ? evaluator->GetOutput(outputs[i]) : nullptr;
        return value ? *static_cast<const T *>(value) : T{};
    }
};

Mat4r
Translate(RigExecReal x, RigExecReal y, RigExecReal z)
{
    Mat4r m;
    m.SetIdentity();
    m._mtx[3][0] = x;
    m._mtx[3][1] = y;
    m._mtx[3][2] = z;
    return m;
}

PointFrame
Moved(RigExecReal x, RigExecReal y, RigExecReal z, uint32_t flags = 1)
{
    PointFrame frame;
    for (auto &point : frame.points)
        point = Vec3r(point[0] + x, point[1] + y, point[2] + z);
    frame.flags = flags;
    return frame;
}

bool
SameMatrix(const Mat4r &a, const Mat4r &b)
{
    return SameBits(a, b);
}

void
TestProviderMatrix()
{
    const PointFrame rest = Moved(0, 0, 0);
    const PointFrame unusableRest = Moved(0, 0, 0, 1 | 2);
    const PointFrame posed = Moved(1, 0, 0);
    const PointFrame base = Moved(0, 2, 0);
    const PointFrame invalid = Moved(1, 0, 0, 0);
    for (const bool joint : {false, true}) {
        ProviderMatrixPayload payload;
        payload.joint = joint;
        Harness h(ProviderMatrix(), &payload,
                  {&ProviderMatrixRest(), &ProviderMatrixFinal(),
                   &ProviderMatrixBase()},
                  {&ProviderMatrixOut()});
        CHECK(h.Run({&rest, &posed, &base}));
        CHECK(SameMatrix(h.Out<Mat4r>(0), Translate(1, 0, 0)));
        CHECK(h.Run({&rest, &invalid, &base}));
        CHECK(SameMatrix(h.Out<Mat4r>(0), Translate(0, 0, 0)));
        // An unusable rest falls back to rest -> base, a joint then to
        // base -> final.
        CHECK(h.Run({&unusableRest, &posed, &base}));
        CHECK(SameMatrix(h.Out<Mat4r>(0),
                         joint ? Translate(1, 0, 0) : Translate(0, 2, 0)));
        using F = RigExecProviderFrameT<Vec3r>;
        const Mat4r kernel = RigExecProviderFinalMatrixT<Mat3r, Vec3r, Mat4r>(
            F{unusableRest.points, true, true}, F{posed.points, true, false},
            F{base.points, true, false}, joint);
        CHECK(SameMatrix(h.Out<Mat4r>(0), kernel));
    }
    ProviderMatrixPayload basePayload;
    basePayload.posed = false;
    Harness h(ProviderMatrix(), &basePayload,
              {&ProviderMatrixRest(), &ProviderMatrixBase()},
              {&ProviderMatrixOut()});
    CHECK(h.Run({&rest, &base}));
    CHECK(SameMatrix(h.Out<Mat4r>(0), Translate(0, 2, 0)));
    CHECK(h.Run({&unusableRest, &base}));
    CHECK(SameMatrix(h.Out<Mat4r>(0), Translate(0, 0, 0)));
    const ProviderMatrixPayload posedPayload;
    Harness missing(ProviderMatrix(), &posedPayload,
                    {&ProviderMatrixRest(), &ProviderMatrixBase()},
                    {&ProviderMatrixOut()});
    CHECK(!missing.evaluator);
}

void
TestFrameMatrix()
{
    const PointFrame rest = Moved(0, 0, 0);
    const PointFrame frame = Moved(0, 0, 3);
    FrameMatrixPayload solver;
    solver.solverOutput = true;
    for (const int32_t position : {0, 1}) {
        solver.position = position;
        Harness h(
            FrameMatrix(), &solver,
            {&FrameMatrixRest(), &FrameMatrixFrame(), &FrameMatrixPresent()},
            {&FrameMatrixOut(), &FrameMatrixValid()});
        const uint8_t bits[] = {0, 1};
        const RigExecArray<uint8_t> present(bits, 2);
        CHECK(h.Run({&rest, &frame, &present}));
        CHECK(h.Out<uint8_t>(1) == (position == 1));
        CHECK(SameMatrix(h.Out<Mat4r>(0), position == 1 ? Translate(0, 0, 3)
                                                        : Translate(0, 0, 0)));
    }
    FrameMatrixPayload constraint;
    for (const int32_t target : {0, 1}) {
        constraint.target = target;
        Harness h(FrameMatrix(), &constraint,
                  {&FrameMatrixRest(), &FrameMatrixFrame(),
                   &FrameMatrixRecordAfter(), &FrameMatrixRecordEveryTarget()},
                  {&FrameMatrixOut(), &FrameMatrixValid()});
        const uint8_t yes = 1, no = 0;
        CHECK(h.Run({&rest, &frame, &yes, &no}));
        CHECK(h.Out<uint8_t>(1) == (target == 0));
        CHECK(h.Run({&rest, &frame, &yes, &yes}));
        CHECK(h.Out<uint8_t>(1) == 1);
        CHECK(h.Run({&rest, &frame, &no, &yes}));
        CHECK(h.Out<uint8_t>(1) == 0);
    }
    Harness missing(FrameMatrix(), &solver,
                    {&FrameMatrixRest(), &FrameMatrixFrame()},
                    {&FrameMatrixOut()});
    CHECK(!missing.evaluator);
}

void
TestProviderRefresh()
{
    const std::vector<const RigExecPortHandle *> ins = {
        &ProviderRefreshBase(),        &ProviderRefreshFinal(),
        &ProviderRefreshRaw(),         &ProviderRefreshCurrent(),
        &ProviderRefreshConstrained(), &ProviderRefreshCarryBase(),
        &ProviderRefreshCarryFinal(),  &ProviderRefreshBlockingParents()};
    const std::vector<const RigExecPortHandle *> outs = {
        &ProviderRefreshBaseOut(), &ProviderRefreshFinalOut(),
        &ProviderRefreshCarryBaseOut(), &ProviderRefreshCarryFinalOut()};
    ProviderRefreshPayload payload;
    payload.blockingCounts = {0, 1};
    Harness h(ProviderRefresh(), &payload, ins, outs);
    const PointFrame before = Moved(0, 0, 0), raw = Moved(0, 1, 0),
                     current = Moved(2, 0, 0);
    const PointFrame carries[] = {Moved(5, 0, 0), Moved(0, 5, 0)};
    const RigExecArray<PointFrame> carry(carries, 2);
    const Mat4r parents[] = {Translate(0, 0, 0)};
    const RigExecArray<Mat4r> blocking(parents, 1);
    const uint8_t no[] = {0}, yes[] = {0, 1};
    const RigExecArray<uint8_t> none(no, 1), constrained(yes, 2);
    CHECK(h.Run(
        {&before, &before, &raw, &current, &none, &carry, &carry, &blocking}));
    CHECK(SameBits(h.Out<PointFrame>(0), raw));
    CHECK(SameBits(h.Out<PointFrame>(1), current));
    const auto carried = h.Out<RigExecArray<PointFrame>>(3);
    CHECK(carried.Size() == 2);
    CHECK(carried.Size() == 2 && carried[0].points[0][0] == 7);
    CHECK(carried.Size() == 2 && carried[1].points[0][0] == 2 &&
          carried[1].points[0][1] == 5);
    // A parent space off identity holds its descendant in place.
    const Mat4r moved[] = {Translate(0, 0, 1)};
    const RigExecArray<Mat4r> held(moved, 1);
    CHECK(h.Run(
        {&before, &before, &raw, &current, &none, &carry, &carry, &held}));
    const auto kept = h.Out<RigExecArray<PointFrame>>(3);
    CHECK(kept.Size() == 2 && SameBits(kept[1], carries[1]));
    CHECK(h.Run({&before, &before, &raw, &current, &constrained, &carry, &carry,
                 &blocking}));
    CHECK(SameBits(h.Out<PointFrame>(0), before));
    CHECK(SameBits(h.Out<PointFrame>(1), before));
    // A degenerate current frame keeps the refreshed base and the entering
    // current; a non-finite one is an error.
    const PointFrame degenerate = Moved(2, 0, 0, 1 | 2);
    CHECK(h.Run({&before, &before, &raw, &degenerate, &none, &carry, &carry,
                 &blocking}));
    CHECK(SameBits(h.Out<PointFrame>(0), raw));
    CHECK(SameBits(h.Out<PointFrame>(1), before));
    PointFrame nonFinite = current;
    nonFinite.points[0][0] = std::numeric_limits<RigExecReal>::quiet_NaN();
    CHECK(!h.Run({&before, &before, &raw, &nonFinite, &none, &carry, &carry,
                  &blocking}));
    CHECK(h.error.find("ProviderRefresh") != std::string::npos);
    PointFrame moving = current;
    std::string steadyError;
    CHECK(opAllocationCount::SteadyFrameAllocations(
              ProviderRefresh(), &payload, ins,
              {&before, &before, &raw, &current, &none, &carry, &carry,
               &blocking},
              ProviderRefreshFinalOut(), 3,
              [&](int frame) {
                  moving =
                      Moved(RigExecReal(2.0) + RigExecReal(0.25) * frame, 0, 0);
                  return &moving;
              },
              &steadyError) == 0);
    payload.blockingCounts = {0, 0, 0};
    Harness mismatch(ProviderRefresh(), &payload, ins, outs);
    CHECK(mismatch.evaluator);
    CHECK(!mismatch.Run(
        {&before, &before, &raw, &current, &none, &carry, &carry, &blocking}));
}

void
TestProviderArithmetic()
{
    using K = rigExec::RigExecProviderOpKind;
    const std::vector<const RigExecPortHandle *> ins = {
        &ProviderArithmeticMatrices(), &ProviderArithmeticAuthoritative(),
        &ProviderArithmeticFrames(),   &ProviderArithmeticScalars(),
        &ProviderArithmeticVectors(),  &ProviderArithmeticOrders(),
        &ProviderArithmeticResets()};
    const std::vector<const RigExecPortHandle *> outs = {
        &ProviderArithmeticMatrix(), &ProviderArithmeticFrame(),
        &ProviderArithmeticAuthoritativeOut()};
    const RigExecArray<Mat4r> noMatrices;
    const RigExecArray<uint8_t> noFlags;
    const RigExecArray<PointFrame> noFrames;
    const RigExecArray<RigExecReal> noScalars;
    const RigExecArray<Vec3r> noVectors;
    const RigExecArray<int32_t> noOrders;
    ProviderArithmeticPayload payload;

    // Avar channels: absent units read 1, absent scale and rotation 0.
    payload.kind = K::AvarMatrix;
    payload.slots = {-1, 0, 1, 2};
    Harness avars(ProviderArithmetic(), &payload, ins, outs);
    const RigExecReal xyz[] = {1, 2, 3};
    const RigExecArray<RigExecReal> translate(xyz, 3);
    CHECK(avars.Run({&noMatrices, &noFlags, &noFrames, &translate, &noVectors,
                     &noOrders, &noFlags}));
    CHECK(SameMatrix(avars.Out<Mat4r>(0), Translate(1, 2, 3)));
    CHECK(avars.Out<uint8_t>(2) == 0);
    CHECK(ProviderPackOrder("XYZ") != 0 && ProviderPackOrder("xy") == 0);

    // An authoritative authored space wins over its connection, a
    // connection over an unauthoritative authored space.
    payload.kind = K::SpaceExpression;
    payload.slots = {0, 1, -1};
    Harness space(ProviderArithmetic(), &payload, ins, outs);
    const Mat4r pair[] = {Translate(1, 0, 0), Translate(0, 2, 0)};
    const RigExecArray<Mat4r> matrices(pair, 2);
    const uint8_t authoredFlags[] = {1, 0}, connectedFlags[] = {0, 0};
    const RigExecArray<uint8_t> authored(authoredFlags, 2),
        connected(connectedFlags, 2);
    CHECK(space.Run({&matrices, &authored, &noFrames, &noScalars, &noVectors,
                     &noOrders, &noFlags}));
    CHECK(SameMatrix(space.Out<Mat4r>(0), pair[0]));
    CHECK(space.Out<uint8_t>(2) == 1);
    CHECK(space.Run({&matrices, &connected, &noFrames, &noScalars, &noVectors,
                     &noOrders, &noFlags}));
    CHECK(SameMatrix(space.Out<Mat4r>(0), pair[1]));
    payload.slots = {0, -1, -1};
    Harness authoredOnly(ProviderArithmetic(), &payload, ins, outs);
    CHECK(authoredOnly.Run({&matrices, &connected, &noFrames, &noScalars,
                            &noVectors, &noOrders, &noFlags}));
    CHECK(SameMatrix(authoredOnly.Out<Mat4r>(0), pair[0]));
    CHECK(authoredOnly.Out<uint8_t>(2) == 0);

    payload.kind = K::MatrixToFrame;
    payload.slots = {1};
    Harness toFrame(ProviderArithmetic(), &payload, ins, outs);
    CHECK(toFrame.Run({&matrices, &noFlags, &noFrames, &noScalars, &noVectors,
                       &noOrders, &noFlags}));
    const PointFrame published = toFrame.Out<PointFrame>(1);
    CHECK(SameBits(published.points, Moved(0, 2, 0).points) &&
          published.flags == 1);

    // A reset ends the walk up the ancestors.
    payload.kind = K::RelativeXform;
    payload.slots = {0, 0, 1};
    Harness relative(ProviderArithmetic(), &payload, ins, outs);
    const uint8_t resetFlags[] = {1};
    const RigExecArray<uint8_t> resets(resetFlags, 1);
    CHECK(relative.Run({&matrices, &noFlags, &noFrames, &noScalars, &noVectors,
                        &noOrders, &resets}));
    CHECK(SameMatrix(relative.Out<Mat4r>(0), pair[0]));

    // An input absent this frame: a connection falls back to the authored
    // space, and a missing source is named as the unavailable input.
    std::vector<const RigExecPortHandle *> presentIns = ins, presentOuts = outs;
    presentIns.push_back(&ProviderArithmeticPresent());
    presentOuts.push_back(&ProviderArithmeticUnavailable());
    payload.kind = K::SpaceExpression;
    payload.slots = {0, 1, -1};
    Harness fallback(ProviderArithmetic(), &payload, presentIns, presentOuts);
    const uint8_t connectionAbsent[] = {1, 0, 1};
    const RigExecArray<uint8_t> absentConnection(connectionAbsent, 3);
    CHECK(fallback.Run({&matrices, &connected, &noFrames, &noScalars,
                        &noVectors, &noOrders, &noFlags, &absentConnection}));
    CHECK(SameMatrix(fallback.Out<Mat4r>(0), pair[0]));
    CHECK(fallback.Out<uint8_t>(2) == 0);
    CHECK(fallback.Out<int32_t>(3) == -1);
    payload.kind = K::MatrixToFrame;
    payload.slots = {1};
    Harness missing(ProviderArithmetic(), &payload, presentIns, presentOuts);
    const uint8_t sourceAbsent[] = {0};
    const RigExecArray<uint8_t> absentSource(sourceAbsent, 1);
    CHECK(missing.Run({&matrices, &noFlags, &noFrames, &noScalars, &noVectors,
                       &noOrders, &noFlags, &absentSource}));
    CHECK(missing.Out<int32_t>(3) == 0);

    // Compile errors: a kind that is a lookup, a missing local.
    payload.kind = K::Attribute;
    payload.slots = {0, 1};
    Harness attribute(ProviderArithmetic(), &payload, ins, outs);
    CHECK(!attribute.evaluator);
    payload.kind = K::RelativeXform;
    payload.slots = {-1, 0};
    Harness gap(ProviderArithmetic(), &payload, ins, outs);
    CHECK(!gap.evaluator);
    // A slot past its list fails the evaluation.
    payload.kind = K::FrameToSpace;
    payload.slots = {3};
    Harness past(ProviderArithmetic(), &payload, ins, outs);
    CHECK(past.evaluator);
    CHECK(!past.Run({&noMatrices, &noFlags, &noFrames, &noScalars, &noVectors,
                     &noOrders, &noFlags}));
}

void
TestAffineFrame()
{
    const std::vector<const RigExecPortHandle *> ins = {
        &AffineFrameMatrices(),    &AffineFrameDoubles(),
        &AffineFrameBools(),       &AffineFrameInts(),
        &AffineFrameVectors(),     &AffineFrameIntVectors(),
        &AffineFrameIntItems(),    &AffineFrameDoubleItems(),
        &AffineFrameMatrixItems(), &AffineFrameItemSpans(),
        &AffineFrameFrames()};
    const RigExecArray<Mat4r> noMatrices;
    const RigExecArray<RigExecReal> noDoubles;
    const RigExecArray<uint8_t> noBools;
    const RigExecArray<int32_t> noInts;
    const RigExecArray<Vec3r> noVectors;
    const RigExecArray<rigExecStd::Vec3i> noIntVectors;

    // Copy frame: the source relation, everything else at its default.
    AffineFramePayload payload;
    payload.kind = 0;
    payload.slots = {-1, -1, 0};
    Harness copy(AffineFrame(), &payload, ins, {&AffineFrameOut()});
    const PointFrame sources[] = {Moved(1, 2, 3)};
    const RigExecArray<PointFrame> frames(sources, 1);
    CHECK(copy.Run({&noMatrices, &noDoubles, &noBools, &noInts, &noVectors,
                    &noIntVectors, &noInts, &noDoubles, &noMatrices, &noInts,
                    &frames}));
    CHECK(SameMatrix(copy.Out<Mat4r>(0), Translate(1, 2, 3)));
    // Preserving the location keeps the incoming translation.
    payload.slots = {0, 0, 0};
    Harness keep(AffineFrame(), &payload, ins, {&AffineFrameOut()});
    const Mat4r incomings[] = {Translate(9, 8, 7)};
    const RigExecArray<Mat4r> incoming(incomings, 1);
    const uint8_t preserve[] = {1};
    const RigExecArray<uint8_t> preserveLocation(preserve, 1);
    CHECK(keep.Run({&incoming, &noDoubles, &preserveLocation, &noInts,
                    &noVectors, &noIntVectors, &noInts, &noDoubles, &noMatrices,
                    &noInts, &frames}));
    CHECK(SameMatrix(keep.Out<Mat4r>(0), Translate(9, 8, 7)));

    // An Armature blend whose target arrays disagree fails the evaluation.
    const auto &constraint = rigExec::RigExecAffineFrameTypes[5];
    payload.kind = 5;
    payload.slots.assign(constraint.attributeCount + constraint.relationCount,
                         -1);
    payload.slots[3] = 0;
    payload.slots[8] = 0;
    payload.texts = {"ARMATURE_BLEND"};
    Harness armature(AffineFrame(), &payload, ins, {&AffineFrameOut()});
    CHECK(armature.evaluator);
    const RigExecReal weights[] = {1};
    const RigExecArray<RigExecReal> weightItems(weights, 1);
    const int32_t span[] = {0, 1};
    const RigExecArray<int32_t> spans(span, 2);
    CHECK(!armature.Run({&noMatrices, &noDoubles, &noBools, &noInts, &noVectors,
                         &noIntVectors, &noInts, &weightItems, &noMatrices,
                         &spans, &frames}));
    CHECK(armature.error.find("Armature") != std::string::npos);

    // An unknown expression and a layout of the wrong size do not compile.
    payload.kind = 9;
    Harness unknown(AffineFrame(), &payload, ins, {&AffineFrameOut()});
    CHECK(!unknown.evaluator);
    payload.kind = 0;
    payload.slots = {-1, -1};
    payload.texts.clear();
    Harness shortLayout(AffineFrame(), &payload, ins, {&AffineFrameOut()});
    CHECK(!shortLayout.evaluator);
}

// The answer of a provider value: an authoritative first candidate or the
// only one answers, else the second with authority; a chosen candidate that
// holds no value answers none and keeps its blocked flag.
void
TestProviderSelect()
{
    const std::vector<const RigExecPortHandle *> ins = {
        &ProviderSelectPresent(), &ProviderSelectAuthoritative(),
        &ProviderSelectBlocked()};
    const std::vector<const RigExecPortHandle *> outs = {
        &ProviderSelectSelected(), &ProviderSelectAuthoritativeOut(),
        &ProviderSelectBlockedOut()};
    Harness select(ProviderSelect(), nullptr, ins, outs);
    CHECK(select.evaluator);
    const auto run = [&](std::vector<uint8_t> present,
                         std::vector<uint8_t> authoritative,
                         std::vector<uint8_t> blocked) {
        const RigExecArray<uint8_t> p(present.data(), present.size()),
            a(authoritative.data(), authoritative.size()),
            b(blocked.data(), blocked.size());
        return select.Run({&p, &a, &b});
    };
    CHECK(run({1}, {0}, {1}));
    CHECK(select.Out<int32_t>(0) == 0);
    CHECK(select.Out<uint8_t>(1) == 0 && select.Out<uint8_t>(2) == 1);
    CHECK(run({1}, {1}, {0}));
    CHECK(select.Out<int32_t>(0) == 0 && select.Out<uint8_t>(1) == 1);
    CHECK(run({1, 1}, {1, 0}, {0, 1}));
    CHECK(select.Out<int32_t>(0) == 0);
    CHECK(select.Out<uint8_t>(1) == 1 && select.Out<uint8_t>(2) == 0);
    CHECK(run({1, 1}, {0, 0}, {0, 1}));
    CHECK(select.Out<int32_t>(0) == 1);
    CHECK(select.Out<uint8_t>(1) == 1 && select.Out<uint8_t>(2) == 1);
    CHECK(run({1, 0}, {0, 0}, {0, 1}));
    CHECK(select.Out<int32_t>(0) == -1);
    CHECK(select.Out<uint8_t>(1) == 0 && select.Out<uint8_t>(2) == 1);
    CHECK(!run({}, {}, {}));
    CHECK(select.error.find("ProviderSelect") != std::string::npos);
    CHECK(!run({1, 1, 1}, {0, 0, 0}, {0, 0, 0}));
    CHECK(!run({1, 1}, {0}, {0, 0}));
}

} // namespace

int
main()
{
    std::vector<std::string> errors;
    if (!RigExecRegistry::Initialize(RigExecLinkedRegistrations(), &errors)) {
        for (const std::string &e : errors)
            std::printf("%s\n", e.c_str());
        return 1;
    }
    TestProviderMatrix();
    TestFrameMatrix();
    TestProviderRefresh();
    TestProviderArithmetic();
    TestAffineFrame();
    TestProviderSelect();
    if (failures) {
        std::printf("%d failures\n", failures);
        return 1;
    }
    std::printf("ok\n");
    return 0;
}
