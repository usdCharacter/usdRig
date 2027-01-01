// An evaluator that let go of its stage (ReleaseStage) hears nothing more of
// it, keeps neither it nor a layer alive, and is destroyed on another thread,
// with a snapshot of its program, while this one writes the layers the stage
// was made of. So is a session with the shapes that are sculpted on it.
#include "rigExec/api/frozenContext.h"
#include "rigExec/api/posedShape.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/api/roomRefill.h"
#include "rigExecAuthoring/poseAuthoring.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecShapeStage.h"

#include "pxr/base/gf/quatf.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/sdf/layer.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <utility>

using namespace rigExec;
using namespace rigExecTest;

PXR_NAMESPACE_USING_DIRECTIVE

static int failures = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
        }                                                                      \
    } while (0)

namespace {

// The layer of a rig with one shape, and the shape's offsets.
SdfLayerRefPtr
MakeLayer(SdfPath *offsets, const ShapeStageOptions &options = {})
{
    const UsdStageRefPtr stage = ShapeStage(options);
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    const SdfPath shape = RigExecCreateShape(stage, mover, "Shape");
    CHECK(!shape.IsEmpty());
    *offsets =
        RigExecListShapes(stage, mover)[0].samples[0].source.AppendProperty(
            TfToken("offsets"));
    const UsdPrim prim = stage->GetPrimAtPath(offsets->GetPrimPath());
    CHECK(prim.GetAttribute(TfToken("pointIndices")).Set(VtIntArray{3, 4}));
    CHECK(stage->GetAttributeAtPath(*offsets).Set(
        VtVec3fArray{GfVec3f(0, 1, 0), GfVec3f(0, 2, 0)}));
    const SdfLayerRefPtr layer = SdfLayer::CreateAnonymous(".usda");
    layer->TransferContent(stage->GetRootLayer());
    return layer;
}

std::unique_ptr<RigExecRigEvaluator>
Evaluated(const UsdStageRefPtr &stage)
{
    auto evaluator = std::make_unique<RigExecRigEvaluator>(stage, kShapeRig);
    evaluator->SetEditRoom(true);
    CHECK(evaluator->Compile());
    CHECK(evaluator->Evaluate(UsdTimeCode::Default()).valid);
    return evaluator;
}

// Neither the stage nor a layer lives for the evaluator, and an edit made
// after it let go is no edit to it.
void
TestNothingIsHeld()
{
    SdfPath offsets;
    SdfLayerRefPtr layer = MakeLayer(&offsets);
    UsdStageRefPtr stage = UsdStage::Open(layer);
    const auto evaluator = Evaluated(stage);
    std::shared_ptr<const RigExecFrozenProgram> frozen;
    std::string error;
    CHECK(RigExecFreezeProgram(*evaluator, &frozen, &error));
    const uint64_t serial = evaluator->GetStageEditSerial();
    evaluator->ReleaseStage();
    CHECK(stage->GetAttributeAtPath(offsets).Set(
        VtVec3fArray{GfVec3f(0, 3, 0), GfVec3f(0, 4, 0)}));
    CHECK(evaluator->GetStageEditSerial() == serial);
    const UsdStagePtr weakStage = stage;
    const SdfLayerHandle weakLayer = layer;
    stage.Reset();
    CHECK(!weakStage);
    layer.Reset();
    CHECK(!weakLayer);
    // Once more is nothing more.
    evaluator->ReleaseStage();
    // A call made all the same is refused, and says why.
    std::vector<std::string> errors;
    CHECK(!evaluator->Compile(&errors) && errors.size() == 1);
    const RigExecRigPose none = evaluator->Evaluate(UsdTimeCode::Default());
    CHECK(!none.valid && none.diagnostics.size() == 1);
    CHECK(!evaluator->TakeUpEdits());
}

// Two stages over one layer: one evaluator goes while the other's stage is
// edited and evaluated.
void
TestDestroyedBesideEdits()
{
    SdfPath offsets;
    const SdfLayerRefPtr layer = MakeLayer(&offsets);
    const UsdStageRefPtr kept = UsdStage::Open(layer);
    const auto other = Evaluated(kept);
    double longest = 0.0;
    for (int round = 0; round < 300; ++round) {
        UsdStageRefPtr stage = UsdStage::Open(layer);
        auto evaluator = Evaluated(stage);
        std::shared_ptr<const RigExecFrozenProgram> frozen;
        std::string error;
        CHECK(RigExecFreezeProgram(*evaluator, &frozen, &error));
        const auto from = std::chrono::steady_clock::now();
        evaluator->ReleaseStage();
        const std::chrono::duration<double, std::milli> took =
            std::chrono::steady_clock::now() - from;
        longest = std::max(longest, took.count());
        // Every other round the stage outlives the evaluator.
        if (round % 2)
            stage.Reset();
        std::atomic<bool> gone{false};
        std::thread closing([&gone, mine = std::move(evaluator),
                             snapshot = std::move(frozen)]() mutable {
            mine.reset();
            snapshot.reset();
            gone = true;
        });
        int edits = 0;
        do {
            const float height = float(round) + 0.001f * float(edits);
            CHECK(kept->GetAttributeAtPath(offsets).Set(
                VtVec3fArray{GfVec3f(0, height, 0), GfVec3f(0, 2, 0)}));
            const SdfPath prim("/Char/Geom/Note");
            if (edits % 2)
                kept->RemovePrim(prim);
            else
                kept->DefinePrim(prim, TfToken("Scope"));
            std::string text;
            layer->ExportToString(&text);
            ++edits;
        } while (!gone);
        closing.join();
        kept->RemovePrim(SdfPath("/Char/Geom/Note"));
        if (round % 50 == 0)
            CHECK(other->Evaluate(UsdTimeCode::Default()).valid);
    }
    std::printf("  the longest ReleaseStage: %.3f ms\n", longest);
}

// An edit of the stage undoes what a shape prepared, until its session let go.
void
TestShapesHearNothing()
{
    SdfPath offsets;
    const SdfLayerRefPtr layer = MakeLayer(&offsets);
    const UsdStageRefPtr stage = UsdStage::Open(layer);
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    const SdfPath shape = mover.AppendChild(TfToken("Shape"));
    CHECK(
        stage
            ->GetAttributeAtPath(shape.AppendProperty(TfToken("inputs:weight")))
            .Set(1.0f));
    std::string reason;
    const auto session = RigExecSculptSession::Open(stage, kShapeRig, &reason);
    CHECK(session);
    if (!session)
        return;
    const SdfPath sample = shape.AppendChild(TfToken("Full"));
    const auto a = RigExecPosedShape::Open(session, sample, &reason);
    const auto b = RigExecPosedShape::Open(session, sample, &reason);
    CHECK(a && b && a->Measure({}).ok && b->Measure({}).ok);
    if (!a || !b)
        return;
    const auto prepare = [&] {
        CHECK(a->PrepareScaled() && b->PrepareScaled());
        CHECK(a->IsScaledPrepared() && b->IsScaledPrepared());
    };
    const auto edit = [&](float height) {
        CHECK(stage->GetAttributeAtPath(offsets).Set(
            VtVec3fArray{GfVec3f(0, height, 0), GfVec3f(0, 2, 0)}));
    };
    prepare();
    edit(3.0f);
    CHECK(!a->IsScaledPrepared() && !b->IsScaledPrepared());
    prepare();
    session->ReleaseStage();
    edit(4.0f);
    CHECK(a->IsScaledPrepared() && b->IsScaledPrepared());
}

// Adds poses until the session's room is low and a worker makes it anew.
bool
BeginRefill(const UsdStageRefPtr &stage, const SdfPath &mover,
            RigExecSculptSession *session)
{
    for (int k = 0; k < 40; ++k) {
        if (session->GetRoomRefill().Begin(UsdTimeCode::Default()))
            return true;
        RigExecNewPose pose;
        pose.driver = kShapeElbow;
        const float half = 0.02f + 0.02f * float(k);
        pose.rotation = GfQuatf(std::cos(half), 0, 0, std::sin(half));
        pose.name = "Pose" + std::to_string(k);
        RigExecAddPose(stage, kShapeRig, pose, mover);
        CHECK(session->Prepare());
    }
    std::printf("  no refill: %s\n", session->GetSpliceRefusal().c_str());
    return false;
}

// The same for a session with two shapes on it, some while their room is
// made anew: each goes on a thread of its own.
void
TestSessionDestroyedBesideEdits()
{
    SdfPath offsets;
    // Edits are taken up, and so use the room, on a mesh of several groups.
    ShapeStageOptions large;
    large.columns = 129;
    large.rows = 65;
    const SdfLayerRefPtr made = MakeLayer(&offsets),
                         grouped = MakeLayer(&offsets, large);
    double longest = 0.0;
    int refills = 0;
    for (int round = 0; round < 300; ++round) {
        const bool refill = round % 15 == 0;
        SdfLayerRefPtr layer = SdfLayer::CreateAnonymous(".usda");
        layer->TransferContent(refill ? grouped : made);
        UsdStageRefPtr stage = UsdStage::Open(layer);
        const SdfPath mover =
            RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
        const SdfPath shape = mover.AppendChild(TfToken("Shape"));
        CHECK(stage
                  ->GetAttributeAtPath(
                      shape.AppendProperty(TfToken("inputs:weight")))
                  .Set(1.0f));
        std::string reason;
        auto session = RigExecSculptSession::Open(stage, kShapeRig, &reason);
        CHECK(session);
        if (!session)
            return;
        const SdfPath sample = shape.AppendChild(TfToken("Full"));
        auto a = RigExecPosedShape::Open(session, sample, &reason);
        auto b = RigExecPosedShape::Open(session, sample, &reason);
        CHECK(a && b && a->Measure({}).ok && b->Measure({}).ok);
        if (refill) {
            const bool begun = BeginRefill(stage, mover, session.get());
            CHECK(begun);
            refills += begun;
            std::this_thread::sleep_for(std::chrono::microseconds(150 * round));
            if (round % 4 == 0)
                std::thread([&] { session->GetRoomRefill().Cancel(); }).join();
        }
        const auto from = std::chrono::steady_clock::now();
        session->ReleaseStage();
        const std::chrono::duration<double, std::milli> took =
            std::chrono::steady_clock::now() - from;
        longest = std::max(longest, took.count());
        CHECK(!session->GetStage());
        session->ReleaseStage();
        // Its private stage held the layer as well.
        const UsdStagePtr weakStage = stage;
        const SdfLayerHandle weakLayer = layer;
        if (round % 2) {
            stage.Reset();
            CHECK(!weakStage);
            layer.Reset();
            CHECK(!weakLayer);
            layer = made;
            stage = UsdStage::Open(layer);
        }
        std::atomic<int> left{3};
        std::thread first([&left, mine = std::move(a)]() mutable {
            mine.reset();
            --left;
        });
        std::thread second([&left, mine = std::move(b)]() mutable {
            mine.reset();
            --left;
        });
        std::thread third([&left, mine = std::move(session)]() mutable {
            mine.reset();
            --left;
        });
        int edits = 0;
        do {
            const float height = float(round) + 0.001f * float(edits++);
            CHECK(stage->GetAttributeAtPath(offsets).Set(
                VtVec3fArray{GfVec3f(0, height, 0), GfVec3f(0, 2, 0)}));
            const SdfPath prim("/Char/Geom/Note");
            stage->DefinePrim(prim, TfToken("Scope"));
            stage->RemovePrim(prim);
        } while (left);
        first.join();
        second.join();
        third.join();
    }
    std::printf("  the longest ReleaseStage of a session: %.3f ms; %d with a "
                "refill\n",
                longest, refills);
}

} // namespace

int
main()
{
    if (PlugRegistry::GetInstance()
            .RegisterPlugins(TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR))
            .empty()) {
        std::printf("FATAL: no schema plugin at %s\n",
                    RIGEXEC_SCHEMA_RESOURCE_DIR);
        return 2;
    }
    TestNothingIsHeld();
    TestDestroyedBesideEdits();
    TestShapesHearNothing();
    TestSessionDestroyedBesideEdits();
    std::printf("testRigExecReleaseStage: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
