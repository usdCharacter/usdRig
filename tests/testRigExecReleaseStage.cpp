// An evaluator that let go of its stage (ReleaseStage) hears nothing more of
// it, keeps neither it nor a layer alive, and is destroyed on another thread,
// with a snapshot of its program, while this one writes the layers the stage
// was made of.
#include "rigExec/api/frozenContext.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/sdf/layer.h"

#include <algorithm>
#include <atomic>
#include <chrono>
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
MakeLayer(SdfPath *offsets)
{
    const UsdStageRefPtr stage = ShapeStage(ShapeStageOptions());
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
    std::printf("testRigExecReleaseStage: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
