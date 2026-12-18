// A RigExecFrameMeasure prim translates to a measure descriptor: the
// payload, the provider slots it reads and the phase each rel reads at. A
// driven output, a non-provider target, a missing or doubled source, an
// unknown operation or a phase a Matrix lookup cannot express each refuses
// the compile, naming the prim.
#include "rigExecScene/measureSceneTranslation.h"
#include "rigExecScene/sceneDescriptors.h"
#include "rigExecScene/usdSceneAccess.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/base/gf/vec3d.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/vt/types.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usd/stage.h"

#include <cstdio>
#include <functional>
#include <string>

using namespace rigExec;

namespace {
int failures = 0;
#define CHECK(value)                                                           \
    do {                                                                       \
        if (!(value)) {                                                        \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #value);       \
        }                                                                      \
    } while (0)

const SdfPath kRig("/Rig");
const SdfPath kMeasure("/Rig/measure");

/// A rig with one joint, one control, one non-provider prim and a frame
/// measure authored by \p author, captured once.
struct Scene {
    UsdStageRefPtr stage = UsdStage::CreateInMemory();
    RigExecSceneDescriptors descriptors;
    std::string error;

    explicit Scene(const std::function<void(UsdPrim)> author = {})
    {
        stage->DefinePrim(kRig, TfToken("RigExecRoot"));
        stage->DefinePrim(SdfPath("/Rig/joint"), TfToken("RigExecJoint"));
        stage->DefinePrim(SdfPath("/Rig/control"), TfToken("RigExecControl"));
        stage->DefinePrim(SdfPath("/Rig/other"), TfToken("RigExecPose"));
        const auto measure =
            stage->DefinePrim(kMeasure, TfToken("RigExecFrameMeasure"));
        if (author)
            author(measure);
        const RigExecUsdSceneAccess access(stage);
        CHECK(RigExecCaptureSceneDescriptors(
            access, kRig, {UsdTimeCode::Default()}, &descriptors, &error));
    }

    bool Translate(RigExecSceneMeasureDescriptor *out)
    {
        error.clear();
        return RigExecTranslateSceneMeasure(descriptors, kMeasure, out, &error);
    }
};

/// The happy-path author: one source at final, one reference at base, and
/// every payload field authored.
void
Author(UsdPrim measure)
{
    measure
        .CreateAttribute(TfToken("rigExec:operation"), SdfValueTypeNames->Token)
        .Set(TfToken("translateX"));
    measure
        .CreateAttribute(TfToken("rigExec:measureAxis"),
                         SdfValueTypeNames->Token)
        .Set(TfToken("y"));
    measure
        .CreateAttribute(TfToken("rigExec:rotateOrder"),
                         SdfValueTypeNames->Token)
        .Set(TfToken("ZYX"));
    measure
        .CreateAttribute(TfToken("rigExec:elementRow"), SdfValueTypeNames->Int)
        .Set(1);
    measure
        .CreateAttribute(TfToken("rigExec:elementColumn"),
                         SdfValueTypeNames->Int)
        .Set(2);
    measure
        .CreateAttribute(TfToken("rigExec:sourcePoint"),
                         SdfValueTypeNames->Double3)
        .Set(GfVec3d(1, 2, 3));
    measure
        .CreateAttribute(TfToken("rigExec:referencePoint"),
                         SdfValueTypeNames->Double3)
        .Set(GfVec3d(4, 5, 6));
    auto source = measure.CreateRelationship(TfToken("rigExec:source"));
    source.SetTargets(SdfPathVector{SdfPath("/Rig/joint")});
    source.SetMetadata(TfToken("rigExecReadPhase"), std::string("final"));
    auto reference = measure.CreateRelationship(TfToken("rigExec:reference"));
    reference.SetTargets(SdfPathVector{SdfPath("/Rig/control")});
}

void
TestTranslates()
{
    Scene scene(Author);
    CHECK(scene.error.empty());
    RigExecSceneMeasureDescriptor descriptor;
    CHECK(scene.Translate(&descriptor));
    CHECK(descriptor.path == kMeasure);
    CHECK(descriptor.output ==
          kMeasure.AppendProperty(TfToken(SchemaAttrText::outputsValue)));
    CHECK(descriptor.payload.op ==
          rigExecOps::RigExecFrameMeasureOp::TranslateX);
    CHECK(descriptor.payload.axis == 1);
    CHECK(descriptor.payload.order == 5);
    CHECK(descriptor.payload.elementRow == 1);
    CHECK(descriptor.payload.elementColumn == 2);
    CHECK(descriptor.payload.sourcePoint[0] == 1.0 &&
          descriptor.payload.sourcePoint[1] == 2.0 &&
          descriptor.payload.sourcePoint[2] == 3.0);
    CHECK(descriptor.payload.referencePoint[0] == 4.0 &&
          descriptor.payload.referencePoint[1] == 5.0 &&
          descriptor.payload.referencePoint[2] == 6.0);
    CHECK(descriptor.source == SdfPath("/Rig/joint"));
    CHECK(descriptor.sourcePhase == RigExecSceneFinalPhase);
    CHECK(descriptor.hasReference);
    CHECK(descriptor.reference == SdfPath("/Rig/control"));
    CHECK(descriptor.referencePhase == RigExecSceneBasePhase);
}

/// The schema fallbacks: no authored settings, an undeclared source phase.
void
TestFallbacks()
{
    Scene scene([](UsdPrim measure) {
        auto source = measure.CreateRelationship(TfToken("rigExec:source"));
        source.SetTargets(SdfPathVector{SdfPath("/Rig/joint")});
    });
    CHECK(scene.error.empty());
    RigExecSceneMeasureDescriptor descriptor;
    CHECK(scene.Translate(&descriptor));
    CHECK(descriptor.payload.op == rigExecOps::RigExecFrameMeasureOp::Distance);
    CHECK(descriptor.payload.axis == 0);
    CHECK(descriptor.payload.order == 0);
    CHECK(descriptor.payload.elementRow == 0);
    CHECK(descriptor.payload.elementColumn == 0);
    CHECK(!descriptor.hasReference);
    CHECK(descriptor.sourcePhase == RigExecSceneBasePhase);
}

/// Every refusal names the measure prim.
void
TestRefusals()
{
    struct Case {
        const char *what;
        std::function<void(UsdPrim)> author;
    };
    const Case cases[] = {
        {"driven output",
         [](UsdPrim measure) {
             Author(measure);
             measure
                 .CreateAttribute(TfToken("outputs:value"),
                                  SdfValueTypeNames->Double)
                 .AddConnection(SdfPath("/Rig/control.value"));
         }},
        {"non-provider source",
         [](UsdPrim measure) {
             Author(measure);
             measure.GetRelationship(TfToken("rigExec:source"))
                 .SetTargets(SdfPathVector{SdfPath("/Rig/other")});
         }},
        {"non-provider reference",
         [](UsdPrim measure) {
             Author(measure);
             measure.GetRelationship(TfToken("rigExec:reference"))
                 .SetTargets(SdfPathVector{SdfPath("/Rig/other")});
         }},
        {"preceding phase",
         [](UsdPrim measure) {
             Author(measure);
             measure.GetRelationship(TfToken("rigExec:source"))
                 .SetMetadata(TfToken("rigExecReadPhase"),
                              std::string("preceding"));
         }},
        {"checkpoint phase",
         [](UsdPrim measure) {
             Author(measure);
             measure.GetRelationship(TfToken("rigExec:source"))
                 .SetMetadata(TfToken("rigExecReadPhase"),
                              std::string("/Rig/joint"));
         }},
        {"missing source",
         [](UsdPrim measure) {
             Author(measure);
             measure.GetRelationship(TfToken("rigExec:source"))
                 .SetTargets(SdfPathVector{});
         }},
        {"doubled source",
         [](UsdPrim measure) {
             Author(measure);
             measure.GetRelationship(TfToken("rigExec:source"))
                 .SetTargets(SdfPathVector{SdfPath("/Rig/joint"),
                                           SdfPath("/Rig/control")});
         }},
        {"unknown operation",
         [](UsdPrim measure) {
             Author(measure);
             measure.GetAttribute(TfToken("rigExec:operation"))
                 .Set(TfToken("bogus"));
         }},
        {"bad element row",
         [](UsdPrim measure) {
             Author(measure);
             measure.GetAttribute(TfToken("rigExec:elementRow")).Set(4);
         }},
    };
    for (const auto &testCase : cases) {
        Scene scene(testCase.author);
        CHECK(scene.error.empty());
        RigExecSceneMeasureDescriptor descriptor;
        if (scene.Translate(&descriptor)) {
            ++failures;
            std::printf("FAIL: %s accepted: %s\n", testCase.what,
                        scene.error.c_str());
            continue;
        }
        if (scene.error.find(kMeasure.GetString()) == std::string::npos) {
            ++failures;
            std::printf("FAIL: %s does not name the prim: %s\n", testCase.what,
                        scene.error.c_str());
        }
    }
}
} // namespace

int
main()
{
    // The rigExec schema resources register the rigExecReadPhase metadata
    // field the refusals author with.
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    TestTranslates();
    TestFallbacks();
    TestRefusals();
    if (failures) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    return 0;
}
