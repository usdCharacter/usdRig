// Animation layers blend live: the usdview Animation Layers panel authors
// each layer as a RigExecAnimLayer whose float math movers revise control
// avars, their envelopes connected to the layer's animatable influence
// (plugin/rigExecUsdview/animLayerModel.py). This checks that the
// evaluator blends tests/fixtures/anim_layers.usda as the panel's rules
// say -- replace, combine add, combine multiply, an influence keyed over
// time, a disabled (muted) layer -- and that RigExecAnimLayer compiles as a
// grouping prim.
#include "rigExec/api/rigEvaluator.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/schemaRegistry.h"

#include "rigExecFrameRead.h"
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE
using namespace rigExec;
using rigExecTest::ReadFrame;
namespace {
int failures = 0;
#define CHECK(condition)                                                       \
    do {                                                                       \
        if (!(condition)) {                                                    \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition);   \
        }                                                                      \
    } while (0)

const SdfPath kRig("/LayerAsset/Rig");
const SdfPath kTx("/LayerAsset/Rig/Controls/Ctrl.avars:tx");
const SdfPath kTy("/LayerAsset/Rig/Controls/Ctrl.avars:ty");
const SdfPath kSx("/LayerAsset/Rig/Controls/Ctrl.avars:sx");
const SdfPath kFixInfluence("/LayerAsset/Rig/AnimLayers/Fix.rigExec:influence");
const SdfPath kBaseTxEnabled(
    "/LayerAsset/Rig/AnimLayers/Base/Controls_Ctrl__tx.inputs:enabled");

// The final value of a moved avar, or NaN when it was not moved (a
// property no enabled mover revises publishes nothing).
double
Moved(const RigExecRigPose &pose, const SdfPath &path)
{
    const auto &moved = ReadFrame(pose).movedProperties;
    const auto found = moved.find(path);
    if (found == moved.end())
        return std::nan("");
    if (found->second.IsHolding<double>())
        return found->second.UncheckedGet<double>();
    if (found->second.IsHolding<float>())
        return found->second.UncheckedGet<float>();
    return std::nan("");
}

// An avar's value as every reader sees it: the moved value, else the
// authored one.
double
Final(const UsdStageRefPtr &stage, const RigExecRigPose &pose,
      const SdfPath &path, double time)
{
    const double moved = Moved(pose, path);
    if (!std::isnan(moved))
        return moved;
    double authored = std::nan("");
    stage->GetAttributeAtPath(path).Get(&authored, UsdTimeCode(time));
    return authored;
}

bool
Close(double a, double b)
{
    // The movers compute in float.
    return std::fabs(a - b) <= 1e-4;
}

bool
Compile(RigExecRigEvaluator &evaluator)
{
    std::vector<std::string> errors;
    if (evaluator.Compile(&errors))
        return true;
    for (const auto &error : errors)
        std::printf("    %s\n", error.c_str());
    return false;
}

void
Blends(const UsdStageRefPtr &stage)
{
    RigExecRigEvaluator evaluator(stage, kRig);
    const bool compiled = Compile(evaluator);
    CHECK(compiled);
    if (!compiled)
        return;
    for (const double t : {1.0, 3.0, 5.5, 10.0}) {
        const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode(t));
        CHECK(pose.valid);
        if (!pose.valid) {
            for (const auto &line : pose.diagnostics)
                std::printf("    %s\n", line.c_str());
            continue;
        }
        const double w = (t - 1.0) / 9.0;
        const double base = t - 1.0;
        const double tx = Final(stage, pose, kTx, t);
        const double sx = Final(stage, pose, kSx, t);
        const double ty = Final(stage, pose, kTy, t);
        std::printf("  t=%g tx=%g sx=%g ty=%g\n", t, tx, sx, ty);
        // Base replaces at half influence, then Fix adds at w.
        CHECK(Close(tx, base + 0.5 * (4.0 - base) + 2.0 * w));
        // Fix multiplies by 2 at w.
        CHECK(Close(sx, 1.0 + w));
        // Fix's ty mover is disabled: the authored value passes through.
        CHECK(Close(ty, 0.0));
    }
}

void
InfluenceIsLive(const UsdStageRefPtr &stage)
{
    // Re-keying a layer's influence changes the blend at the next
    // evaluation, with no rebuild of the layer's movers.
    RigExecRigEvaluator evaluator(stage, kRig);
    CHECK(Compile(evaluator));
    UsdAttribute influence = stage->GetAttributeAtPath(kFixInfluence);
    CHECK(influence);
    influence.Clear();
    influence.Set(0.25f);
    const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode(10.0));
    CHECK(pose.valid);
    CHECK(Close(Final(stage, pose, kSx, 10.0), 1.25));
    CHECK(Close(Final(stage, pose, kTx, 10.0), 6.5 + 0.5));
}

void
MutingABaseLayer(const UsdStageRefPtr &stage)
{
    // Disabling the bottom layer's mover leaves the shot's own value (9 at
    // frame 10) as the base Fix adds 2 to, at full influence.
    stage->GetAttributeAtPath(kBaseTxEnabled).Set(false);
    RigExecRigEvaluator evaluator(stage, kRig);
    CHECK(Compile(evaluator));
    const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode(10.0));
    CHECK(pose.valid);
    const double tx = Final(stage, pose, kTx, 10.0);
    std::printf("  muted Base: tx=%g\n", tx);
    CHECK(Close(tx, 9.0 + 2.0));
}

} // namespace

int
main(int argc, char **argv)
{
    if (argc < 2)
        return 2;
    const std::string fixtures = argv[1];
#ifdef RIGEXEC_SCHEMA_RESOURCE_DIR
    const std::string resources = TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR);
#else
    const std::string resources =
        TfAbsPath(fixtures + "/../../plugin/rigExecSchema/resources");
#endif
    if (PlugRegistry::GetInstance().RegisterPlugins(resources).empty())
        return 2;
    const TfType layerType =
        UsdSchemaRegistry::GetTypeFromName(TfToken("RigExecAnimLayer"));
    CHECK(!layerType.IsUnknown());
    CHECK(UsdSchemaRegistry::IsConcrete(layerType));

    const std::string fixture = fixtures + "/anim_layers.usda";
    {
        auto stage = UsdStage::Open(fixture);
        CHECK(stage);
        if (stage)
            Blends(stage);
    }
    {
        auto stage = UsdStage::Open(fixture);
        if (stage)
            InfluenceIsLive(stage);
    }
    {
        auto stage = UsdStage::Open(fixture);
        if (stage)
            MutingABaseLayer(stage);
    }
    std::printf("%s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
