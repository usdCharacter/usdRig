// A normalized control is authored in control units and read by the rig in
// rig units. The conversion is math movers on the control's own avars: its
// frame, its child and a constraint on it are those of the same rig authored
// in rig units, a connection reading at the normalization prim's phase reads
// rig units, one at final also sees a rig mover's addition, and an undeclared
// one reads the authored number. avars:unitScaleFactor scales the
// translation of the frame alone. Native, on the frame-cache worker and in
// the .rigexec runtime, along the timeline and with inputs edited.
#include "rigExec/api/rigEvaluator.h"
#include "rigExecBake/bake.h"
#include "rigExecRuntime/runtime.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/rotation.h"
#include "pxr/base/plug/registry.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/stage.h"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace rigExec;
PXR_NAMESPACE_USING_DIRECTIVE

static int failures = 0;
#define CHECK(condition)                                                       \
    do {                                                                       \
        if (!(condition)) {                                                    \
            ++failures;                                                        \
            std::printf("FAIL %d: %s\n", __LINE__, #condition);                \
        }                                                                      \
    } while (0)

#include "rigExecFrozenParity.h"
#include "rigExecRuntimeDrive.h"
#include "rigExecFrameRead.h"

using rigExecTest::ReadFrame;

namespace {

const SdfPath kRig("/Rig");
const SdfPath kControl("/Rig/Ctl");
const SdfPath kChild("/Rig/Ctl/Child");
const SdfPath kFollower("/Rig/Follower");
const SdfPath kUnits("/Rig/Ctl.avars:unitScaleFactor");
const SdfPath kTx("/Rig/Ctl.avars:tx");
const SdfPath kRaw("/Rig/Out.avars:raw");
const SdfPath kDistance("/Rig/Out.avars:distance");

// The control at \p factor with avars:tx keyed \p tx1 at 1 and \p tx2 at 2.
UsdStageRefPtr
MakeStage(double factor, double tx1, double tx2)
{
    char head[512];
    std::snprintf(head, sizeof head,
                  "#usda 1.0\n"
                  "def RigExecRoot \"Rig\"\n{\n"
                  "    def RigExecControl \"Ctl\"\n    {\n"
                  "        double rest:tx = 1\n"
                  "        double avars:unitScaleFactor = %.17g\n"
                  "        double avars:tx.timeSamples = {1: %.17g, 2: %.17g}\n"
                  "        double avars:rz = 90\n",
                  factor, tx1, tx2);
    const std::string text = std::string(head) + R"(
        def RigExecControl "Child"
        {
            double rest:ty = 3
        }
    }
    def RigExecControl "Out"
    {
        custom double avars:raw = 0
        custom double avars:distance = 0
    }
    def RigExecJoint "Follower"
    {
        double rest:tx = 5
    }
    def Scope "Movers"
    {
        def RigExecParentConstraint "Follow" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Rig/Follower>
            rel rigExec:sources = </Rig/Ctl>
        }
        def RigExecFloatMathMover "Raw" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Rig/Out.avars:raw>
            uniform token rigExec:operation = "blend"
            float inputs:value.connect = </Rig/Ctl.avars:tx>
        }
        def RigExecFloatMathMover "ToDistance" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Rig/Out.avars:distance>
            uniform token rigExec:operation = "multiply"
            float inputs:value.connect = </Rig/Ctl.avars:unitScaleFactor>
        }
        def RigExecFloatMathMover "Read" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Rig/Out.avars:distance>
            uniform token rigExec:operation = "blend"
            float inputs:value.connect = </Rig/Ctl.avars:tx>
        }
    }
}
)";
    const SdfLayerRefPtr layer = SdfLayer::CreateAnonymous(".usda");
    CHECK(layer->ImportFromString(text));
    return UsdStage::Open(layer);
}

bool
Near(const GfVec3d &a, const GfVec3d &b)
{
    return (a - b).GetLength() < 1e-9;
}

bool
SameFrame(const RigExecPointFrame &a, const RigExecPointFrame &b)
{
    bool same = a.IsValid() && b.IsValid();
    for (size_t i = 0; same && i < 4; ++i) {
        same = Near(a.points[i], b.points[i]);
    }
    return same;
}

double
Moved(const RigExecRigPose &pose, const SdfPath &path)
{
    const auto moved = ReadFrame(pose).movedProperties;
    const auto it = moved.find(path);
    CHECK(it != moved.end());
    if (it == moved.end()) {
        return std::nan("");
    }
    const VtValue value = it->second;
    return value.IsHolding<float>() ? double(value.UncheckedGet<float>())
                                    : value.Get<double>();
}

// \p pose, of the control at \p factor with avars:tx \p tx, has the frames
// \p reference publishes for the control at factor 1 with avars:tx
// \p factor * \p tx.
void
CheckPose(const char *what, const RigExecRigPose &pose,
          const RigExecRigPose &reference, double factor, double tx)
{
    const int entered = failures;
    CHECK(pose.valid && reference.valid);
    if (!pose.valid || !reference.valid) {
        std::printf("  %s: invalid pose\n", what);
        return;
    }
    const auto frames = ReadFrame(pose).controlFrames;
    const auto wanted = ReadFrame(reference).controlFrames;
    const RigExecPointFrame control = frames.at(kControl);
    CHECK(SameFrame(control, wanted.at(kControl)));
    CHECK(SameFrame(frames.at(kChild), wanted.at(kChild)));
    CHECK(SameFrame(ReadFrame(pose).jointFramesFinal.at(kFollower),
                    ReadFrame(reference).jointFramesFinal.at(kFollower)));
    const GfMatrix4d expected = GfMatrix4d(GfRotation(GfVec3d(0, 0, 1), 90.0),
                                           GfVec3d(factor * tx, 0, 0)) *
                                GfMatrix4d(1.0).SetTranslate(GfVec3d(1, 0, 0));
    CHECK(Near(control.points[0], expected.ExtractTranslation()));
    // The guide is drawn at the frame's axis lengths, which the factor
    // leaves at one.
    for (size_t axis = 1; axis < 4; ++axis) {
        CHECK(std::abs((control.points[axis] - control.points[0]).GetLength() -
                       1.0) < 1e-5);
    }
    CHECK(std::abs(Moved(pose, kRaw) - tx) < 1e-6);
    CHECK(std::abs(Moved(pose, kDistance) - factor * tx) < 1e-6);
    CHECK(std::abs(Moved(reference, kRaw) - factor * tx) < 1e-6);
    if (failures != entered) {
        std::printf("  in: %s\n", what);
    }
}

RigExecRigPose
ReferencePose(double tx)
{
    const UsdStageRefPtr stage = MakeStage(1.0, tx, tx);
    RigExecRigEvaluator evaluator(stage, kRig);
    std::vector<std::string> notices;
    CHECK(evaluator.Compile(&notices));
    return evaluator.Evaluate(UsdTimeCode(1));
}

void
CheckFrozen(const char *what, RigExecRigEvaluator *evaluator, double time)
{
    std::string why;
    const bool same =
        RigExecFrozenMatchesLive(evaluator, kRig, UsdTimeCode(time), &why);
    CHECK(same);
    if (!same) {
        std::printf("  frozen %s: %s\n", what, why.c_str());
    }
}

void
CheckReader(const char *what, const RigExecRuntimeReader &reader,
            const RigExecRigPose &pose)
{
    std::vector<std::string> diffs;
    const bool same = RigExecCompareRuntimeRun(pose, reader, &diffs);
    CHECK(same);
    for (const std::string &line : diffs) {
        std::printf("  runtime %s: %s\n", what, line.c_str());
    }
}

void
TestUnitScaleFactor()
{
    const double factor = 0.25;
    const UsdStageRefPtr stage = MakeStage(factor, 4.0, 8.0);
    std::string before;
    stage->GetRootLayer()->ExportToString(&before);
    RigExecRigEvaluator evaluator(stage, kRig);
    std::vector<std::string> notices;
    CHECK(evaluator.Compile(&notices));
    for (const std::string &n : notices) {
        std::printf("  compile: %s\n", n.c_str());
    }
    const RigExecRigPose at1 = evaluator.Evaluate(UsdTimeCode(1));
    const RigExecRigPose at2 = evaluator.Evaluate(UsdTimeCode(2));
    CheckPose("native 1", at1, ReferencePose(1.0), factor, 4.0);
    CheckPose("native 2", at2, ReferencePose(2.0), factor, 8.0);
    CheckFrozen("1", &evaluator, 1);
    CheckFrozen("2", &evaluator, 2);

    std::vector<uint8_t> bytes;
    std::string error;
    CHECK(RigExecTestBakeAt(evaluator, 1.0, &bytes, &error));
    RigExecTestPlayer player;
    const bool opened = !bytes.empty() && player.Open(bytes, stage, &error);
    CHECK(opened);
    if (!opened) {
        std::printf("  binary: %s\n", error.c_str());
        return;
    }
    CHECK(player.Play(1, &error));
    CheckReader("1", player.Reader(), at1);
    CHECK(player.Play(2, &error));
    CheckReader("2", player.Reader(), at2);

    // The avar and the factor are inputs of the file.
    size_t input = 0;
    CHECK(player->FindInput(kTx.GetString(), &input));
    CHECK(player->FindInput(kUnits.GetString(), &input));
    const auto edited = [&](const char *what,
                            const std::vector<RigExecTestEdit> &edits,
                            double newFactor, double tx) {
        std::vector<RigExecRigPose> poses;
        CHECK(
            RigExecTestEditedPoses(stage, kRig, edits, {1.0}, &poses, &error));
        if (poses.empty()) {
            std::printf("  %s: %s\n", what, error.c_str());
            return;
        }
        CheckPose(what, poses[0], ReferencePose(newFactor * tx), newFactor, tx);
        CHECK(player.Play(1, &error));
        CheckReader(what, player.Reader(), poses[0]);
    };
    CHECK(player.Hold(kTx.GetString(), 6.0, &error));
    edited("avar set", {{kTx, VtValue(6.0)}}, factor, 6.0);
    CHECK(player.Hold(kUnits.GetString(), 0.5, &error));
    edited("factor set", {{kTx, VtValue(6.0)}, {kUnits, VtValue(0.5)}}, 0.5,
           6.0);
    player.ReleaseAll();

    // An interactive override of the factor previews it, live and frozen.
    evaluator.SetInteractiveOverrides({RigExecValueOverride{
        kControl, TfToken(), kUnits.GetNameToken(), VtValue(0.5)}});
    CheckPose("override", evaluator.Evaluate(UsdTimeCode(1)),
              ReferencePose(2.0), 0.5, 4.0);
    CheckFrozen("override", &evaluator, 1);
    evaluator.ClearInteractiveOverrides();
    CheckPose("override released", evaluator.Evaluate(UsdTimeCode(1)),
              ReferencePose(1.0), factor, 4.0);
    std::string after;
    stage->GetRootLayer()->ExportToString(&after);
    CHECK(before == after);

    // A stage edit of the factor reaches the frame and the reader of it.
    CHECK(stage->GetAttributeAtPath(kUnits).Set(0.5));
    CheckPose("stage edit", evaluator.Evaluate(UsdTimeCode(2)),
              ReferencePose(4.0), 0.5, 8.0);
    CheckFrozen("stage edit", &evaluator, 2);
}

const SdfPath kFactorTx("/Rig/Normalization/Ctl/tx.inputs:value");
const SdfPath kCheckpoint("/Rig/Out.avars:checkpoint");
const SdfPath kFinal("/Rig/Out.avars:final");

// The control with avars:tx keyed \p tx1 at 1 and \p tx2 at 2, avars:ty
// \p ty and avars:rz \p rz. \p normalized converts tx by 0.25, ty by -0.5
// and rz by -1 ahead of a rig mover that adds 10 to tx.
UsdStageRefPtr
MakeNormalizedStage(bool normalized, double tx1, double tx2, double ty,
                    double rz)
{
    char head[512];
    std::snprintf(head, sizeof head,
                  "#usda 1.0\n"
                  "def RigExecRoot \"Rig\"\n{\n"
                  "    def RigExecControl \"Ctl\"\n    {\n"
                  "        double rest:tx = 1\n"
                  "        double avars:tx.timeSamples = {1: %.17g, 2: %.17g}\n"
                  "        double avars:ty = %.17g\n"
                  "        double avars:rz = %.17g\n",
                  tx1, tx2, ty, rz);
    std::string text = std::string(head);
    if (normalized) {
        text +=
            "        rel rigExec:normalization = </Rig/Normalization/Ctl>\n";
    }
    text += R"(
        def RigExecControl "Child"
        {
            double rest:ty = 3
        }
    }
    def RigExecControl "Out"
    {
        custom double avars:raw = 0
        custom double avars:checkpoint = 0
        custom double avars:final = 0
    }
    def RigExecJoint "Follower"
    {
        double rest:tx = 5
    }
    def Scope "Movers"
    {
        def RigExecParentConstraint "Follow" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Rig/Follower>
            rel rigExec:sources = </Rig/Ctl>
        }
        def RigExecFloatMathMover "Raw" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Rig/Out.avars:raw>
            uniform token rigExec:operation = "blend"
            float inputs:value.connect = </Rig/Ctl.avars:tx>
        }
        def RigExecFloatMathMover "Checkpoint" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Rig/Out.avars:checkpoint>
            uniform token rigExec:operation = "blend"
            float inputs:value)";
    if (normalized) {
        text += " (\n                rigExecReadPhase = "
                "\"/Rig/Normalization/Ctl\"\n            )\n"
                "            float inputs:value";
    }
    text += R"(.connect = </Rig/Ctl.avars:tx>
        }
        def RigExecFloatMathMover "Final" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Rig/Out.avars:final>
            uniform token rigExec:operation = "blend"
            float inputs:value (
                rigExecReadPhase = "final"
            )
            float inputs:value.connect = </Rig/Ctl.avars:tx>
        }
        def RigExecFloatMathMover "Lift" (
            prepend apiSchemas = ["RigExecMoverAPI"]
        )
        {
            rel rigExec:moves = </Rig/Ctl.avars:tx>
            uniform token rigExec:operation = "add"
            float inputs:value = 10
        }
    }
)";
    if (normalized) {
        text += R"(    def Scope "Normalization"
    {
        def Scope "Ctl"
        {
            def RigExecFloatMathMover "tx" (
                prepend apiSchemas = ["RigExecMoverAPI"]
            )
            {
                rel rigExec:moves = </Rig/Ctl.avars:tx>
                uniform token rigExec:operation = "multiply"
                float inputs:value = 0.25
            }
            def RigExecFloatMathMover "ty" (
                prepend apiSchemas = ["RigExecMoverAPI"]
            )
            {
                rel rigExec:moves = </Rig/Ctl.avars:ty>
                uniform token rigExec:operation = "multiply"
                float inputs:value = -0.5
            }
            def RigExecFloatMathMover "rz" (
                prepend apiSchemas = ["RigExecMoverAPI"]
            )
            {
                rel rigExec:moves = </Rig/Ctl.avars:rz>
                uniform token rigExec:operation = "multiply"
                float inputs:value = -1
            }
        }
    }
)";
    }
    text += "}\n";
    const SdfLayerRefPtr layer = SdfLayer::CreateAnonymous(".usda");
    CHECK(layer->ImportFromString(text));
    return UsdStage::Open(layer);
}

// The same rig authored in rig units: avars:tx \p tx, no conversion.
RigExecRigPose
RigUnitsPose(double tx)
{
    const UsdStageRefPtr stage =
        MakeNormalizedStage(false, tx, tx, -1.5, -60.0);
    RigExecRigEvaluator evaluator(stage, kRig);
    std::vector<std::string> notices;
    CHECK(evaluator.Compile(&notices));
    return evaluator.Evaluate(UsdTimeCode(1));
}

// \p pose, of the normalized control with avars:tx \p tx converted by
// \p factor, against the rig-unit rig at \p factor * \p tx.
void
CheckNormalized(const char *what, const RigExecRigPose &pose, double factor,
                double tx)
{
    const int entered = failures;
    const RigExecRigPose reference = RigUnitsPose(factor * tx);
    CHECK(pose.valid && reference.valid);
    if (!pose.valid || !reference.valid) {
        std::printf("  %s: invalid pose\n", what);
        return;
    }
    const auto frames = ReadFrame(pose).controlFrames;
    const auto wanted = ReadFrame(reference).controlFrames;
    CHECK(SameFrame(frames.at(kControl), wanted.at(kControl)));
    CHECK(SameFrame(frames.at(kChild), wanted.at(kChild)));
    CHECK(SameFrame(ReadFrame(pose).jointFramesFinal.at(kFollower),
                    ReadFrame(reference).jointFramesFinal.at(kFollower)));
    CHECK(std::abs(frames.at(kControl).points[0][0] -
                   (1.0 + factor * tx + 10.0)) < 1e-5);
    CHECK(std::abs(Moved(pose, kRaw) - tx) < 1e-6);
    CHECK(std::abs(Moved(pose, kCheckpoint) - factor * tx) < 1e-6);
    CHECK(std::abs(Moved(pose, kFinal) - (factor * tx + 10.0)) < 1e-5);
    CHECK(Moved(pose, kCheckpoint) == Moved(reference, kRaw));
    CHECK(Moved(pose, kFinal) == Moved(reference, kFinal));
    if (failures != entered) {
        std::printf("  in: %s\n", what);
    }
}

void
TestNormalizationMovers()
{
    const UsdStageRefPtr stage = MakeNormalizedStage(true, 4.0, 8.0, 3.0, 60.0);
    std::string before;
    stage->GetRootLayer()->ExportToString(&before);
    RigExecRigEvaluator evaluator(stage, kRig);
    std::vector<std::string> notices;
    CHECK(evaluator.Compile(&notices));
    for (const std::string &n : notices) {
        std::printf("  compile: %s\n", n.c_str());
    }
    const RigExecRigPose at1 = evaluator.Evaluate(UsdTimeCode(1));
    const RigExecRigPose at2 = evaluator.Evaluate(UsdTimeCode(2));
    CheckNormalized("native 1", at1, 0.25, 4.0);
    CheckNormalized("native 2", at2, 0.25, 8.0);
    CheckFrozen("normalized 1", &evaluator, 1);
    CheckFrozen("normalized 2", &evaluator, 2);

    std::vector<uint8_t> bytes;
    std::string error;
    CHECK(RigExecTestBakeAt(evaluator, 1.0, &bytes, &error));
    RigExecTestPlayer player;
    const bool opened = !bytes.empty() && player.Open(bytes, stage, &error);
    CHECK(opened);
    if (!opened) {
        std::printf("  binary: %s\n", error.c_str());
        return;
    }
    CHECK(player.Play(1, &error));
    CheckReader("normalized 1", player.Reader(), at1);
    CHECK(player.Play(2, &error));
    CheckReader("normalized 2", player.Reader(), at2);

    // The avar is set in control units, in the file as on the stage.
    CHECK(player.Hold(kTx.GetString(), 6.0, &error));
    std::vector<RigExecRigPose> poses;
    CHECK(RigExecTestEditedPoses(stage, kRig, {{kTx, VtValue(6.0)}}, {1.0},
                                 &poses, &error));
    if (!poses.empty()) {
        CheckNormalized("avar set", poses[0], 0.25, 6.0);
        CHECK(player.Play(1, &error));
        CheckReader("avar set", player.Reader(), poses[0]);
    }
    player.ReleaseAll();

    // A drag is converted like an authored value, live and frozen.
    evaluator.SetInteractiveOverrides({RigExecValueOverride{
        kControl, TfToken(), kTx.GetNameToken(), VtValue(12.0)}});
    CheckNormalized("drag", evaluator.Evaluate(UsdTimeCode(1)), 0.25, 12.0);
    CheckFrozen("drag", &evaluator, 1);
    evaluator.ClearInteractiveOverrides();
    CheckNormalized("drag released", evaluator.Evaluate(UsdTimeCode(1)), 0.25,
                    4.0);
    std::string after;
    stage->GetRootLayer()->ExportToString(&after);
    CHECK(before == after);

    // Re-targeting the control is an edit of its factor.
    CHECK(stage->GetAttributeAtPath(kFactorTx).Set(0.5f));
    CheckNormalized("factor edit", evaluator.Evaluate(UsdTimeCode(2)), 0.5,
                    8.0);
    CheckFrozen("factor edit", &evaluator, 2);
}

} // namespace

int
main()
{
    PlugRegistry::GetInstance().RegisterPlugins(RIGEXEC_SCHEMA_RESOURCE_DIR);
    TestUnitScaleFactor();
    TestNormalizationMovers();
    std::printf("testRigExecControlNormalization: %d failure(s)\n", failures);
    return failures ? 1 : 0;
}
