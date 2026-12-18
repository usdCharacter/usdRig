// RigExecFrameMeasure: a double read from two evaluated frames. The kernel's
// arithmetic; the distance and the translation components against the
// controls' own animation, with and without a reference; a float math mover
// reading the result at `final`; and a measure in a loop, a measure with a
// bad setting and a reference without an inverse refused. Live against the
// frame-cache worker and the .rigexec runtime.
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExecBake/bake.h"
#include "rigExecMath/frameMeasureKernel.h"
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

const SdfPath kRig("/A/Rig");
const char *const kFinal = " (rigExecReadPhase = \"final\")";
const double kPi = 3.14159265358979323846;

// The controls' animation, linear between frames 1 and 9.
double
Lerp(double a, double b, int frame)
{
    return a + (b - a) * (frame - 1) / 8.0;
}
GfVec3d
SourceAt(int f)
{
    return GfVec3d(Lerp(0, 4, f), Lerp(1, -2, f), Lerp(0.5, 2, f));
}
GfVec3d
ReferenceAt(int f)
{
    return GfVec3d(1, Lerp(0, 1, f), -1);
}
double
ReferenceTurnAt(int f)
{
    return Lerp(0, 80, f);
}

// One measure of Src against \p reference (none: the rig's frame).
// \p value false leaves outputs:value to the schema.
std::string
Measure(const std::string &name, const std::string &operation,
        const std::string &reference = "/A/Rig/Ref",
        const std::string &extra = std::string(), bool value = true)
{
    return "        def RigExecFrameMeasure \"" + name +
           "\"\n        {\n"
           "            uniform token rigExec:operation = \"" +
           operation +
           "\"\n"
           "            matrix4d inputs:source" +
           kFinal +
           "\n"
           "            matrix4d inputs:source.connect = "
           "</A/Rig/Src.posed:space>\n" +
           (reference.empty() ? std::string()
                              : "            matrix4d inputs:reference" +
                                    std::string(kFinal) +
                                    "\n"
                                    "            matrix4d "
                                    "inputs:reference.connect = <" +
                                    reference + ".posed:space>\n") +
           extra + (value ? "            double outputs:value = 0\n" : "") +
           "        }\n";
}

// A float math mover adding \p source, read at \p phase, to \p target.
std::string
Reader(const std::string &name, const std::string &target,
       const std::string &source, const char *phase)
{
    return "        def RigExecFloatMathMover \"" + name +
           "\" (prepend apiSchemas = [\"RigExecMoverAPI\"])\n        {\n"
           "            rel rigExec:moves = <" +
           target +
           ">\n"
           "            uniform token rigExec:operation = \"add\"\n"
           "            float inputs:value" +
           phase +
           "\n"
           "            float inputs:value.connect = <" +
           source + ">\n        }\n";
}

UsdStageRefPtr
MakeStage(const std::string &nodes)
{
    const std::string text = R"(#usda 1.0
(
    startTimeCode = 1
    endTimeCode = 9
)
def Xform "A"
{
    def RigExecRoot "Rig"
    {
        def RigExecControl "Ref"
        {
            double avars:tx = 1
            double avars:ty.timeSamples = { 1: 0, 9: 1 }
            double avars:tz = -1
            double avars:rz.timeSamples = { 1: 0, 9: 80 }
        }
        def RigExecControl "Src"
        {
            double avars:tx.timeSamples = { 1: 0, 9: 4 }
            double avars:ty.timeSamples = { 1: 1, 9: -2 }
            double avars:tz.timeSamples = { 1: 0.5, 9: 2 }
        }
        def Scope "Out"
        {
            custom float read = 0
            custom float unread = 0
            custom double other = 0
        }
)" + nodes + "    }\n}\n";
    const SdfLayerRefPtr layer = SdfLayer::CreateAnonymous(".usda");
    if (!layer->ImportFromString(text)) {
        ++failures;
        std::printf("FAIL the stage text does not parse\n");
        return UsdStageRefPtr();
    }
    return UsdStage::Open(layer);
}

bool
Compiled(RigExecRigEvaluator &evaluator, size_t skipped = 0)
{
    std::vector<std::string> notes;
    const bool ok = evaluator.Compile(&notes);
    if (!ok)
        for (const auto &note : notes)
            std::printf("  compile: %s\n", note.c_str());
    CHECK(ok);
    CHECK(evaluator.GetSkippedOperations().size() == skipped);
    if (evaluator.GetSkippedOperations().size() != skipped)
        for (const auto &[path, why] : evaluator.GetSkippedOperations())
            std::printf("  skipped %s: %s\n", path.GetText(), why.c_str());
    return ok;
}

template <class T>
bool
Read(const RigExecRigPose &pose, const std::string &path, T *value)
{
    const auto found = ReadFrame(pose).movedProperties.find(SdfPath(path));
    if (!pose.valid || found == ReadFrame(pose).movedProperties.end() ||
        !found->second.IsHolding<T>())
        return false;
    *value = found->second.UncheckedGet<T>();
    return true;
}

// The measure's published double is \p want to the precision of the
// engine's float frames.
void
Expect(const RigExecRigPose &pose, const char *name, int frame, double want)
{
    double got = 0.0;
    const bool read =
        Read(pose, std::string("/A/Rig/") + name + ".outputs:value", &got);
    if (!read || std::fabs(got - want) > 2e-5) {
        ++failures;
        std::printf("FAIL %s frame %d: %s%.9g, expected %.9g\n", name, frame,
                    read ? "" : "unread ", got, want);
    }
}

// The frame-cache worker and the .rigexec runtime give live's frames.
// \p outputsOnly leaves the diagnostics out: a file repeats its compile
// warnings on its first run.
void
CheckEvaluators(RigExecRigEvaluator &evaluator, const UsdStageRefPtr &stage,
                const char *label, bool outputsOnly = false)
{
    for (int f = 1; f <= 9; ++f) {
        std::string why;
        if (!RigExecFrozenMatchesLive(&evaluator, kRig, UsdTimeCode(double(f)),
                                      &why)) {
            ++failures;
            std::printf("FAIL %s frozen frame %d: %s\n", label, f, why.c_str());
        }
    }
    std::vector<uint8_t> bytes;
    std::string error;
    RigExecTestPlayer player;
    if (!RigExecTestBakeAt(evaluator, 1.0, &bytes, &error) ||
        !player.Open(bytes, stage, &error)) {
        ++failures;
        std::printf("FAIL %s runtime: %s\n", label, error.c_str());
        return;
    }
    for (int f : {1, 5, 2, 8, 6, 3, 9, 4, 7, 7}) {
        const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode(double(f)));
        std::vector<std::string> diffs;
        if (!player.Play(double(f), &error) ||
            !RigExecCompareRuntimeRun(pose, player.Reader(), &diffs,
                                      outputsOnly)) {
            ++failures;
            std::printf("FAIL %s runtime frame %d: %s\n", label, f,
                        error.c_str());
            for (const auto &d : diffs)
                std::printf("    %s\n", d.c_str());
        }
    }
}

void
TestKernel()
{
    using Op = RigExecFrameMeasureOp;
    using Status = RigExecFrameMeasureStatus;
    const double origin[3] = {0, 0, 0};
    GfMatrix4d source(1.0), reference(1.0);
    source.SetTranslateOnly(GfVec3d(3, 4, 12));
    double value = -1.0;
    CHECK(RigExecFrameMeasureKernel(Op::Distance, source, reference, origin,
                                    origin, &value) == Status::Ok &&
          value == 13.0);
    // An identity reference returns the source's own components.
    const Op axes[3] = {Op::TranslateX, Op::TranslateY, Op::TranslateZ};
    const double own[3] = {3, 4, 12};
    for (int axis = 0; axis < 3; ++axis)
        CHECK(RigExecFrameMeasureKernel(axes[axis], source, reference, origin,
                                        origin, &value) == Status::Ok &&
              value == own[axis]);
    // A turned, scaled and moved reference: the components are in its axes'
    // own units, about its origin.
    reference.SetRotate(GfRotation(GfVec3d(0, 0, 1), 90.0));
    reference = GfMatrix4d().SetScale(GfVec3d(2, 1, 1)) * reference;
    reference.SetTranslateOnly(GfVec3d(3, 0, 12));
    const double turned[3] = {2, 0, 0};
    for (int axis = 0; axis < 3; ++axis)
        CHECK(RigExecFrameMeasureKernel(axes[axis], source, reference, origin,
                                        origin, &value) == Status::Ok &&
              std::fabs(value - turned[axis]) < 1e-12);
    // Points: each in its own frame's coordinates.
    const double sourcePoint[3] = {0, -4, 0};
    const double referencePoint[3] = {1, 0, 0};
    CHECK(RigExecFrameMeasureKernel(Op::TranslateX, source, reference,
                                    sourcePoint, referencePoint,
                                    &value) == Status::Ok &&
          std::fabs(value + 1.0) < 1e-12);
    CHECK(RigExecFrameMeasureKernel(Op::Distance, source, reference,
                                    sourcePoint, referencePoint,
                                    &value) == Status::Ok &&
          std::fabs(value - 2.0) < 1e-12);
    // What cannot be answered.
    GfMatrix4d flat(1.0);
    flat[2][2] = 0.0;
    value = 7.0;
    CHECK(RigExecFrameMeasureKernel(Op::TranslateX, source, flat, origin,
                                    origin,
                                    &value) == Status::SingularReference &&
          value == 7.0);
    CHECK(RigExecFrameMeasureKernel(Op::Distance, source, flat, origin, origin,
                                    &value) == Status::Ok);
    GfMatrix4d distant(1.0);
    distant[3][0] = 1e308;
    source[3][0] = -1e308;
    CHECK(RigExecFrameMeasureKernel(Op::Distance, source, distant, origin,
                                    origin, &value) == Status::NotFinite);
}

// Every operation over the animation, with a reference and without one, and
// the result read by a float math mover.
void
TestMeasures()
{
    const UsdStageRefPtr stage = MakeStage(
        Measure("Distance", "distance") + Measure("Tx", "translateX") +
        Measure("Ty", "translateY") + Measure("Tz", "translateZ") +
        Measure("RigTy", "translateY", std::string()) +
        Measure("RigDistance", "distance", std::string(), std::string(),
                /*value=*/false) +
        Measure("Offset", "distance", "/A/Rig/Ref",
                "            uniform double3 rigExec:sourcePoint = "
                "(0, 2, 0)\n"
                "            uniform double3 rigExec:referencePoint "
                "= (0, 0, 3)\n") +
        Reader("ReadFinal", "/A/Rig/Out.read", "/A/Rig/Distance.outputs:value",
               kFinal) +
        Reader("ReadBase", "/A/Rig/Out.unread", "/A/Rig/Distance.outputs:value",
               ""));
    if (!stage)
        return;
    std::string before, after;
    CHECK(stage->GetRootLayer()->ExportToString(&before));
    RigExecRigEvaluator evaluator(stage, kRig);
    if (!Compiled(evaluator))
        return;
    for (int f : {1, 2, 5, 9, 3}) {
        const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode(double(f)));
        CHECK(pose.valid);
        for (const auto &line : pose.diagnostics)
            std::printf("  frame %d: %s\n", f, line.c_str());
        CHECK(pose.diagnostics.empty());
        const GfVec3d source = SourceAt(f), reference = ReferenceAt(f);
        const GfVec3d d = source - reference;
        const double turn = ReferenceTurnAt(f) * kPi / 180.0;
        const GfVec3d x(std::cos(turn), std::sin(turn), 0.0);
        const GfVec3d y(-std::sin(turn), std::cos(turn), 0.0);
        Expect(pose, "Distance", f, d.GetLength());
        Expect(pose, "Tx", f, d * x);
        Expect(pose, "Ty", f, d * y);
        Expect(pose, "Tz", f, d[2]);
        Expect(pose, "RigTy", f, source[1]);
        Expect(pose, "RigDistance", f, source.GetLength());
        Expect(pose, "Offset", f,
               (source + GfVec3d(0, 2, 0) - reference - GfVec3d(0, 0, 3))
                   .GetLength());
        // `final` reads this evaluation's distance; undeclared, the
        // authored 0.
        double distance = 0.0;
        float read = -1.0f, unread = -1.0f;
        CHECK(Read(pose, "/A/Rig/Distance.outputs:value", &distance));
        CHECK(Read(pose, "/A/Rig/Out.read", &read) && read == float(distance));
        CHECK(Read(pose, "/A/Rig/Out.unread", &unread) && unread == 0.0f);
    }
    CheckEvaluators(evaluator, stage, "measures");
    CHECK(stage->GetRootLayer()->ExportToString(&after));
    CHECK(before == after);
}

// rigExec:moves names another double, and a math mover revises the result
// on the same property.
void
TestMovesAnotherProperty()
{
    const UsdStageRefPtr stage = MakeStage(
        "        def RigExecFloatMathMover \"Double\" (prepend apiSchemas = "
        "[\"RigExecMoverAPI\"])\n        {\n"
        "            rel rigExec:moves = </A/Rig/Out.other>\n"
        "            uniform token rigExec:operation = \"multiply\"\n"
        "            float inputs:value = 2\n        }\n" +
        Measure("Elsewhere", "distance", "/A/Rig/Ref",
                "            rel rigExec:moves = </A/Rig/Out.other>\n"));
    if (!stage)
        return;
    RigExecRigEvaluator evaluator(stage, kRig);
    if (!Compiled(evaluator))
        return;
    for (int f : {1, 6, 9}) {
        const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode(double(f)));
        double other = 0.0;
        CHECK(Read(pose, "/A/Rig/Out.other", &other));
        const double want = 2.0 * (SourceAt(f) - ReferenceAt(f)).GetLength();
        if (std::fabs(other - want) > 1e-4) {
            ++failures;
            std::printf("FAIL moved frame %d: %.9g, expected %.9g\n", f, other,
                        want);
        }
        double own = -1.0;
        CHECK(!Read(pose, "/A/Rig/Elsewhere.outputs:value", &own));
    }
    CheckEvaluators(evaluator, stage, "moved");
}

// An uncommitted value on a control moves the measure as an authored one.
void
TestOverride()
{
    const UsdStageRefPtr stage = MakeStage(Measure("RigTy", "translateY", ""));
    if (!stage)
        return;
    RigExecRigEvaluator evaluator(stage, kRig);
    if (!Compiled(evaluator))
        return;
    const UsdTimeCode time(5.0);
    Expect(evaluator.Evaluate(time), "RigTy", 5, SourceAt(5)[1]);
    evaluator.SetInteractiveOverrides({{SdfPath("/A/Rig/Src"), TfToken(),
                                        TfToken("avars:ty"), VtValue(7.25)}});
    Expect(evaluator.Evaluate(time), "RigTy", 5, 7.25);
    std::string why;
    if (!RigExecFrozenMatchesLive(&evaluator, kRig, time, &why)) {
        ++failures;
        std::printf("FAIL override frozen: %s\n", why.c_str());
    }
    evaluator.ClearInteractiveOverrides();
    Expect(evaluator.Evaluate(time), "RigTy", 5, SourceAt(5)[1]);
}

// A measure whose own result moves the frame it reads is a loop: its members
// are set aside, the same way in every evaluator, and what still runs reads
// the frame they left unposed as unavailable.
void
TestCycle()
{
    const UsdStageRefPtr stage =
        MakeStage(Measure("Loop", "distance") +
                  Reader("Feed", "/A/Rig/Src.avars:tx",
                         "/A/Rig/Loop.outputs:value", kFinal) +
                  Measure("Apart", "translateZ", "/A/Rig/Ref",
                          "            rel rigExec:moves = "
                          "</A/Rig/Out.other>\n"));
    if (!stage)
        return;
    RigExecRigEvaluator evaluator(stage, kRig);
    std::vector<std::string> notes;
    CHECK(evaluator.Compile(&notes));
    const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode(3.0));
    CHECK(pose.valid);
    if (!evaluator.GetBakedProgram())
        return;
    const auto &B =
        RigExecBakedProgramAccess::StepGraph(*evaluator.GetBakedProgram());
    CHECK(!B.opGraph->cycles.empty());
    bool said = false;
    for (const auto &line : notes)
        said = said || line.find("cycle") != std::string::npos;
    for (const auto &line : pose.diagnostics)
        said = said || line.find("cycle") != std::string::npos;
    CHECK(said);
    double loop = 0.0;
    CHECK(!Read(pose, "/A/Rig/Loop.outputs:value", &loop));
    // Apart reads the frame the loop set aside: the identity, and said.
    double apart = -1.0;
    CHECK(Read(pose, "/A/Rig/Out.other", &apart) &&
          std::fabs(apart - 1.0) < 1e-6);
    CheckEvaluators(evaluator, stage, "cycle", /*outputsOnly=*/true);
}

// A setting the measure cannot run with sets it aside at compile.
void
TestRefusals()
{
    for (const std::string &nodes :
         {Measure("Bad", "length"),
          Measure("Bad", "distance", "/A/Rig/Ref",
                  "            rel rigExec:moves = </A/Rig/Out.read>\n")}) {
        const UsdStageRefPtr stage = MakeStage(nodes);
        if (!stage)
            continue;
        RigExecRigEvaluator evaluator(stage, kRig);
        std::vector<std::string> notes;
        const bool compiled = evaluator.Compile(&notes);
        CHECK(!compiled ||
              evaluator.GetSkippedOperations().count(SdfPath("/A/Rig/Bad")));
        bool said = false;
        for (const auto &note : notes)
            said = said || note.find("/A/Rig/Bad") != std::string::npos;
        for (const auto &[path, why] : evaluator.GetSkippedOperations())
            said = said || why.find("/A/Rig/Bad") != std::string::npos;
        CHECK(said);
    }
}

// A translation against a reference with no inverse fails the evaluation,
// in the worker as live.
void
TestSingularReference()
{
    const UsdStageRefPtr stage = MakeStage(
        Measure("Flat", "translateX", "",
                "            matrix4d inputs:reference.timeSamples = {\n"
                "                1: ( (1, 0, 0, 0), (0, 1, 0, 0), "
                "(0, 0, 1, 0), (0, 0, 0, 1) ),\n"
                "                2: ( (1, 0, 0, 0), (0, 1, 0, 0), "
                "(0, 0, 0, 0), (0, 0, 0, 1) ),\n"
                "            }\n"));
    if (!stage)
        return;
    RigExecRigEvaluator evaluator(stage, kRig);
    if (!Compiled(evaluator))
        return;
    CHECK(evaluator.Evaluate(UsdTimeCode(1.0)).valid);
    const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode(2.0));
    CHECK(!pose.valid);
    bool said = false;
    for (const auto &line : pose.diagnostics)
        said = said || line.find("no inverse") != std::string::npos;
    CHECK(said);
    std::string why;
    if (!RigExecFrozenFailsAsLive(&evaluator, UsdTimeCode(2.0), &why)) {
        ++failures;
        std::printf("FAIL singular frozen: %s\n", why.c_str());
    }
    std::vector<uint8_t> bytes;
    std::string error;
    RigExecTestPlayer player;
    if (!RigExecTestBakeAt(evaluator, 1.0, &bytes, &error) ||
        !player.Open(bytes, stage, &error)) {
        ++failures;
        std::printf("FAIL singular runtime: %s\n", error.c_str());
        return;
    }
    CHECK(!player.Play(2.0, &error));
    CHECK(error.find("no inverse") != std::string::npos);
}

} // namespace

int
main()
{
    PlugRegistry::GetInstance().RegisterPlugins(RIGEXEC_SCHEMA_RESOURCE_DIR);
    TestKernel();
    TestMeasures();
    TestMovesAnotherProperty();
    TestOverride();
    TestCycle();
    TestRefusals();
    TestSingularReference();
    if (failures) {
        std::printf("%d failures\n", failures);
        return 1;
    }
    std::printf("ok\n");
    return 0;
}
