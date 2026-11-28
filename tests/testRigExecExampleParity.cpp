// Every registered example runs through the shared graph, including held
// interactive drags and their release. Independent scalar reference checks
// remain enabled; compile or admission refusal is a failure, never a skip.
// argv[1] = path to the examples directory.
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/api/types.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/vt/value.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/stage.h"

#include <cstdio>
#include <string>
#include <vector>

#include "rigExecExampleFixtures.h"

using namespace rigExec;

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

SdfPath
FindRig(const UsdStageRefPtr &stage)
{
    for (const UsdPrim &prim : stage->Traverse()) {
        if (prim.GetTypeName() == "RigExecRoot") {
            return prim.GetPath();
        }
    }
    return SdfPath();
}

std::vector<UsdTimeCode>
ParseFrames(const std::string &text)
{
    std::vector<UsdTimeCode> frames;
    for (const std::string &piece : TfStringSplit(text, ",")) {
        if (!piece.empty()) {
            frames.push_back(UsdTimeCode(TfStringToDouble(piece)));
        }
    }
    return frames;
}

// A drag is a value, and the value has to be the attribute's own type: an
// override holding a double where the input is a float never reaches the
// input, so the fixture must provide the exact declared scalar type.
bool
BumpedValue(const UsdAttribute &attribute, double delta, VtValue *out)
{
    if (!attribute) {
        return false;
    }
    const SdfValueTypeName type = attribute.GetTypeName();
    if (type == SdfValueTypeNames->Double) {
        double value = 0.0;
        attribute.Get(&value, UsdTimeCode::Default());
        *out = VtValue(value + delta);
        return true;
    }
    if (type == SdfValueTypeNames->Float) {
        float value = 0.0f;
        attribute.Get(&value, UsdTimeCode::Default());
        *out = VtValue(float(value + delta));
        return true;
    }
    return false;
}

// Operator drags the table's +0.25 takes to a value the operator refuses:
// each such generation is invalid and reports the operator's own error,
// "<operatorPrim>: node N (<op>) failed: <why>", or for an input its node
// looks up, "<operatorPrim>: <why>". Every drag not listed here must stay
// valid.
struct InvalidDrag {
    const char *stage;
    const char *why;
    bool lookedUp = false;
    // The mover whose node fails, when the drag reaches it through another;
    // null for the dragged operator itself.
    const char *failing = nullptr;
    // The one frame the drag fails at, every other staying valid; 0 for all.
    double onlyAt = 0.0;
};
constexpr const char *kConstraintWeight =
    "inputs:defaultWeight is outside finite [0, 1]";
const InvalidDrag kInvalidOperatorDrags[] = {
    // Seg2W paints every point: a default weight other than 0 is refused.
    {"01_FkChainTail.usda",
     "StaticWeights: a dense packet's default weight is not 0"},
    // FinW and CageW are strict constants at 1: 1.25 is out of range.
    {"05_TwistRibbonSpine.usda",
     "StaticWeights: a weight is not finite or outside [0, 1]"},
    {"13_ReadPhases.usda",
     "StaticWeights: a weight is not finite or outside [0, 1]"},
    // The surface projection's own default weight: 1.25 is out of range.
    {"07_SurfaceDrape.usda",
     "SurfaceProject: a default weight is not finite or outside [0, 1]"},
    // The patches' default weights: 1.25 is out of range.
    {"12_PatchCurve.usda",
     "MoverBlend: a default weight is not finite or outside [0, 1]"},
    {"17_PatchCurveShapes.usda",
     "MoverBlend: a default weight is not finite or outside [0, 1]"},
    {"18_PatchMouth.usda",
     "MoverBlend: a default weight is not finite or outside [0, 1]"},
    // The full-strength matrix's own default weight: 1.25 is out of range.
    {"20_MatrixSphere.usda",
     "MatrixDeform: a default weight is not finite or outside [0, 1]"},
    // The dragged gain lifts GainCard's connected weight past 1 at 1024 alone.
    {"16_ConnectionReadPhases.usda",
     "MatrixDeform: a default weight is not finite or outside [0, 1]", false,
     "/PhaseConnectAsset/Rig/Movers/Cards/GainCard", 1024.0},
    {"simple_rig.usd",
     "MatrixDeform: a default weight is not finite or outside [0, 1]"},
    {"simple_rig_anim.usd",
     "MatrixDeform: a default weight is not finite or outside [0, 1]"},
    // A constraint's default weight at 1: 1.25 is out of range.
    {"08_AimEyes.usda", kConstraintWeight, true},
    {"10_AimXformTurret.usda", kConstraintWeight, true},
    {"aim_par_combo_flattened.usd", kConstraintWeight, true},
    {"aimtest.usda", kConstraintWeight, true},
    {"aimtest_points.usda", kConstraintWeight, true},
    {"biped/Biped.usda", kConstraintWeight, true},
    {"biped/Biped_anim.usda", kConstraintWeight, true},
    {"biped/Biped_body.usda", kConstraintWeight, true},
    {"biped/Biped_stack.usda", kConstraintWeight, true},
    {"par_rot_aim.usd", kConstraintWeight, true},
    {"par_rot_aim_redorder.usd", kConstraintWeight, true},
    {"rigexec_flat.usda", kConstraintWeight, true},
    {"rot_par_combo.usd", kConstraintWeight, true},
    {"rotateConstraint.usda", kConstraintWeight, true},
};

const InvalidDrag *
ExpectedDragError(const std::string &stage)
{
    for (const InvalidDrag &drag : kInvalidOperatorDrags) {
        if (stage == drag.stage) {
            return &drag;
        }
    }
    return nullptr;
}

bool
ReportsOperatorError(const RigExecRigPose &pose, const std::string &prim,
                     const InvalidDrag &expected)
{
    const std::string why = expected.why;
    const std::string head = prim + ": node ";
    const std::string tail = " failed: " + why;
    for (const std::string &line : pose.diagnostics) {
        if (expected.lookedUp) {
            if (line == prim + ": " + why)
                return true;
            continue;
        }
        if (line.compare(0, head.size(), head) == 0 &&
            line.size() >= tail.size() &&
            line.compare(line.size() - tail.size(), tail.size(), tail) == 0) {
            return true;
        }
    }
    return false;
}

// One drag, held across the fixture's frames. \p generations is the running
// count the caller has already seen; it is advanced by the frames evaluated
// here, and a mismatch between the two is the whole point of the exercise --
// see the file comment.
// Each frame is evaluated TWICE. SetInteractiveOverrides invalidates the
// static input cache on the way in and on the way out, and a cache that
// refilled during the drag gets its chance to hold the overridden value only
// on a second pass.
void
DragOne(const std::string &where, RigExecRigEvaluator *rig,
        const std::vector<RigExecValueOverride> &overrides,
        const std::vector<UsdTimeCode> &frames, size_t *generations,
        const InvalidDrag *expected = nullptr,
        const std::string &failingPrim = std::string())
{
    // A drag is placed on the standing program: valid or not, it never
    // rebuilds it.
    const size_t buildAttempts = rig->GetBakedProgramBuildAttemptCount();
    rig->SetInteractiveOverrides(overrides);
    for (const UsdTimeCode frame : frames) {
        const InvalidDrag *failsHere =
            expected && expected->onlyAt != 0.0 &&
                    frame.GetValue() != expected->onlyAt
                ? nullptr
                : expected;
        const std::string failing =
            failsHere && failsHere->failing ? failsHere->failing : failingPrim;
        for (int pass = 0; pass < 2; ++pass) {
            const RigExecRigPose pose = rig->Evaluate(frame);
            if (failsHere) {
                const char *expectedError = failsHere->why;
                // A failed generation is not one the program answered.
                if (pose.valid) {
                    ++failures;
                    std::printf("FAIL %s: valid at %g; expected \"%s\"\n",
                                where.c_str(), frame.GetValue(), expectedError);
                    ++*generations;
                } else if (!ReportsOperatorError(pose, failing, *failsHere)) {
                    ++failures;
                    std::printf("FAIL %s: invalid at %g without \"%s\"\n",
                                where.c_str(), frame.GetValue(), expectedError);
                    for (const std::string &diagnostic : pose.diagnostics) {
                        std::printf("    %s\n", diagnostic.c_str());
                    }
                }
            } else {
                if (!pose.valid) {
                    ++failures;
                    std::printf("FAIL %s: an invalid generation under a "
                                "drag at %g\n",
                                where.c_str(), frame.GetValue());
                    for (const std::string &diagnostic : pose.diagnostics) {
                        std::printf("    %s\n", diagnostic.c_str());
                    }
                }
                ++*generations;
            }
            CHECK(pose.referenceMismatches == 0);
            if (pose.comparisonMismatches) {
                ++failures;
                std::printf("FAIL %s: %zu baked parity mismatch(es) at %g\n",
                            where.c_str(), pose.comparisonMismatches,
                            frame.GetValue());
                for (const std::string &diagnostic : pose.diagnostics) {
                    std::printf("    %s\n", diagnostic.c_str());
                }
            }
        }
    }
    if (rig->GetBakedProgramBuildAttemptCount() != buildAttempts) {
        ++failures;
        std::printf("FAIL %s: the drag rebuilt the program %zu time(s)\n",
                    where.c_str(),
                    rig->GetBakedProgramBuildAttemptCount() - buildAttempts);
    }
    // Every valid generation must execute through the graph.
    if (rig->GetBakedGenerationCount() != *generations) {
        ++failures;
        std::printf("FAIL %s: %zu of %zu generation(s) came from the "
                    "program; the drag was not placed\n",
                    where.c_str(), rig->GetBakedGenerationCount(),
                    *generations);
    }
    rig->ClearInteractiveOverrides();
}

void
TestOneFixture(const std::string &examplesDir,
               const RigExecExampleFixture &fixture)
{
    const std::string where = fixture.stage;
    const UsdStageRefPtr stage = UsdStage::Open(examplesDir + "/" + where);
    CHECK(stage);
    if (!stage) {
        return;
    }
    const SdfPath rigPath = FindRig(stage);
    CHECK(!rigPath.IsEmpty());
    if (rigPath.IsEmpty()) {
        return;
    }
    const std::vector<UsdTimeCode> frames = ParseFrames(fixture.frames);
    CHECK(!frames.empty());
    if (frames.empty()) {
        return;
    }

    RigExecRigEvaluator rig(stage, rigPath);
    // The guide frames are one of the compared domains and the tool's
    // entries ask for them, so this suite must too or the two halves of the
    // table measure different things.
    rig.SetSolverGuidesEnabled(true);
    rig.cpuReference = true;
    std::vector<std::string> errors;
    if (!rig.Compile(&errors)) {
        ++failures;
        std::printf("FAIL %s: does not compile\n", where.c_str());
        for (const std::string &error : errors) {
            std::printf("    %s\n", error.c_str());
        }
        return;
    }
    // All registered fixtures require graph admission.
    std::vector<std::string> reasons;
    if (!rig.IsBakeable(&reasons)) {
        ++failures;
        std::printf("FAIL %s: graph admission declined\n", where.c_str());
        for (const std::string &reason : reasons) {
            std::printf("    %s\n", reason.c_str());
        }
        return;
    }

    // The authored rig first, across every frame of the fixture.
    size_t generations = 0;
    for (const UsdTimeCode frame : frames) {
        const RigExecRigPose pose = rig.Evaluate(frame);
        ++generations;
        CHECK(pose.valid);
        CHECK(pose.referenceMismatches == 0);
        if (pose.comparisonMismatches) {
            ++failures;
            std::printf("FAIL %s: %zu baked parity mismatch(es) at %g\n",
                        where.c_str(), pose.comparisonMismatches,
                        frame.GetValue());
            for (const std::string &diagnostic : pose.diagnostics) {
                std::printf("    %s\n", diagnostic.c_str());
            }
        }
    }
    if (rig.GetBakedGenerationCount() != generations) {
        ++failures;
        std::printf("FAIL %s: %zu of %zu authored generation(s) came from "
                    "the program\n",
                    where.c_str(), rig.GetBakedGenerationCount(), generations);
    }

    // The animator's drag: a control avar. Skipped where the example authors
    // no controls -- 04, 06, 07 and the constraint stages pose their rigs
    // from plain Xforms -- which the table records as an empty field rather
    // than leaving a search to guess at.
    if (*fixture.controlPrim) {
        const SdfPath control(fixture.controlPrim);
        const TfToken avar(fixture.controlAvar);
        const UsdPrim prim = stage->GetPrimAtPath(control);
        VtValue dragged;
        if (!prim || !BumpedValue(prim.GetAttribute(avar), 0.5, &dragged)) {
            ++failures;
            std::printf("FAIL %s: no double or float %s on %s\n", where.c_str(),
                        avar.GetText(), control.GetText());
        } else {
            DragOne(where + " (control avar)", &rig,
                    {RigExecValueOverride{control, TfToken(), avar, dragged}},
                    frames, &generations);
        }
    }

    // The rigger's drag: an operator's own input, which places by a
    // different rule -- the prim has to be routed through the generation's
    // resolved inputs, not merely registered as a bound value. Empty only
    // for a stage that authors no operator at all (components/spider_leg.usd
    // is a joint hierarchy and nothing else); the table refuses a record
    // that names one half of the pair, so this cannot hide a typo.
    if (*fixture.operatorPrim) {
        const SdfPath op(fixture.operatorPrim);
        const TfToken input(fixture.operatorInput);
        const UsdPrim prim = stage->GetPrimAtPath(op);
        VtValue dragged;
        if (!prim || !BumpedValue(prim.GetAttribute(input), 0.25, &dragged)) {
            ++failures;
            std::printf("FAIL %s: no double or float %s on %s\n", where.c_str(),
                        input.GetText(), op.GetText());
        } else {
            DragOne(where + " (operator input)", &rig,
                    {RigExecValueOverride{op, TfToken(), input, dragged}},
                    frames, &generations, ExpectedDragError(where),
                    op.GetString());
        }
    }

    // Releasing a drag must restore authored inputs.
    const RigExecRigPose released = rig.Evaluate(frames.front());
    ++generations;
    CHECK(released.valid);
    CHECK(released.referenceMismatches == 0);
    CHECK(released.comparisonMismatches == 0);
    CHECK(rig.GetBakedGenerationCount() == generations);
    std::printf("  %-34s %2zu frame(s), %zu generation(s) from the program\n",
                where.c_str(), frames.size(), rig.GetBakedGenerationCount());
}

std::string
SchemaResourceDir(const std::string &examplesDir)
{
#ifdef RIGEXEC_SCHEMA_RESOURCE_DIR
    (void)examplesDir;
    return TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR);
#else
    return TfAbsPath(examplesDir + "/../plugin/rigExecSchema/resources");
#endif
}

} // namespace

int
main(int argc, char **argv)
{
    if (argc < 2) {
        std::printf("usage: testRigExecExampleParity <examplesDir>\n");
        return 2;
    }
    const std::string examplesDir = argv[1];
    const std::string resources = SchemaResourceDir(examplesDir);
    if (PlugRegistry::GetInstance().RegisterPlugins(resources).empty()) {
        std::printf("FATAL: no schema plugin found at %s\n", resources.c_str());
        return 2;
    }

    size_t baked = 0;
    for (const RigExecExampleFixture &fixture : kRigExecExampleFixtures) {
        TestOneFixture(examplesDir, fixture);
        ++baked;
    }
    // An empty sweep passes silently and proves nothing, and the table
    // shrinking to no bakeable fixture is a regression rather than a rest.
    CHECK(baked > 0);
    CHECK(baked ==
          sizeof(kRigExecExampleFixtures) / sizeof(kRigExecExampleFixtures[0]));

    std::printf("%s: %zu registered fixture(s) of %zu, %d failure(s)\n",
                failures ? "FAILED" : "ok", baked,
                sizeof(kRigExecExampleFixtures) /
                    sizeof(kRigExecExampleFixtures[0]),
                failures);
    return failures ? 1 : 0;
}
