// Other points of the same number, given to every points attribute a rig can
// see: a skinned mesh, a wire's driver curve, the mesh a lattice, a delta
// mush or a smooth is laid on, a shape's target. The structure digest writes
// how many points there are and none of them, so such an edit asks no digest
// (testRigExecPaintedEdits); what a compile captured of the points has to be
// found by the program's own index then. The first edit is the first opinion
// of its layer, the second a value in the spec that is there, and the undo
// takes the spec away; after each the pose has to be the one a program built
// fresh on that stage gives.
// Over the documented examples, the numbered ones, and on the biped the
// meshes and curves its wires, lattices, delta mushes and smooths name.
//   testRigExecPointsEdits <examples dir>
#include "rigExec/api/bakedProgram.h"
#include "rigExec/api/rigEvaluator.h"

#include "pxr/base/gf/vec3f.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/vt/array.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/sdf/primSpec.h"
#include "pxr/usd/usd/editTarget.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <vector>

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

struct Counts {
    size_t stages = 0, edits = 0, kept = 0, rebuilt = 0, shown = 0;
};

// Whether \p pose is the one a program built fresh on \p stage gives.
bool
IsFresh(const std::string &what, const UsdStageRefPtr &stage,
        const SdfPath &rig, UsdTimeCode time, const RigExecRigPose &pose)
{
    RigExecRigEvaluator fresh(stage, rig);
    if (!fresh.Compile()) {
        // A stage the edit broke for a fresh compile too is no case.
        return true;
    }
    const RigExecRigPose expected = fresh.Evaluate(time);
    if (!expected.valid || !pose.valid) {
        if (expected.valid != pose.valid) {
            ++failures;
            std::printf("FAIL %s: a fresh compile is %s, the program %s\n",
                        what.c_str(), expected.valid ? "valid" : "invalid",
                        pose.valid ? "valid" : "invalid");
            return false;
        }
        return true;
    }
    RigExecRigPose diff;
    RigExecComparePoses(expected, pose, &diff);
    if (diff.comparisonMismatches != 0) {
        ++failures;
        std::printf("FAIL %s: %zu mismatch(es) with a fresh compile\n",
                    what.c_str(), diff.comparisonMismatches);
        for (size_t i = 0; i < diff.diagnostics.size() && i < 4; ++i) {
            std::printf("    %s\n", diff.diagnostics[i].c_str());
        }
        return false;
    }
    return true;
}

// Every attribute named points with a default of its own, under \p root.
std::vector<UsdAttribute>
PointsUnder(const UsdStageRefPtr &stage)
{
    std::vector<UsdAttribute> found;
    for (const UsdPrim &prim : stage->Traverse()) {
        const UsdAttribute points = prim.GetAttribute(TfToken("points"));
        VtVec3fArray value;
        if (points && !points.ValueMightBeTimeVarying() &&
            !points.HasAuthoredConnections() && points.Get(&value) &&
            !value.empty()) {
            found.push_back(points);
        }
    }
    return found;
}

// The points of what the biped's wires, lattices, delta mushes and smooths
// name, one of each kind, and of what one of its skins moves.
std::vector<UsdAttribute>
PointsOfDependents(const UsdStageRefPtr &stage)
{
    std::map<TfToken, size_t> taken;
    std::set<SdfPath> seen;
    std::vector<UsdAttribute> found;
    for (const UsdPrim &prim : stage->Traverse()) {
        const TfToken type = prim.GetTypeName();
        const std::string &name = type.GetString();
        if (name != "RigExecCurveMover" && name != "RigExecLatticeMover" &&
            name != "RigExecDeltaMushMover" && name != "RigExecSmoothMover" &&
            name != "RigExecSkinMover") {
            continue;
        }
        if (taken[type] >= 1) {
            continue;
        }
        bool any = false;
        for (const UsdRelationship &rel : prim.GetRelationships()) {
            SdfPathVector targets;
            rel.GetTargets(&targets);
            for (const SdfPath &target : targets) {
                const UsdPrim owner =
                    stage->GetPrimAtPath(target.GetPrimPath());
                const UsdAttribute points =
                    owner ? owner.GetAttribute(TfToken("points"))
                          : UsdAttribute();
                VtVec3fArray value;
                if (points && !points.ValueMightBeTimeVarying() &&
                    points.Get(&value) && !value.empty() &&
                    seen.insert(points.GetPath()).second) {
                    found.push_back(points);
                    any = true;
                }
            }
        }
        taken[type] += any ? 1 : 0;
    }
    return found;
}

void
Stroke(const UsdStageRefPtr &stage, const SdfPath &rig,
       const std::vector<UsdAttribute> &all, Counts *counts)
{
    // Into the session layer, which says nothing of them: the first stroke
    // brings a spec there, the second is a value in a spec that stays, and
    // the undo of both takes the spec away again.
    const SdfLayerHandle session = stage->GetSessionLayer();
    stage->SetEditTarget(session);
    RigExecRigEvaluator evaluator(stage, rig);
    if (!evaluator.Compile()) {
        return;
    }
    const UsdTimeCode time(stage->GetStartTimeCode());
    if (!evaluator.Evaluate(time).valid) {
        return;
    }
    ++counts->stages;
    const std::string name = stage->GetRootLayer()->GetDisplayName();
    for (const UsdAttribute &points : all) {
        VtVec3fArray rest;
        points.Get(&rest);
        VtVec3fArray moved = rest;
        // A dab at a fifth of them, off every axis.
        for (size_t i = 0; i < moved.size(); i += 5) {
            moved[i] += GfVec3f(0.031f, 0.047f, -0.023f);
        }
        const RigExecRigPose before = evaluator.Evaluate(time);
        const size_t builds = evaluator.GetBakedProgramBuildCount();
        const std::string what = name + " " + points.GetPath().GetString();
        CHECK(points.Set(moved));
        const RigExecRigPose pose = evaluator.Evaluate(time);
        const bool same = IsFresh(what, stage, rig, time, pose);
        RigExecRigPose diff;
        if (before.valid && pose.valid) {
            RigExecComparePoses(before, pose, &diff);
        }
        const bool rebuilt = evaluator.GetBakedProgramBuildCount() != builds;
        ++counts->edits;
        ++(rebuilt ? counts->rebuilt : counts->kept);
        counts->shown += diff.comparisonMismatches != 0;
        if (rebuilt || !same) {
            std::printf("  %s: %s, %s%s\n", what.c_str(),
                        rebuilt ? "rebuilt" : "kept",
                        diff.comparisonMismatches ? "seen in the pose"
                                                  : "not in the pose",
                        same ? "" : "  WRONG");
        }
        for (size_t i = 0; i < moved.size(); i += 7) {
            moved[i] += GfVec3f(-0.013f, 0.029f, 0.017f);
        }
        CHECK(points.Set(moved));
        IsFresh(what + ", again", stage, rig, time, evaluator.Evaluate(time));
        const SdfPrimSpecHandle owner =
            session->GetPrimAtPath(points.GetPrimPath());
        CHECK(owner);
        if (owner) {
            owner->RemoveProperty(owner->GetPropertyAtPath(points.GetPath()));
        }
        IsFresh(what + ", undone", stage, rig, time, evaluator.Evaluate(time));
    }
}

void
OverStage(const std::string &file, bool dependentsOnly, Counts *counts)
{
    const UsdStageRefPtr stage = UsdStage::Open(file);
    if (!stage) {
        return;
    }
    const std::vector<UsdAttribute> points =
        dependentsOnly ? PointsOfDependents(stage) : PointsUnder(stage);
    if (points.empty()) {
        return;
    }
    for (const UsdPrim &prim : stage->Traverse()) {
        if (prim.GetTypeName() == "RigExecRoot") {
            Stroke(stage, prim.GetPath(), points, counts);
        }
    }
}

// A mesh whose points hold time samples and no default, as baked or
// imported animation under a rig: there are no points at the default time
// and there are at a frame. An evaluator asked at the default time first
// has to give at the frame what one asked there alone gives.
void
TestSamplesAlone(const std::string &examples)
{
    const UsdStageRefPtr stage =
        UsdStage::Open(examples + "/02_TwoBoneIkLeg.usda");
    CHECK(stage);
    if (!stage) {
        return;
    }
    const SdfPath rig("/LegAsset/Rig");
    const UsdAttribute points =
        stage->GetAttributeAtPath(SdfPath("/LegAsset/Geom/LegStrip.points"));
    VtVec3fArray rest;
    CHECK(points && points.Get(&rest) && !rest.empty());
    CHECK(points.Set(rest, UsdTimeCode(1)) && points.Set(rest, UsdTimeCode(9)));
    CHECK(points.ClearDefault());
    VtVec3fArray none;
    CHECK(!points.Get(&none, UsdTimeCode::Default()));
    RigExecRigEvaluator alone(stage, rig);
    CHECK(alone.Compile());
    const RigExecRigPose wanted = alone.Evaluate(UsdTimeCode(5));
    CHECK(wanted.valid);
    RigExecRigEvaluator both(stage, rig);
    CHECK(both.Compile());
    const RigExecRigPose atDefault = both.Evaluate(UsdTimeCode::Default());
    std::printf("  samples alone: the default time is %s\n",
                atDefault.valid ? "posed" : "not posed");
    for (size_t i = 0; i < atDefault.diagnostics.size() && i < 3; ++i) {
        std::printf("    %s\n", atDefault.diagnostics[i].c_str());
    }
    const RigExecRigPose after = both.Evaluate(UsdTimeCode(5));
    CHECK(after.valid);
    for (size_t i = 0; !after.valid && i < after.diagnostics.size() && i < 3;
         ++i) {
        std::printf("    %s\n", after.diagnostics[i].c_str());
    }
    if (wanted.valid && after.valid) {
        RigExecRigPose diff;
        RigExecComparePoses(wanted, after, &diff);
        CHECK(diff.comparisonMismatches == 0);
    }
    // And back and forth once more.
    both.Evaluate(UsdTimeCode::Default());
    CHECK(both.Evaluate(UsdTimeCode(5)).valid);
}

} // namespace

int
main(int argc, char **argv)
{
    if (argc < 2) {
        std::printf("usage: testRigExecPointsEdits <examples dir>\n");
        return 2;
    }
    if (PlugRegistry::GetInstance()
            .RegisterPlugins(TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR))
            .empty()) {
        std::printf("FATAL: no schema plugin at %s\n",
                    RIGEXEC_SCHEMA_RESOURCE_DIR);
        return 2;
    }
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    const std::string examples = argv[1];
    TestSamplesAlone(examples);
    Counts counts;
    for (const std::string &folder : {examples, examples + "/../docs/examples",
                                      examples + "/../tests/fixtures"}) {
        std::vector<std::string> files;
        std::error_code error;
        for (const auto &entry :
             std::filesystem::directory_iterator(folder, error)) {
            if (entry.path().extension() == ".usda") {
                files.push_back(entry.path().generic_string());
            }
        }
        std::sort(files.begin(), files.end());
        for (const std::string &file : files) {
            OverStage(file, false, &counts);
        }
    }
    OverStage(examples + "/biped/Biped_stack.usda", true, &counts);
    std::printf("%zu rig(s), %zu edit(s): %zu kept, %zu rebuilt, %zu seen in "
                "the pose\n",
                counts.stages, counts.edits, counts.kept, counts.rebuilt,
                counts.shown);
    // Not vacuous: rigs were found, and edits the pose shows among them.
    CHECK(counts.stages > 10 && counts.shown > 10);
    std::printf("testRigExecPointsEdits: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
