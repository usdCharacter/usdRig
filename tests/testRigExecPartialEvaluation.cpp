// Evaluating part of a rig: that it says what the whole says, to the bit, and
// that the evaluator afterwards is as if it had not been.
#include "rigExec/api/partialEvaluation.h"

#include "rigExec/api/bakedProgram.h"
#include "rigExec/api/poseFrameReader.h"
#include "rigExec/api/poseQuery.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExecAuthoring/poseAuthoring.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecShapeStage.h"

#include "pxr/base/gf/rotation.h"
#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>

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

using Overrides = std::vector<RigExecValueOverride>;

RigExecValueOverride
Override(const SdfPath &property, double value)
{
    RigExecValueOverride out;
    out.prim = property.GetPrimPath();
    out.attribute = property.GetNameToken();
    out.value = VtValue(value);
    return out;
}

bool
Same(const char *what, const RigExecRigPose &expected,
     const RigExecRigPose &got)
{
    RigExecRigPose diff;
    RigExecComparePoses(expected, got, &diff);
    for (size_t i = 0; i < diff.diagnostics.size() && i < 5; ++i) {
        std::printf("%s: %s\n", what, diff.diagnostics[i].c_str());
    }
    return expected.valid && got.valid && diff.comparisonMismatches == 0 &&
           diff.diagnostics.empty();
}

/// Whether \p part's outputs are what \p whole has of \p frames, joints and
/// controls, and of \p weight.
bool
Agrees(const RigExecPartialEvaluation &part, const UsdStageRefPtr &stage,
       const RigExecRigPose &whole, const std::vector<SdfPath> &frames,
       const SdfPath &weight)
{
    const RigExecPoseFrameReader reader(whole);
    bool same = whole.valid;
    for (size_t i = 0; i < frames.size(); ++i) {
        const bool joint =
            stage->GetPrimAtPath(frames[i]).GetTypeName() == "RigExecJoint";
        const RigExecFrameDomain domain =
            joint ? RigExecFrameDomain::JointFrameFinal
                  : RigExecFrameDomain::ControlFrame;
        size_t index = 0;
        if (!reader.FindIndex(domain, frames[i], &index)) {
            std::printf("the whole has no %s\n", frames[i].GetText());
            return false;
        }
        const RigExecPointFrame a = reader.GetPointFrame(domain, index);
        const RigExecPointFrame b = part.GetFrame(i);
        for (size_t p = 0; p < a.points.size(); ++p) {
            same = same && a.points[p] == b.points[p];
        }
        same = same && a.flags == b.flags;
        if (!same) {
            std::printf("%s: %.17g %.17g %.17g is not %.17g %.17g %.17g\n",
                        frames[i].GetText(), a.points[1][0], a.points[1][1],
                        a.points[1][2], b.points[1][0], b.points[1][1],
                        b.points[1][2]);
            return false;
        }
    }
    const auto moved = whole.movedProperties.find(weight);
    if (!same || moved == whole.movedProperties.end()) {
        std::printf("the whole has no %s\n", weight.GetText());
        return false;
    }
    const float expected = moved->second.Get<float>();
    if (expected != part.GetWeight(0)) {
        std::printf("%s: %.9g is not %.9g\n", weight.GetText(), expected,
                    part.GetWeight(0));
    }
    return expected == part.GetWeight(0);
}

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

/// What the last generation left at \p path for what reads after it.
VtValue
Resolved(const RigExecRigEvaluator &evaluator, const SdfPath &path)
{
    const VtValue *value =
        RigExecBakedProgramAccess::StepGraph(*evaluator.GetBakedProgram())
            .resolvedInputs->Find(path);
    return value ? *value : VtValue();
}

/// Through the poses of an animated character, each tried and dropped.
void
TestCharacter()
{
    const UsdStageRefPtr stage = UsdStage::Open(
        std::string(RIGEXEC_EXAMPLES_DIR) + "/biped/Biped_stack_anim.usda");
    CHECK(stage);
    if (!stage) {
        return;
    }
    const SdfPath rig = FindRig(stage);
    // One is used in parts and one only as a whole.
    RigExecRigEvaluator tried(stage, rig), untouched(stage, rig);
    CHECK(tried.Compile() && untouched.Compile());
    int poses = 0, compared = 0, moved = 0;
    size_t most = 0;
    for (const UsdPrim &prim : stage->Traverse()) {
        if (prim.GetTypeName() != "RigExecPose" || poses++ % 9) {
            continue;
        }
        RigExecPoseGoal goal;
        try {
            goal = RigExecReadPoseGoal(stage, prim.GetPath());
        } catch (const std::invalid_argument &) {
            // Records no controls.
            continue;
        }
        SdfPathVector drivers;
        prim.GetParent()
            .GetRelationship(TfToken("rigExec:driver"))
            .GetTargets(&drivers);
        if (!goal.refused.empty() || drivers.size() != 1) {
            continue;
        }
        const SdfPath weight =
            prim.GetPath().AppendProperty(TfToken("outputs:weight"));
        std::vector<SdfPath> frames = {drivers[0]};
        for (UsdPrim up = stage->GetPrimAtPath(drivers[0]).GetParent(); up;
             up = up.GetParent()) {
            if (up.GetTypeName() == "RigExecJoint" ||
                up.GetTypeName() == "RigExecControl") {
                frames.push_back(up.GetPath());
                break;
            }
        }
        const UsdTimeCode time(20.0 + double(compared * 7 % 100));
        // What the evaluator is left with every other time.
        Overrides standing;
        if (compared % 2 && !goal.values.empty()) {
            standing.push_back(Override(goal.values.back().property, 7.0));
        }
        tried.SetInteractiveOverrides(standing);
        untouched.SetInteractiveOverrides(standing);
        // Of either state: not evaluated since, and evaluated.
        if (compared % 3) {
            tried.Evaluate(time);
        }
        {
            RigExecPartialEvaluation part(tried, time, frames, {weight});
            if (!part.IsValid()) {
                std::printf("%s: %s\n", weight.GetText(),
                            part.GetReason().c_str());
            }
            CHECK(part.IsValid());
            if (!part.IsValid()) {
                continue;
            }
            most = std::max(most, part.GetOperationCount());
            const size_t whole = tried.GetBakedGenerationCount();
            for (const double share : {1.0, 0.4, 0.0}) {
                Overrides overrides;
                for (const RigExecControlValue &one : goal.values) {
                    overrides.push_back(
                        Override(one.property, share * one.value + 0.1));
                }
                CHECK(part.Evaluate(overrides));
                untouched.SetInteractiveOverrides(overrides);
                const RigExecRigPose full = untouched.Evaluate(time);
                CHECK(Agrees(part, stage, full, frames, weight));
                moved += part.GetWeight(0) > 0.0f;
            }
            // Without the evaluator's own overrides.
            CHECK(part.Evaluate({}));
            untouched.ClearInteractiveOverrides();
            CHECK(
                Agrees(part, stage, untouched.Evaluate(time), frames, weight));
            CHECK(tried.GetBakedGenerationCount() == whole);
        }
        CHECK(tried.GetInteractiveOverrides().size() == standing.size());
        untouched.SetInteractiveOverrides(standing);
        CHECK(Same("after", untouched.Evaluate(time), tried.Evaluate(time)));
        // And the next thing dragged after one more try.
        {
            RigExecPartialEvaluation part(tried, time, frames, {weight});
            Overrides overrides;
            for (const RigExecControlValue &one : goal.values) {
                overrides.push_back(Override(one.property, one.value));
            }
            CHECK(part.Evaluate(overrides));
        }
        // The same values, which that left nothing to do for.
        standing.clear();
        for (const RigExecControlValue &one : goal.values) {
            standing.push_back(Override(one.property, one.value));
        }
        tried.SetInteractiveOverrides(standing);
        untouched.SetInteractiveOverrides(standing);
        CHECK(Same("dragged", untouched.Evaluate(time), tried.Evaluate(time)));
        ++compared;
    }
    std::printf("%d of %d poses compared, %d weights on, at most %zu "
                "operations\n",
                compared, poses, moved, most);
    CHECK(compared >= 10 && moved > compared);

    // Every joint and control that can be apart, under every control turned.
    const UsdTimeCode time(33.0);
    tried.ClearInteractiveOverrides();
    tried.Evaluate(time);
    std::vector<SdfPath> frames;
    Overrides turned, inputs;
    SdfPath weight;
    int refused = 0;
    for (const UsdPrim &prim : stage->Traverse()) {
        const bool control = prim.GetTypeName() == "RigExecControl";
        if (prim.GetTypeName() == "RigExecPose" && weight.IsEmpty()) {
            weight = prim.GetPath().AppendProperty(TfToken("outputs:weight"));
        }
        if (control || prim.GetTypeName() == "RigExecJoint") {
            const RigExecPartialEvaluation part(tried, time, {prim.GetPath()},
                                                {});
            if (part.IsValid()) {
                frames.push_back(prim.GetPath());
            } else {
                ++refused;
            }
        }
        // How much and whether each constraint and mover works.
        for (const char *name : {"inputs:defaultWeight", "inputs:enabled"}) {
            VtValue value;
            const UsdAttribute input = prim.GetAttribute(TfToken(name));
            if (input && input.Get(&value, time)) {
                RigExecValueOverride one = Override(input.GetPath(), 0.0);
                one.value =
                    value.IsHolding<bool>() ? VtValue(false) : VtValue(0.6f);
                inputs.push_back(one);
            }
        }
        // Its switches too.
        for (const UsdAttribute &avar :
             control ? prim.GetAttributes() : std::vector<UsdAttribute>()) {
            double value = 0.0;
            if (avar.GetTypeName() == SdfValueTypeNames->Double &&
                TfStringStartsWith(avar.GetName().GetString(), "avars:") &&
                avar.Get(&value, time)) {
                turned.push_back(Override(avar.GetPath(), value + 0.4));
            }
        }
    }
    const VtValue left = Resolved(tried, weight);
    CHECK(!left.IsEmpty());
    {
        RigExecPartialEvaluation part(tried, time, frames, {weight});
        CHECK(part.IsValid() && part.Evaluate(turned));
        untouched.SetInteractiveOverrides(turned);
        CHECK(Agrees(part, stage, untouched.Evaluate(time), frames, weight));
        // The inputs that take a value, a tenth at a time. What the whole
        // refuses is refused.
        Overrides taken;
        for (size_t i = 0; i < inputs.size(); i += 4) {
            if (part.Evaluate({inputs[i]})) {
                taken.push_back(inputs[i]);
            }
        }
        inputs = taken;
        int agreed = 0;
        for (size_t tenth = 0; tenth < 10; ++tenth) {
            Overrides some = {turned[tenth]};
            for (size_t i = tenth; i < inputs.size(); i += 10) {
                some.push_back(inputs[i]);
            }
            const bool ran = part.Evaluate(some);
            untouched.SetInteractiveOverrides(some);
            const RigExecRigPose whole = untouched.Evaluate(time);
            const bool agrees =
                ran && Agrees(part, stage, whole, frames, weight);
            CHECK(agrees || (!ran && !whole.valid));
            agreed += agrees;
        }
        std::printf("%d of 10 parts of %zu inputs evaluate\n", agreed,
                    inputs.size());
        CHECK(agreed > 0);
        std::printf("%zu frames apart, %d not, %zu operations, %zu values\n",
                    frames.size(), refused, part.GetOperationCount(),
                    turned.size());
    }
    CHECK(Resolved(tried, weight) == left);
    // Refused are the controls that a match of IK and FK shows elsewhere.
    CHECK(frames.size() > 100 && refused > 0);
    untouched.ClearInteractiveOverrides();
    CHECK(Same("every", untouched.Evaluate(time), tried.Evaluate(time)));
}

/// A joint that a constraint pulls as far as a volume weight says, whose
/// inputs are arrays, sampled points and what a connection leads to. With
/// \p chains, movers of properties run as well; with \p upstream, a scene index gives the connected input.
void
TestVolumes(bool chains, bool upstream)
{
    const UsdStageRefPtr stage =
        UsdStage::Open(std::string(RIGEXEC_FIXTURES_DIR) +
                       "/oneloop_s9_envelope_volumes.usda");
    CHECK(stage);
    if (!stage) {
        return;
    }
    const SdfPath rig("/EnvelopeAsset/Rig"), geom("/EnvelopeAsset/Geom");
    const SdfPath volume = rig.AppendPath(SdfPath("Weights/PoseBase"));
    const SdfPath joint = rig.AppendPath(SdfPath("Joints/Base"));
    // The range of the falloff comes from elsewhere.
    const UsdAttribute range =
        stage->GetPrimAtPath(rig.AppendPath(SdfPath("Channels")))
            .CreateAttribute(TfToken("range"), SdfValueTypeNames->Float);
    range.Set(4.0f);
    stage
        ->GetAttributeAtPath(
            volume.AppendProperty(TfToken("inputs:falloffMax")))
        .SetConnections({range.GetPath()});
    // Off the middle of the volume, where its range counts.
    stage
        ->GetAttributeAtPath(geom.AppendPath(SdfPath("Samples"))
                                 .AppendProperty(TfToken("points")))
        .Set(VtVec3fArray{GfVec3f(1.0f, 0, 0)}, UsdTimeCode(1));
    if (!chains) {
        stage->GetPrimAtPath(rig.AppendPath(SdfPath("Properties")))
            .SetActive(false);
    }
    RigExecRigEvaluator tried(stage, rig), untouched(stage, rig);
    CHECK(tried.Compile() && untouched.Compile());
    const UsdTimeCode time(1);
    if (upstream) {
        RigExecValueOverride given = Override(range.GetPath(), 0.0);
        given.value = VtValue(6.0f);
        tried.SetUpstreamInputs({given});
        untouched.SetUpstreamInputs({given});
    }
    const SdfPath channel = rig.AppendPath(SdfPath("Channels.base"));
    CHECK(tried.Evaluate(time).valid);
    const VtValue left = Resolved(tried, channel);
    const VtValue leftRange = Resolved(tried, range.GetPath());
    CHECK(left.IsEmpty() == !chains && leftRange.IsEmpty() == !upstream);
    const auto with = [](const SdfPath &path, const VtValue &value) {
        RigExecValueOverride one = Override(path, 0.0);
        one.value = value;
        return Overrides{one};
    };
    const SdfPath samples =
        volume.AppendProperty(TfToken("inputs:falloffSamples"));
    const SdfPath points =
        geom.AppendPath(SdfPath("Samples")).AppendProperty(TfToken("points"));
    const std::vector<std::pair<const char *, Overrides>> cases = {
        {"nothing", {}},
        {"an array", with(samples, VtValue(VtFloatArray{0.25f, 0.25f}))},
        {"another array", with(samples, VtValue(VtFloatArray{0.75f, 0.75f}))},
        {"sampled points",
         with(points, VtValue(VtVec3fArray{GfVec3f(1.0f, 0, 0)}))},
        {"a connected input", with(range.GetPath(), VtValue(2.5f))},
        {"another connected input", with(range.GetPath(), VtValue(8.0f))},
        {"nothing again", {}}};
    std::set<double> stood;
    {
        RigExecPartialEvaluation part(tried, time, {joint}, {});
        CHECK(part.IsValid());
        if (!part.IsValid()) {
            std::printf("%s\n", part.GetReason().c_str());
            return;
        }
        for (const auto &[what, overrides] : cases) {
            const bool ran = part.Evaluate(overrides);
            untouched.SetInteractiveOverrides(overrides);
            const RigExecRigPose whole = untouched.Evaluate(time);
            const RigExecPoseFrameReader reader(whole);
            size_t index = 0;
            if (&overrides == &cases[3].second) {
                // No evaluation takes the points of a prim from an override.
                CHECK(!whole.valid && !ran);
                continue;
            }
            CHECK(whole.valid &&
                  reader.FindIndex(RigExecFrameDomain::JointFrameFinal, joint,
                                   &index));
            const double expected =
                reader.GetPointFrame(RigExecFrameDomain::JointFrameFinal, index)
                    .points[0][0];
            std::printf("%s: %g, apart %g\n", what, expected,
                        ran ? part.GetFrame(0).points[0][0] : -999.0);
            CHECK(ran && part.GetFrame(0).points[0][0] == expected);
            stood.insert(expected);
        }
    }
    CHECK(Resolved(tried, channel) == left &&
          Resolved(tried, range.GetPath()) == leftRange);
    // Each says something else, but for the refused one and the last.
    CHECK(stood.size() + 2 == cases.size());
    CHECK(Same("volumes", untouched.Evaluate(time), tried.Evaluate(time)));
}

struct Small {
    Small()
    {
        stage = ShapeStage();
        const SdfPath mover =
            RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
        PoseShapeStage(stage, 70.0, 0.0);
        RigExecNewPose pose;
        pose.driver = kShapeElbow;
        pose.rotation = GfQuatf(GfRotation(GfVec3d(0, 0, 1), 70.0).GetQuat());
        pose.controls = {{rz, 70.0}};
        weight = RigExecAddPose(stage, kShapeRig, pose, mover)
                     .pose.AppendProperty(TfToken("outputs:weight"));
        evaluator = std::make_unique<RigExecRigEvaluator>(stage, kShapeRig);
        CHECK(evaluator->Compile());
    }
    UsdStageRefPtr stage;
    SdfPath weight;
    const SdfPath rz = kShapeElbow.AppendProperty(TfToken("avars:rz"));
    std::unique_ptr<RigExecRigEvaluator> evaluator;
};

/// What it refuses, and an evaluator or stage that moves on under it.
void
TestLimits()
{
    Small small;
    RigExecRigEvaluator &evaluator = *small.evaluator;
    const UsdTimeCode time = UsdTimeCode::Default();
    {
        RigExecPartialEvaluation part(evaluator, time, {kShapeMesh}, {});
        CHECK(!part.IsValid() && !part.Evaluate({}) &&
              part.GetReason().find("Body") != std::string::npos);
        RigExecPartialEvaluation other(evaluator, time, {}, {small.rz});
        CHECK(!other.IsValid() && !other.GetReason().empty());
    }
    {
        RigExecPartialEvaluation part(evaluator, time, {kShapeElbow},
                                      {small.weight});
        CHECK(part.IsValid() && part.Evaluate({}));
        const float on = part.GetWeight(0);
        CHECK(part.Evaluate({Override(small.rz, 0.0)}));
        std::printf("bent %.4f, straight %.4f\n", on, part.GetWeight(0));
        CHECK(on > 0.99f && part.GetWeight(0) < 0.01f);
        // One the rig refuses leaves the next as good.
        RigExecValueOverride wrong = Override(small.rz, 0.0);
        wrong.attribute = TfToken();
        CHECK(!part.Evaluate({wrong}));
        CHECK(part.Evaluate({}) && part.GetWeight(0) == on);
        CHECK(part.Evaluate({Override(small.rz, 20.0)}));
        // The stage moves on, to what was tried last: no more of this, and
        // nothing of it is left.
        small.stage->GetAttributeAtPath(small.rz).Set(20.0);
        CHECK(!part.Evaluate({}));
    }
    RigExecRigEvaluator fresh(small.stage, kShapeRig);
    CHECK(fresh.Compile());
    CHECK(Same("edited", fresh.Evaluate(time), evaluator.Evaluate(time)));
    // And when the edit is to something else, and the values tried stand next.
    {
        RigExecPartialEvaluation part(evaluator, time, {kShapeElbow}, {});
        CHECK(part.Evaluate({Override(small.rz, 50.0)}));
        small.stage
            ->GetAttributeAtPath(kShapeElbow.AppendChild(TfToken("Wrist"))
                                     .AppendProperty(TfToken("avars:rx")))
            .Set(5.0);
    }
    evaluator.SetInteractiveOverrides({Override(small.rz, 50.0)});
    fresh.SetInteractiveOverrides({Override(small.rz, 50.0)});
    CHECK(Same("tried", fresh.Evaluate(time), evaluator.Evaluate(time)));
    evaluator.cpuReference = true;
    RigExecPartialEvaluation checked(evaluator, time, {kShapeElbow}, {});
    CHECK(!checked.IsValid());
}

/// The weights along a way, which are read this way, are those of the whole.
void
TestAlong()
{
    Small small;
    std::vector<RigExecSculptPose> way;
    for (const double turn : {0.0, 20.0, 45.0, 70.0}) {
        RigExecSculptPose pose;
        pose.overrides = {{small.rz, VtValue(turn)}};
        way.push_back(pose);
    }
    small.evaluator->Evaluate(way[0].time);
    const size_t before = small.evaluator->GetBakedGenerationCount();
    const std::vector<float> along =
        RigExecEvaluateAlong(*small.evaluator, small.stage, way, small.weight);
    CHECK(small.evaluator->GetBakedGenerationCount() == before);
    RigExecRigEvaluator whole(small.stage, kShapeRig);
    CHECK(whole.Compile() && along.size() == way.size());
    for (size_t i = 0; i < along.size(); ++i) {
        whole.SetInteractiveOverrides(
            {Override(small.rz, way[i].overrides[0].second.Get<double>())});
        CHECK(whole.Evaluate(way[i].time)
                  .movedProperties.at(small.weight)
                  .Get<float>() == along[i]);
    }
    CHECK(along[0] < 0.01f && along[3] > 0.99f);
}

} // namespace

int
main()
{
    PlugRegistry::GetInstance().RegisterPlugins(RIGEXEC_SCHEMA_RESOURCE_DIR);
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    TestLimits();
    TestAlong();
    TestVolumes(true, false);
    TestVolumes(false, false);
    TestVolumes(false, true);
    TestCharacter();
    std::printf(failures ? "%d failures\n" : "ok\n", failures);
    return failures ? 1 : 0;
}
