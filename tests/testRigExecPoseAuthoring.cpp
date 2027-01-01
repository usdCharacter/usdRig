// Poses: adding one where the rig stands, going to it, and asking what fires
// there. Every weight is read from an evaluation of the authored stage.
#include "rigExecAuthoring/poseAuthoring.h"

#include "rigExec/api/poseFrameReader.h"
#include "rigExec/api/poseQuery.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/internal/valueAddress.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecScene/poseDriver.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/usd/usd/editContext.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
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

const SdfPath kWrist = kShapeElbow.AppendChild(TfToken("Wrist"));
const SdfPath kElbowRz = kShapeElbow.AppendProperty(TfToken("avars:rz"));
const SdfPath kWristRx = kWrist.AppendProperty(TfToken("avars:rx"));

bool
Near(double a, double b, double tolerance = 1e-5)
{
    return std::abs(a - b) <= tolerance;
}

SdfPath
Weight(const SdfPath &prim, bool pose)
{
    return prim.AppendProperty(
        TfToken(pose ? "outputs:weight" : "inputs:weight"));
}

std::string
Text(const UsdStageRefPtr &stage)
{
    std::string text;
    stage->GetRootLayer()->ExportToString(&text);
    return text;
}

/// Whether \p edit refuses with \p why in its reason and leaves the stage as
/// it was.
bool
Refuses(const UsdStageRefPtr &stage, const std::string &why,
        const std::function<void()> &edit)
{
    const std::string before = Text(stage);
    try {
        edit();
    } catch (const std::invalid_argument &error) {
        const std::string what = error.what();
        if (what.find(why) == std::string::npos) {
            std::printf("reason: %s\n", what.c_str());
            return false;
        }
        return Text(stage) == before;
    }
    return false;
}

struct Eval {
    explicit Eval(const UsdStageRefPtr &stage)
        : stage(stage), evaluator(stage, kShapeRig)
    {
        CHECK(evaluator.Compile());
    }
    RigExecRigPose At(const RigExecSculptPose &pose = {})
    {
        std::vector<RigExecValueOverride> overrides;
        for (const auto &[path, value] : pose.overrides) {
            RigExecValueOverride entry;
            entry.prim = path.GetPrimPath();
            entry.attribute = path.GetNameToken();
            entry.value = value;
            overrides.push_back(entry);
        }
        evaluator.SetInteractiveOverrides(overrides);
        const RigExecRigPose result = evaluator.Evaluate(pose.time);
        CHECK(result.valid);
        return result;
    }
    float Of(const SdfPath &property, const RigExecSculptPose &pose = {})
    {
        return RigExecEvaluateAlong(evaluator, stage, {pose}, property)[0];
    }
    UsdStageRefPtr stage;
    RigExecRigEvaluator evaluator;
};

RigExecSculptPose
Preview(const RigExecPoseGoal &goal)
{
    RigExecSculptPose pose;
    for (const RigExecControlValue &control : goal.values) {
        pose.overrides.emplace_back(control.property, VtValue(control.value));
    }
    return pose;
}

/// "Add pose here": what a tool does with the rig standing in a pose.
RigExecAddedPose
AddHere(const UsdStageRefPtr &stage, const SdfPath &control,
        const SdfPath &mover, const std::string &name = std::string())
{
    Eval eval(stage);
    const SdfPath joint =
        RigExecFindTurnedJoint(eval.evaluator, stage, {control});
    const RigExecDriverReading reading =
        RigExecMeasureDriver(stage, joint, eval.At());
    CHECK(reading.ok);
    double value = 0.0;
    stage->GetAttributeAtPath(control).Get(&value);
    RigExecNewPose pose;
    pose.driver = joint;
    pose.rotation = reading.rotation;
    pose.translation = reading.translation;
    pose.controls = {{control, value}};
    pose.name = name;
    return RigExecAddPose(stage, kShapeRig, pose, mover);
}

UsdStageRefPtr
Stage(SdfPath *mover)
{
    const UsdStageRefPtr stage = ShapeStage();
    *mover = RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    return stage;
}

void
TestAddPose()
{
    SdfPath mover;
    const UsdStageRefPtr stage = Stage(&mover);
    PoseShapeStage(stage, 70.0, 0.0);
    {
        Eval eval(stage);
        CHECK(RigExecFindTurnedJoint(eval.evaluator, stage, {kElbowRz}) ==
              kShapeElbow);
        CHECK(RigExecFindTurnedJoint(eval.evaluator, stage, {kWristRx})
                  .IsEmpty());
        const RigExecDriverReading reading =
            RigExecMeasureDriver(stage, kShapeElbow, eval.At());
        CHECK(reading.ok && Near(reading.angle, 70.0 * M_PI / 180.0));
        CHECK(GfVec3f(reading.translation).GetLength() < 1e-5f);
        // The wrist only follows, so it stands at its rest.
        CHECK(RigExecMeasureDriver(stage, kWrist, eval.At()).angle < 1e-3f);
        CHECK(!RigExecMeasureDriver(stage, kShapeMesh, eval.At()).ok);
    }
    const RigExecAddedPose bent = AddHere(stage, kElbowRz, mover);
    CHECK(bent.newInterpolator && bent.rotationRadius > 0.0f);
    CHECK(bent.pose.GetName() == "Elbow_rz_70");
    CHECK(bent.shape.GetName() == bent.pose.GetName());
    CHECK(RigExecFindPoseInterpolator(stage, kShapeRig, kShapeElbow) ==
          bent.interpolator);
    const SdfPath weight = Weight(bent.shape, false);
    {
        Eval eval(stage);
        CHECK(Near(eval.Of(weight), 1.0));
    }
    PoseShapeStage(stage, 0.0, 0.0);
    {
        Eval eval(stage);
        CHECK(Near(eval.Of(weight), 0.0));
    }

    // A second pose of the same joint joins the reader; both are exact at
    // their own angle and off at the other's.
    PoseShapeStage(stage, 120.0, 0.0);
    const RigExecAddedPose tight = AddHere(stage, kElbowRz, mover, "Tight");
    CHECK(!tight.newInterpolator && tight.interpolator == bent.interpolator);
    CHECK(tight.pose.GetName() == "Tight");
    Eval eval(stage);
    const SdfPath tightWeight = Weight(tight.shape, false);
    CHECK(Near(eval.Of(tightWeight), 1.0) && Near(eval.Of(weight), 0.0));
    RigExecSculptPose at70;
    at70.overrides = {{kElbowRz, VtValue(70.0)}};
    CHECK(Near(eval.Of(tightWeight, at70), 0.0) &&
          Near(eval.Of(weight, at70), 1.0));

    // Refusals leave nothing behind.
    CHECK(Refuses(stage, "already stands at this pose",
                  [&] { AddHere(stage, kElbowRz, mover); }));
    RigExecNewPose pose;
    pose.driver = kWrist;
    CHECK(Refuses(stage, "stands at its rest",
                  [&] { RigExecAddPose(stage, kShapeRig, pose); }));
    pose.driver = kShapeMesh;
    CHECK(Refuses(stage, "is not a joint or control",
                  [&] { RigExecAddPose(stage, kShapeRig, pose); }));
    pose.driver = kWrist;
    pose.interpolator = bent.interpolator;
    pose.rotation = GfQuatf(0.0f, 1.0f, 0.0f, 0.0f);
    CHECK(Refuses(stage, "does not measure",
                  [&] { RigExecAddPose(stage, kShapeRig, pose); }));
    pose.interpolator = SdfPath();
    // The pose is authored by the time the bad mover is found.
    CHECK(Refuses(stage, "is not a RigExecBlendShapeMover",
                  [&] { RigExecAddPose(stage, kShapeRig, pose, kShapeMesh); }));
    // A proposal names the same prims and authors nothing.
    const std::string before = Text(stage);
    const RigExecAddedPose proposed =
        RigExecProposePose(stage, kShapeRig, pose);
    CHECK(Text(stage) == before);
    const RigExecAddedPose made = RigExecAddPose(stage, kShapeRig, pose);
    CHECK(proposed.pose == made.pose && made.shape.IsEmpty() &&
          proposed.interpolator == made.interpolator &&
          proposed.rotationRadius == made.rotationRadius);
}

void
TestFalloffWidths()
{
    // An interpolator that reads widths from the falloff gets one that way.
    SdfPath mover;
    const UsdStageRefPtr stage = Stage(&mover);
    PoseShapeStage(stage, 70.0, 0.0);
    const RigExecAddedPose first = AddHere(stage, kElbowRz, mover);
    const UsdPrim prim = stage->GetPrimAtPath(first.interpolator);
    prim.GetAttribute(TfToken("rigExec:constantTerm")).Set(true);
    prim.GetAttribute(TfToken("rigExec:normalize")).Set(false);
    PoseShapeStage(stage, 110.0, 0.0);
    const RigExecAddedPose second = AddHere(stage, kElbowRz, mover);
    // Of 54 degrees, as wide as the one 40 degrees away bears.
    CHECK(second.rotationRadius >= 20.0 * M_PI / 180.0 - 1e-5 &&
          second.rotationRadius < 0.3 * M_PI);
    Eval eval(stage);
    CHECK(Near(eval.Of(Weight(second.shape, false)), 1.0));
    // One that is off fires nothing.
    prim.GetAttribute(TfToken("inputs:enabled")).Set(false);
    PoseShapeStage(stage, 30.0, 0.0);
    CHECK(Refuses(stage, "is disabled",
                  [&] { AddHere(stage, kElbowRz, mover); }));
}

void
TestGoToPose()
{
    SdfPath mover;
    const UsdStageRefPtr stage = Stage(&mover);
    PoseShapeStage(stage, 70.0, 0.0);
    const RigExecAddedPose bent = AddHere(stage, kElbowRz, mover);
    PoseShapeStage(stage, 0.0, 0.0);

    const RigExecPoseGoal half = RigExecReadPoseGoal(stage, bent.pose, 0.5f);
    CHECK(half.refused.empty() && half.values.size() == 1 &&
          half.values[0].property == kElbowRz &&
          Near(half.values[0].value, 35.0));
    // The weight along the move, for a scrubber: from 0 to 1, never falling.
    std::vector<RigExecSculptPose> steps;
    for (int i = 0; i <= 16; ++i) {
        steps.push_back(
            Preview(RigExecReadPoseGoal(stage, bent.pose, float(i) / 16.0f)));
    }
    Eval eval(stage);
    const std::vector<float> along = RigExecEvaluateAlong(
        eval.evaluator, stage, steps, Weight(bent.pose, true));
    CHECK(along.size() == 17 && Near(along[0], 0.0) && Near(along[16], 1.0));
    for (size_t i = 1; i < along.size(); ++i) {
        CHECK(along[i] >= along[i - 1] - 1e-6f);
    }
    CHECK(eval.evaluator.GetInteractiveOverrides().empty());

    double value = 0.0;
    const UsdAttribute rz = stage->GetAttributeAtPath(kElbowRz);
    CHECK(RigExecGoToPose(stage, bent.pose).size() == 1);
    CHECK(rz.Get(&value) && value == 70.0);
    RigExecGoToPose(stage, bent.pose, 0.0f);
    CHECK(rz.Get(&value) && value == 0.0);

    // An animated control takes a key at a time, and refuses without one. A
    // preview needs neither.
    rz.Set(5.0, UsdTimeCode(1.0));
    rz.Set(9.0, UsdTimeCode(2.0));
    CHECK(Refuses(stage, "is animated, so setting it needs a time",
                  [&] { RigExecGoToPose(stage, bent.pose); }));
    CHECK(RigExecReadPoseGoal(stage, bent.pose).refused.empty());
    RigExecGoToPose(stage, bent.pose, 1.0f, UsdTimeCode(2.0));
    CHECK(rz.Get(&value, UsdTimeCode(2.0)) && value == 70.0);
    CHECK(rz.Get(&value, UsdTimeCode(1.0)) && value == 5.0);
    rz.Clear();

    // A driven control says what drives it.
    rz.SetConnections({kWristRx});
    const RigExecPoseGoal driven = RigExecReadPoseGoal(stage, bent.pose);
    CHECK(driven.values.empty() && driven.refused.size() == 1 &&
          driven.refused[0].first == kElbowRz &&
          driven.refused[0].second == "is driven by " + kWristRx.GetString());
    CHECK(Refuses(stage, "is driven by",
                  [&] { RigExecGoToPose(stage, bent.pose); }));
    rz.ClearConnections();
    // A layer above the edit target's would hide the value.
    {
        const UsdEditContext session(stage, stage->GetSessionLayer());
        rz.Set(12.0);
    }
    CHECK(Refuses(stage, "a stronger layer",
                  [&] { RigExecGoToPose(stage, bent.pose); }));
    CHECK(Refuses(stage, "does not say which controls", [&] {
        RigExecGoToPose(stage,
                        bent.interpolator.AppendChild(TfToken("Neutral")));
    }));
}

// A pose beside another keeps to its own ground, and says what it costs.
void
TestNeighbors()
{
    SdfPath mover;
    const UsdStageRefPtr stage = Stage(&mover);
    PoseShapeStage(stage, 90.0, 0.0);
    const RigExecAddedPose first = AddHere(stage, kElbowRz, mover, "Bend");
    CHECK(first.largestChange == 0.0f && first.mostChanged.IsEmpty());
    std::vector<RigExecSculptPose> bends;
    for (int angle = 0; angle <= 90; angle += 3) {
        bends.push_back({});
        bends.back().overrides = {{kElbowRz, VtValue(double(angle))}};
    }
    const auto curve = [&](const SdfPath &pose) {
        Eval eval(stage);
        return RigExecEvaluateAlong(eval.evaluator, stage, bends,
                                    Weight(pose, true));
    };
    const std::vector<float> before = curve(first.pose);
    CHECK(Refuses(stage, "Bend: already stands at this pose", [&] {
        PoseShapeStage(stage, 89.5, 0.0);
        try {
            AddHere(stage, kElbowRz, mover);
        } catch (...) {
            PoseShapeStage(stage, 90.0, 0.0);
            throw;
        }
    }));
    PoseShapeStage(stage, 85.0, 0.0);
    const RigExecAddedPose second = AddHere(stage, kElbowRz, mover, "Near");
    CHECK(second.rotationRadius <= 0.5 * 5.0 * M_PI / 180.0 + 1e-5);
    const std::vector<float> after = curve(first.pose);
    float change = 0.0f;
    // Up to 80 degrees: nearer than the old pose stands is the new one's.
    for (size_t i = 0; i * 3 <= 80; ++i) {
        change = std::max(change, std::abs(after[i] - before[i]));
    }
    std::printf("beside a pose: %.3f of it changes, %.3f reported\n", change,
                second.largestChange);
    CHECK(second.mostChanged == first.pose);
    CHECK(change > 0.0f && change < 0.1f &&
          std::abs(second.largestChange - change) < 0.05f);
    CHECK(Near(curve(second.pose)[20], 0.0, 0.05));
}

// Where the widths come from the falloff, a pose keeps that one beside poses
// that bear it, and is narrower beside one that does not.
void
TestFalloffNeighbors()
{
    SdfPath mover;
    const UsdStageRefPtr stage = Stage(&mover);
    std::vector<SdfPath> poses;
    SdfPath interpolator;
    for (const double angle : {40.0, 80.0, 120.0}) {
        PoseShapeStage(stage, angle, 0.0);
        const RigExecAddedPose made = AddHere(stage, kElbowRz, mover);
        poses.push_back(made.pose);
        interpolator = made.interpolator;
    }
    const UsdPrim prim = stage->GetPrimAtPath(interpolator);
    prim.GetAttribute(TfToken("rigExec:constantTerm")).Set(true);
    prim.GetAttribute(TfToken("rigExec:normalize")).Set(false);
    poses.push_back(interpolator.AppendChild(TfToken("Neutral")));
    const TfToken radius("rigExec:rotationRadius");
    const float full = float(0.3 * M_PI);
    for (const SdfPath &pose : poses) {
        stage->GetAttributeAtPath(pose.AppendProperty(radius)).Set(full);
    }
    std::vector<RigExecSculptPose> bends;
    for (int angle = 0; angle <= 120; angle += 4) {
        bends.push_back({});
        bends.back().overrides = {{kElbowRz, VtValue(double(angle))}};
    }
    // The most the weights of the poses change, but nearer to \p at than
    // \p gap, which is the new pose's to take.
    const auto weights = [&] {
        Eval eval(stage);
        std::vector<std::vector<float>> all;
        for (const SdfPath &pose : poses) {
            all.push_back(RigExecEvaluateAlong(eval.evaluator, stage, bends,
                                               Weight(pose, true)));
        }
        return all;
    };
    const std::vector<std::vector<float>> before = weights();
    const auto change = [&](double at, double gap) {
        const std::vector<std::vector<float>> after = weights();
        float most = 0.0f;
        for (size_t k = 0; k < before.size(); ++k) {
            for (size_t i = 0; i < bends.size(); ++i) {
                if (std::abs(double(i) * 4.0 - at) >= gap) {
                    most = std::max(most, std::abs(after[k][i] - before[k][i]));
                }
            }
        }
        return most;
    };
    PoseShapeStage(stage, 86.0, 0.0);
    const RigExecAddedPose close = AddHere(stage, kElbowRz, mover, "Close");
    const float kept = change(86.0, 6.0);
    const UsdAttribute width =
        stage->GetAttributeAtPath(close.pose.AppendProperty(radius));
    width.Set(full);
    const float wide = change(86.0, 6.0);
    width.Set(float(3.0 * M_PI / 180.0));
    const float least = change(86.0, 6.0);
    std::printf("6 degrees beside a pose: %.1f degrees wide, changes %.3f, "
                "%.3f at half the way, %.3f at the falloff's\n",
                close.rotationRadius * 180.0 / M_PI, kept, least, wide);
    CHECK(close.rotationRadius >= 3.0 * M_PI / 180.0 - 1e-5 &&
          close.rotationRadius < full);
    CHECK(kept <= least + 0.06f && wide > kept + 0.1f);
    CHECK(std::abs(close.largestChange - kept) < 0.05f);
    // The others keep theirs.
    for (const SdfPath &pose : poses) {
        float held = 0.0f;
        CHECK(
            stage->GetAttributeAtPath(pose.AppendProperty(radius)).Get(&held) &&
            held == full);
    }
    // A kernel that grows has the whole range for its width, beside any pose.
    prim.GetAttribute(TfToken("rigExec:kernel")).Set(TfToken("distance"));
    PoseShapeStage(stage, 74.0, 0.0);
    CHECK(Near(AddHere(stage, kElbowRz, mover).rotationRadius, M_PI, 1e-5));
}

void
TestFalloffRoom()
{
    SdfPath mover;
    const UsdStageRefPtr stage = Stage(&mover);
    const auto pose = [&](const GfVec3f &axis, double angle, float along) {
        RigExecNewPose wanted;
        wanted.driver = kWrist;
        const double half = angle * M_PI / 360.0;
        wanted.rotation =
            GfQuatf(float(std::cos(half)), axis * float(std::sin(half)));
        wanted.translation = GfVec3f(along, 0.0f, 0.0f);
        return wanted;
    };
    const auto set = [&](const SdfPath &prim, const char *name,
                         const auto &value) {
        CHECK(stage->GetAttributeAtPath(prim.AppendProperty(TfToken(name)))
                  .Set(value));
    };
    // Poses a quarter turn apart have room for the falloff's width.
    const GfVec3f y(0, 1, 0), z(0, 0, 1);
    const RigExecAddedPose first =
        RigExecAddPose(stage, kShapeRig, pose(z, 90.0, 0.0f));
    const SdfPath neutral = first.interpolator.AppendChild(TfToken("Neutral"));
    const float full = float(0.3 * M_PI);
    set(first.interpolator, "rigExec:constantTerm", true);
    set(first.interpolator, "rigExec:normalize", false);
    for (const SdfPath &prim : {neutral, first.pose}) {
        set(prim, "rigExec:rotationRadius", full);
    }
    const RigExecAddedPose apart =
        RigExecProposePose(stage, kShapeRig, pose(y, 90.0, 0.0f));
    std::printf("a quarter turn away: %.1f degrees wide, changes %.3f\n",
                apart.rotationRadius * 180.0 / M_PI, apart.largestChange);
    CHECK(Near(apart.rotationRadius, full));

    // Centimeters are narrowed as degrees are.
    set(first.interpolator, "rigExec:enableRotation", false);
    set(first.interpolator, "rigExec:enableTranslation", true);
    set(first.pose, "rigExec:translation", GfVec3f(10.0f, 0.0f, 0.0f));
    for (const SdfPath &prim : {neutral, first.pose}) {
        set(prim, "rigExec:translationRadius", 10.0f);
    }
    const RigExecAddedPose moved =
        RigExecProposePose(stage, kShapeRig, pose(z, 0.0, 11.0f));
    std::printf("a centimeter away: %.2f wide, changes %.3f\n",
                moved.translationRadius, moved.largestChange);
    CHECK(moved.translationRadius >= 0.5f - 1e-4f &&
          moved.translationRadius < 2.0f && moved.largestChange < 0.2f);
}

void
TestNames()
{
    SdfPath mover;
    const UsdStageRefPtr stage = Stage(&mover);
    RigExecCreateShape(stage, mover, "Smile");
    PoseShapeStage(stage, 70.0, 0.0);
    RigExecNewPose pose;
    pose.driver = kShapeElbow;
    pose.rotation = GfQuatf(std::cos(0.5f), 0.0f, 0.0f, std::sin(0.5f));
    pose.controls = {{kElbowRz, 70.0}};
    pose.name = "Smile";
    const RigExecAddedPose proposed =
        RigExecProposePose(stage, kShapeRig, pose, mover);
    const RigExecAddedPose made = RigExecAddPose(stage, kShapeRig, pose, mover);
    CHECK(made.pose.GetName() == "Smile_1" &&
          made.shape == mover.AppendChild(TfToken("Smile_1")) &&
          proposed.pose == made.pose);

    pose.rotation = GfQuatf(std::cos(0.8f), 0.0f, 0.0f, std::sin(0.8f));
    pose.controls.push_back(pose.controls[0]);
    CHECK(Refuses(stage, "is given twice",
                  [&] { RigExecAddPose(stage, kShapeRig, pose, mover); }));
    pose.controls.pop_back();
    const SdfPath other("/Char/Other");
    RigExecRigBuilder::Create(stage, other);
    const SdfPath points("/Char/Geom/Second.points");
    stage->DefinePrim(points.GetPrimPath(), TfToken("Mesh"))
        .GetAttribute(TfToken("points"))
        .Set(VtVec3fArray{GfVec3f(0.0f)});
    const SdfPath theirs = RigExecEnsureBlendShapeMover(stage, other, points);
    CHECK(Refuses(stage, "is in another rig",
                  [&] { RigExecAddPose(stage, kShapeRig, pose, theirs); }));
}

// Keys in a layer under the edit target's stay.
void
TestGoToPoseOverKeys()
{
    SdfPath mover;
    const UsdStageRefPtr base = Stage(&mover);
    PoseShapeStage(base, 70.0, 0.0);
    const RigExecAddedPose bent = AddHere(base, kElbowRz, mover);
    const UsdAttribute keyed = base->GetAttributeAtPath(kElbowRz);
    keyed.Set(5.0, UsdTimeCode(1.0));

    const UsdStageRefPtr stage = UsdStage::CreateInMemory();
    stage->GetRootLayer()->SetSubLayerPaths(
        {base->GetRootLayer()->GetIdentifier()});
    const UsdAttribute rz = stage->GetAttributeAtPath(kElbowRz);
    // One key holds for all time: a default would show nowhere.
    CHECK(!rz.ValueMightBeTimeVarying());
    CHECK(Refuses(stage, "is animated, so setting it needs a time",
                  [&] { RigExecGoToPose(stage, bent.pose); }));
    keyed.Set(9.0, UsdTimeCode(2.0));
    keyed.Set(SdfValueBlock(), UsdTimeCode(4.0));
    RigExecGoToPose(stage, bent.pose, 1.0f, UsdTimeCode(3.0));
    std::vector<double> times;
    rz.GetTimeSamples(&times);
    CHECK((times == std::vector<double>{1.0, 2.0, 3.0, 4.0}));
    double value = 0.0;
    CHECK(rz.Get(&value, UsdTimeCode(1.0)) && value == 5.0);
    CHECK(rz.Get(&value, UsdTimeCode(2.0)) && value == 9.0);
    CHECK(rz.Get(&value, UsdTimeCode(3.0)) && value == 70.0);
    CHECK(!rz.Get(&value, UsdTimeCode(4.0)) || value == 0.0);
    // The next key joins them.
    RigExecGoToPose(stage, bent.pose, 0.0f, UsdTimeCode(2.0));
    CHECK(rz.Get(&value, UsdTimeCode(2.0)) && value == 0.0);
    CHECK(rz.Get(&value, UsdTimeCode(3.0)) && value == 70.0);
}

void
TestRests()
{
    SdfPath mover;
    const UsdStageRefPtr stage = Stage(&mover);
    PoseShapeStage(stage, 70.0, 0.0);
    const RigExecAddedPose bent = AddHere(stage, kElbowRz, mover);
    const std::vector<RigExecControlValue> rest = {{kElbowRz, 20.0}};
    CHECK(
        Near(RigExecReadPoseGoal(stage, bent.pose, 0.0f).values[0].value, 0.0));
    CHECK(
        Near(RigExecReadPoseGoal(stage, bent.pose, 0.5f, rest).values[0].value,
             45.0));
    CHECK(Near(
        RigExecGoToPose(stage, bent.pose, 0.0f, UsdTimeCode::Default(), rest)[0]
            .value,
        20.0));
    // Standing at the rest it is given, nothing turns.
    Eval eval(stage);
    RigExecSculptPose rested;
    rested.overrides = {{kElbowRz, VtValue(20.0)}};
    CHECK(RigExecFindTurnedJoint(eval.evaluator, stage, {kElbowRz}, {}) ==
          kShapeElbow);
    CHECK(RigExecFindTurnedJoint(eval.evaluator, stage, {kElbowRz}, {}, rested)
              .IsEmpty());
}

// The rig was changed under a pose that recorded its controls.
void
TestReach()
{
    SdfPath mover;
    const UsdStageRefPtr stage = Stage(&mover);
    const SdfPath ry = kShapeElbow.AppendProperty(TfToken("avars:ry"));
    PoseShapeStage(stage, 70.0, 0.0);
    stage->GetAttributeAtPath(ry).Set(20.0);
    const RigExecAddedPose bent = AddHere(stage, kElbowRz, mover);
    const std::vector<std::pair<SdfPath, double>> recorded = {{kElbowRz, 70.0},
                                                              {ry, 20.0}};
    Eval eval(stage);
    RigExecPoseReach reach =
        RigExecReachPose(eval.evaluator, stage, bent.pose, recorded);
    CHECK(Near(reach.weight, 1.0, 1e-4) && reach.evaluations == 1 &&
          reach.values == recorded);
    // As if the controls were re-zeroed.
    const std::vector<std::pair<SdfPath, double>> off = {{kElbowRz, 45.0},
                                                         {ry, -5.0}};
    eval.evaluator.Evaluate(UsdTimeCode::Default());
    const size_t whole = eval.evaluator.GetBakedGenerationCount();
    reach = RigExecReachPose(eval.evaluator, stage, bent.pose, off);
    // By the arm alone: the mesh is not deformed on the way.
    CHECK(eval.evaluator.GetBakedGenerationCount() == whole);
    std::printf("reach: %.4f to %.4f in %d evaluations\n", reach.givenWeight,
                reach.weight, reach.evaluations);
    CHECK(reach.givenWeight < 0.9f && Near(reach.weight, 1.0, 1e-3));
    CHECK(Near(reach.values[0].second, 70.0, 0.1) &&
          Near(reach.values[1].second, 20.0, 0.1));
    CHECK(eval.evaluator.GetInteractiveOverrides().empty());
    // Mirrored since, it is found with the signs turned. A channel of another
    // kind that the pose records is not touched.
    const SdfPath tx = kShapeElbow.AppendProperty(TfToken("avars:tx"));
    reach = RigExecReachPose(eval.evaluator, stage, bent.pose,
                             {{kElbowRz, -70.0}, {ry, -20.0}, {tx, 0.5}});
    CHECK(Near(reach.weight, 1.0, 1e-3) &&
          Near(reach.values[0].second, 70.0, 0.1) &&
          reach.values[2].second == 0.5);
    // Within the control's limits it gets near, or the values stay as given.
    const UsdAttribute rz = stage->GetAttributeAtPath(kElbowRz);
    const TfToken maximum("limits:hard:maximum");
    rz.SetCustomDataByKey(maximum, VtValue(69.0));
    reach = RigExecReachPose(eval.evaluator, stage, bent.pose, off);
    CHECK(reach.values[0].second <= 69.0 && reach.weight > 0.9f &&
          reach.weight < 0.9999f);
    RigExecPoseReach stuck;
    rz.SetCustomDataByKey(maximum, VtValue(46.0));
    stuck = RigExecReachPose(eval.evaluator, stage, bent.pose, off);
    CHECK(stuck.values == off && stuck.weight == stuck.givenWeight &&
          stuck.weight < 0.9f);
    RigExecSetControls(stage, {{kElbowRz, 50.5}, {ry, 7.0}});
    double value = 0.0;
    CHECK(stage->GetAttributeAtPath(kElbowRz).Get(&value) && value == 50.5);
}

/// How far apart the frames and points of two poses are at most.
double
Apart(const RigExecRigPose &a, const RigExecRigPose &b)
{
    double most = a.valid && b.valid ? 0.0 : 1e9;
    const RigExecPoseFrameReader from(a), to(b);
    for (const RigExecFrameDomain domain : {RigExecFrameDomain::JointFrameFinal,
                                            RigExecFrameDomain::ControlFrame}) {
        for (size_t i = 0; i < from.GetCount(domain); ++i) {
            const RigExecPointFrame p = from.GetPointFrame(domain, i);
            const RigExecPointFrame q = to.GetPointFrame(domain, i);
            for (size_t k = 0; k < p.points.size(); ++k) {
                most = std::max(most, (p.points[k] - q.points[k]).GetLength());
            }
        }
    }
    for (const auto &[path, value] : a.movedProperties) {
        const auto other = b.movedProperties.find(path);
        if (other == b.movedProperties.end()) {
            return 1e9;
        }
        if (value.IsHolding<VtVec3fArray>()) {
            const auto &p = value.UncheckedGet<VtVec3fArray>();
            const auto &q = other->second.Get<VtVec3fArray>();
            if (p.size() != q.size()) {
                return 1e9;
            }
            for (size_t i = 0; i < p.size(); ++i) {
                most = std::max(most, double((p[i] - q[i]).GetLength()));
            }
        } else if (value.IsHolding<float>()) {
            most = std::max(most, std::abs(double(value.UncheckedGet<float>()) -
                                           other->second.Get<float>()));
        }
    }
    return most;
}

double
Travel(const std::vector<std::pair<SdfPath, double>> &values)
{
    double most = 0.0;
    for (const auto &[path, value] : values) {
        if (TfStringStartsWith(path.GetName(), "avars:r")) {
            most = std::max(most, std::abs(value));
        }
    }
    return most;
}

RigExecSculptPose
Standing(const std::vector<std::pair<SdfPath, double>> &values)
{
    RigExecSculptPose pose;
    for (const auto &[path, value] : values) {
        pose.overrides.emplace_back(path, VtValue(value));
    }
    return pose;
}

// A turn recorded the long way around comes back the short way, and the rig
// stands the same.
void
TestShortWay()
{
    const auto avar = [](const char *name) {
        return kShapeElbow.AppendProperty(TfToken(name));
    };
    const SdfPath rx = avar("avars:rx"), ry = avar("avars:ry"),
                  rz = avar("avars:rz"), tx = avar("avars:tx");
    using Values = std::vector<std::pair<SdfPath, double>>;
    const auto alike = [](const Values &a, const Values &b) {
        bool same = a.size() == b.size();
        for (size_t i = 0; same && i < a.size(); ++i) {
            same = a[i].first == b[i].first &&
                   Near(a[i].second, b[i].second, 1e-9);
        }
        return same;
    };
    const Values shortest = {{rx, 10.0}, {ry, 20.0}, {rz, 70.0}, {tx, 400.0}};
    for (const char *order : {"XYZ", "XZY", "YXZ", "YZX", "ZXY", "ZYX"}) {
        SdfPath mover;
        const UsdStageRefPtr stage = Stage(&mover);
        stage->GetAttributeAtPath(avar("avars:rotationOrder"))
            .Set(TfToken(order));
        for (const auto &[path, value] : shortest) {
            stage->GetAttributeAtPath(path).Set(value);
        }
        const RigExecAddedPose pose = AddHere(stage, rz, mover);
        Eval eval(stage);
        // Full turns, and the other way to say all three.
        Values full = shortest, other = shortest;
        full[0].second -= 360.0;
        full[2].second += 720.0;
        for (int axis = 0; axis < 3; ++axis) {
            double &value = other[size_t(axis)].second;
            value = axis == order[1] - 'X' ? 180.0 - value : value - 180.0;
        }
        for (const Values &recorded : {full, other}) {
            const RigExecPoseReach reach =
                RigExecReachPose(eval.evaluator, stage, pose.pose, recorded);
            CHECK(alike(reach.values, shortest) &&
                  Near(reach.weight, 1.0, 1e-4) &&
                  Near(reach.givenWeight, 1.0, 1e-4) && reach.evaluations == 2);
            CHECK(Apart(eval.At(Standing(recorded)),
                        eval.At(Standing(reach.values))) < 1e-4);
        }
        // With one of the three missing only full turns say the same.
        const Values two = {other[0], other[2]};
        CHECK(RigExecReachPose(eval.evaluator, stage, pose.pose, two, {}, 0)
                  .values == two);
    }

    // Within its limits, though that is not the shortest there is.
    SdfPath mover;
    const UsdStageRefPtr stage = Stage(&mover);
    for (const auto &[path, value] : shortest) {
        stage->GetAttributeAtPath(path).Set(value);
    }
    const RigExecAddedPose pose = AddHere(stage, rz, mover);
    const UsdAttribute limited = stage->GetAttributeAtPath(rz);
    const TfToken maximum("limits:hard:maximum");
    const Values turned = {{rx, 190.0}, {ry, 160.0}, {rz, 250.0}, {tx, 400.0}};
    {
        limited.SetCustomDataByKey(maximum, VtValue(60.0));
        Eval eval(stage);
        const RigExecPoseReach reach =
            RigExecReachPose(eval.evaluator, stage, pose.pose, turned);
        CHECK(alike(reach.values,
                    {{rx, -170.0}, {ry, 160.0}, {rz, -110.0}, {tx, 400.0}}) &&
              Near(reach.weight, 1.0, 1e-4));
        limited.ClearCustomDataByKey(maximum);
    }
    // Half a turn is left on the side it was recorded on.
    {
        Eval eval(stage);
        for (const double half : {180.0, -180.0}) {
            const Values given = {{rx, half}};
            CHECK(
                RigExecReachPose(eval.evaluator, stage, pose.pose, given, {}, 0)
                    .values == given);
        }
    }
    // Another reads the number: it does not say the same to that one.
    stage
        ->GetAttributeAtPath(kShapeElbow.AppendChild(TfToken("Wrist"))
                                 .AppendProperty(TfToken("avars:tx")))
        .SetConnections({rz});
    Eval eval(stage);
    const RigExecPoseReach kept =
        RigExecReachPose(eval.evaluator, stage, pose.pose, turned);
    CHECK(kept.values[2].second == 250.0 &&
          Near(kept.values[0].second, -170.0, 1e-9) &&
          Near(kept.weight, 1.0, 1e-4));
    CHECK(Apart(eval.At(Standing(turned)), eval.At(Standing(kept.values))) <
          1e-4);
}

// Every pose of a character: no way there is much longer than the recorded
// one, and values that only say the same say it to the whole rig.
void
TestCharacterTravel()
{
    const UsdStageRefPtr stage = UsdStage::Open(
        std::string(RIGEXEC_EXAMPLES_DIR) + "/biped/Biped_stack.usda");
    CHECK(stage);
    if (!stage) {
        return;
    }
    SdfPath rig;
    std::vector<SdfPath> poses;
    for (const UsdPrim &prim : stage->Traverse()) {
        if (prim.GetTypeName() == "RigExecRoot" && rig.IsEmpty()) {
            rig = prim.GetPath();
        } else if (prim.GetTypeName() == "RigExecPose") {
            poses.push_back(prim.GetPath());
        }
    }
    RigExecRigEvaluator evaluator(stage, rig);
    CHECK(evaluator.Compile() && evaluator.Evaluate(UsdTimeCode(1.0)).valid);
    int reached = 0, shorter = 0, compared = 0;
    for (const SdfPath &pose : poses) {
        RigExecPoseGoal goal;
        try {
            goal = RigExecReadPoseGoal(stage, pose);
        } catch (const std::invalid_argument &) {
            continue;
        }
        std::vector<std::pair<SdfPath, double>> recorded;
        for (const RigExecControlValue &one : goal.values) {
            recorded.emplace_back(one.property, one.value);
        }
        RigExecSculptPose at;
        at.time = UsdTimeCode(1.0);
        const RigExecPoseReach reach =
            RigExecReachPose(evaluator, stage, pose, recorded, at);
        const double before = Travel(recorded), after = Travel(reach.values);
        reached += reach.weight >= 0.95f;
        shorter += after < before - 1.0;
        if (after > std::max(before + 25.0, 90.0) || after > 180.0) {
            std::printf("%s: %.1f, recorded %.1f\n", pose.GetText(), after,
                        before);
            CHECK(false);
        }
        // Without a search a shorter turn of the same weight is the recorded
        // one in other numbers.
        const RigExecPoseReach same =
            RigExecReachPose(evaluator, stage, pose, recorded, at, 0);
        if (Travel(same.values) > before - 1.0 ||
            !Near(same.weight, same.givenWeight, 1e-5)) {
            continue;
        }
        const auto stand = [&](const auto &values) {
            std::vector<RigExecValueOverride> overrides;
            for (const auto &[path, value] : values) {
                RigExecValueOverride one;
                one.prim = path.GetPrimPath();
                one.attribute = path.GetNameToken();
                one.value = VtValue(value);
                overrides.push_back(one);
            }
            evaluator.SetInteractiveOverrides(overrides);
            const RigExecRigPose result = evaluator.Evaluate(at.time);
            evaluator.ClearInteractiveOverrides();
            return result;
        };
        const double apart = Apart(stand(recorded), stand(same.values));
        std::printf("%s: %.1f to %.1f, %g apart\n", pose.GetText(), before,
                    Travel(same.values), apart);
        CHECK(apart < 1e-3);
        ++compared;
    }
    std::printf("%d reached, %d a shorter way, %d in other numbers\n", reached,
                shorter, compared);
    CHECK(reached >= 110 && shorter >= 4 && compared >= 2);
}

void
TestFiring()
{
    SdfPath mover;
    const UsdStageRefPtr stage = Stage(&mover);
    PoseShapeStage(stage, 70.0, 0.0);
    const RigExecAddedPose bend = AddHere(stage, kElbowRz, mover, "Bend");
    PoseShapeStage(stage, 0.0, 50.0);
    const RigExecAddedPose twist = AddHere(stage, kWristRx, mover, "Twist");
    CHECK(twist.newInterpolator && twist.interpolator != bend.interpolator);
    const TfToken full("Full");
    RigExecAddShapeDeltas(stage, bend.shape.AppendChild(full),
                          {{40, 41}, {GfVec3f(0, 0.4f, 0), GfVec3f(0.2f)}});
    RigExecAddShapeDeltas(stage, twist.shape.AppendChild(full),
                          {{41, 60}, {GfVec3f(0, 0, 0.1f), GfVec3f(0.1f)}});
    // Two interpolators: the combination reads both weights as the rig leaves
    // them, not as authored.
    const SdfPath both = RigExecCreateShape(stage, mover, "Both");
    RigExecAddShapeDeltas(stage, both.AppendChild(full),
                          {{42}, {GfVec3f(0, 0.3f, 0)}});
    RigExecCombineShapes(stage, both, {bend.shape, twist.shape},
                         RigExecShapeCombine::Product);
    const SdfPath held = RigExecCreateShape(stage, mover, "Held");
    RigExecAddShapeDeltas(stage, held.AppendChild(full),
                          {{100}, {GfVec3f(0, 0.8f, 0)}});
    const SdfPath middle = RigExecAddInBetween(stage, held, 0.5f);
    stage->GetAttributeAtPath(Weight(held, false)).Set(0.75f);

    PoseShapeStage(stage, 55.0, 50.0);
    Eval eval(stage);
    const RigExecRigPose result = eval.At();
    const std::vector<RigExecFiringShape> firing =
        RigExecListFiringShapes(stage, kShapeRig, kShapeMesh, result);
    CHECK(firing.size() == 4);
    for (size_t i = 1; i < firing.size(); ++i) {
        CHECK(firing[i - 1].weight >= firing[i].weight);
    }
    const auto find = [&](const std::vector<RigExecFiringShape> &list,
                          const SdfPath &shape) {
        for (const RigExecFiringShape &entry : list) {
            if (entry.shape == shape) {
                return entry;
            }
        }
        return RigExecFiringShape();
    };
    const RigExecFiringShape a = find(firing, bend.shape);
    const RigExecFiringShape b = find(firing, twist.shape);
    const RigExecFiringShape c = find(firing, both);
    const RigExecFiringShape d = find(firing, held);
    CHECK(a.pose == bend.pose && b.pose == twist.pose && c.pose.IsEmpty());
    CHECK(a.weight > 0.05f && a.weight < 0.999f && Near(b.weight, 1.0));
    CHECK(Near(c.weight, a.weight * b.weight));
    CHECK((c.combinedShapes == SdfPathVector{bend.shape, twist.shape}) ||
          (c.combinedShapes == SdfPathVector{twist.shape, bend.shape}));
    CHECK(Near(a.offset, 0.4 * a.weight));
    CHECK(d.samples.size() == 2 && d.samples[0].sample == middle &&
          Near(d.samples[0].share, 0.5) && Near(d.samples[1].share, 0.5) &&
          Near(d.offset, 0.6));

    // At one point, only what moves it.
    const std::vector<RigExecFiringShape> at41 =
        RigExecListFiringShapes(stage, kShapeRig, kShapeMesh, result, {}, {41});
    CHECK(at41.size() == 2);
    CHECK(Near(find(at41, twist.shape).offset, 0.1));

    // With the rig read beforehand, the same.
    const RigExecShapeWiring wiring =
        RigExecReadShapeWiring(stage, kShapeRig, kShapeMesh);
    const std::vector<RigExecFiringShape> kept =
        RigExecListFiringShapes(stage, wiring, result);
    CHECK(kept.size() == firing.size());
    for (size_t i = 0; i < std::min(kept.size(), firing.size()); ++i) {
        CHECK(kept[i].shape == firing[i].shape &&
              kept[i].weight == firing[i].weight &&
              kept[i].pose == firing[i].pose &&
              kept[i].combinedShapes == firing[i].combinedShapes &&
              kept[i].offset == firing[i].offset);
    }

    // Muting one leaves the poses on, so its neighbors keep their weights.
    RigExecSculptPose muted;
    muted.overrides = RigExecMuteShapes({held});
    const RigExecRigPose without = eval.At(muted);
    const std::vector<RigExecFiringShape> rest =
        RigExecListFiringShapes(stage, kShapeRig, kShapeMesh, without, muted);
    CHECK(rest.size() == 3 && find(rest, held).shape.IsEmpty());
    CHECK(find(rest, bend.shape).weight == a.weight &&
          find(rest, both).weight == c.weight);
    // Turned off instead of muted, a shape still feeds its combination: the
    // preview is the mesh the edit makes.
    const auto mesh = [&](const RigExecSculptPose &pose) {
        return eval.At(pose)
            .movedProperties.at(kShapeMeshPoints)
            .Get<VtVec3fArray>();
    };
    const VtVec3fArray shown = mesh({});
    for (const SdfPathVector &some :
         {SdfPathVector{twist.shape}, SdfPathVector{twist.shape, both},
          SdfPathVector{bend.shape, twist.shape, held}}) {
        RigExecSculptPose preview;
        preview.overrides =
            RigExecPreviewShapesOff(stage, kShapeRig, eval.At(), {}, some);
        const VtVec3fArray before = mesh(preview);
        RigExecSetShapesOn(stage, some, false);
        const VtVec3fArray edited = mesh({});
        CHECK(before == edited && edited != shown);
        CHECK(RigExecPreviewShapesOff(stage, kShapeRig, eval.At(), {}, some)
                  .empty());
        RigExecSetShapesOn(stage, some, true);
        CHECK(mesh({}) == shown);
    }
    // A driven one is muted over its connection. What it leaves is the mesh
    // the rig makes with its offsets gone.
    muted.overrides = RigExecMuteShapes({twist.shape});
    const VtVec3fArray off =
        eval.At(muted).movedProperties.at(kShapeMeshPoints).Get<VtVec3fArray>();
    CHECK(Near(eval.Of(Weight(bend.pose, true), muted),
               eval.Of(Weight(bend.pose, true)), 0.0));
    CHECK(Near(eval.Of(Weight(both, false), muted), 0.0));
    RigExecEraseShapeDeltas(stage, twist.shape.AppendChild(full), {41, 60});
    RigExecEraseShapeDeltas(stage, both.AppendChild(full), {42});
    const VtVec3fArray gone =
        eval.At().movedProperties.at(kShapeMeshPoints).Get<VtVec3fArray>();
    float apart = 0.0f;
    for (size_t i = 0; i < off.size(); ++i) {
        apart = std::max(apart, (off[i] - gone[i]).GetLength());
    }
    CHECK(off.size() == gone.size() && apart < 1e-6f);
}

void
TestFinding()
{
    SdfPath mover;
    const UsdStageRefPtr stage = Stage(&mover);
    RigExecJointControls found =
        RigExecFindJointControls(stage, kShapeRig, kShapeElbow);
    CHECK(found.source == "joint" && found.properties.size() == 3);
    PoseShapeStage(stage, 70.0, 0.0);
    AddHere(stage, kElbowRz, mover);
    found = RigExecFindJointControls(stage, kShapeRig, kShapeElbow);
    CHECK(found.source == "pose" &&
          found.properties == SdfPathVector{kElbowRz});

    // A joint a solver poses is turned by the control in its place.
    RigExecRigBuilder builder = RigExecRigBuilder::Create(stage, kShapeRig);
    const SdfPath arm = builder.AddControl("L_Arm").GetPath();
    const SdfPath right = builder.AddControl("R_Arm").GetPath();
    const UsdPrim chain =
        stage->DefinePrim(kShapeRig.AppendPath(SdfPath("Solvers/Chain")),
                          TfToken("RigExecFkChain"));
    chain.GetRelationship(TfToken("rigExec:joints")).SetTargets({kWrist});
    chain.GetRelationship(TfToken("rigExec:controls")).SetTargets({arm});
    found = RigExecFindJointControls(stage, kShapeRig, kWrist);
    CHECK(found.source == "solver" && found.properties.size() == 3 &&
          found.properties[0].GetPrimPath() == arm);

    CHECK(RigExecFindOtherSide(stage, arm) == right);
    CHECK(RigExecFindOtherSide(stage, right) == arm);
    CHECK(RigExecFindOtherSide(stage, kShapeElbow).IsEmpty());
    const SdfPath left = RigExecCreateShape(stage, mover, "armUpLeft");
    CHECK(RigExecFindOtherSide(stage, left).IsEmpty());
    CHECK(RigExecFindOtherSide(
              stage, RigExecCreateShape(stage, mover, "armUpRight")) == left);
    // A letter inside a word is no side.
    RigExecCreateShape(stage, mover, "Roll");
    CHECK(RigExecFindOtherSide(stage, left.ReplaceName(TfToken("Roll")))
              .IsEmpty());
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
    TestAddPose();
    TestFalloffWidths();
    TestGoToPose();
    TestNeighbors();
    TestFalloffNeighbors();
    TestFalloffRoom();
    TestNames();
    TestGoToPoseOverKeys();
    TestRests();
    TestReach();
    TestShortWay();
    TestCharacterTravel();
    TestFiring();
    TestFinding();
    std::printf("testRigExecPoseAuthoring: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
