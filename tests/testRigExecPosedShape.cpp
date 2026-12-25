// Sculpting on the posed mesh: the offsets RigExecPosedShape finds put the
// deformed points where the sculpt asked, measured by an evaluator of the
// edited stage and not by the object's own report.
#include "rigExec/api/posedShape.h"

#include "rigExec/api/rigEvaluator.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/usd/relationship.h"

#include <cstdio>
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

struct Rig {
    UsdStageRefPtr stage;
    SdfPath mover, shape, sample;
};

Rig
MakeRig(const ShapeStageOptions &options, float weight)
{
    Rig rig;
    rig.stage = ShapeStage(options);
    PoseShapeStage(rig.stage, 70.0, 50.0);
    rig.mover = RigExecEnsureBlendShapeMover(rig.stage, kShapeRig, kShapeMesh);
    rig.shape = RigExecCreateShape(rig.stage, rig.mover, "Sculpt");
    rig.sample = rig.shape.AppendChild(TfToken("Full"));
    rig.stage
        ->GetAttributeAtPath(rig.shape.AppendProperty(TfToken("inputs:weight")))
        .Set(weight);
    // A second shape at work, so the mesh is not the rest one.
    const SdfPath other = RigExecCreateShape(rig.stage, rig.mover, "Other");
    RigExecAddShapeDeltas(rig.stage, other.AppendChild(TfToken("Full")),
                          {{40, 41}, {GfVec3f(0, 0.4f, 0), GfVec3f(0.2f)}});
    rig.stage
        ->GetAttributeAtPath(other.AppendProperty(TfToken("inputs:weight")))
        .Set(0.8f);
    return rig;
}

VtVec3fArray
Posed(const UsdStageRefPtr &stage)
{
    RigExecRigEvaluator evaluator(stage, kShapeRig);
    CHECK(evaluator.Compile());
    const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode::Default());
    CHECK(pose.valid);
    const auto it = pose.movedProperties.find(kShapeMeshPoints);
    return it == pose.movedProperties.end() ? VtVec3fArray()
                                            : it->second.Get<VtVec3fArray>();
}

// A soft dab of moves on the posed mesh around point 160, across the elbow.
RigExecPointOffsets
Dab()
{
    RigExecPointOffsets dab;
    for (int r = 2; r < 7; ++r) {
        for (int c = 12; c < 21; ++c) {
            const float fall = (1.0f - std::abs(float(r) - 4.0f) / 3.0f) *
                               (1.0f - std::abs(float(c) - 16.0f) / 5.0f);
            dab.indices.push_back(r * 33 + c);
            dab.offsets.push_back(GfVec3f(0.05f, 0.2f, -0.1f) * fall);
        }
    }
    return dab;
}

// Sculpts the dab, commits it, and returns the farthest any edited point is
// from where it was put.
float
Sculpt(const char *name, const Rig &rig, float allowed)
{
    std::string reason;
    const auto edit =
        RigExecPosedShape::Open(rig.stage, kShapeRig, rig.sample, &reason);
    if (!edit) {
        ++failures;
        std::printf("FAIL %s: %s\n", name, reason.c_str());
        return 0.0f;
    }
    const VtVec3fArray before = Posed(rig.stage);
    const RigExecPosedMeasure measure = edit->Measure({});
    if (!measure.ok) {
        ++failures;
        std::printf("FAIL %s: %s\n", name, measure.reason.c_str());
        return 0.0f;
    }
    CHECK(measure.singular.empty());
    CHECK(std::equal(before.cbegin(), before.cend(),
                     edit->GetPosedPoints().begin()));
    std::string text;
    rig.stage->GetRootLayer()->ExportToString(&text);
    const RigExecPointOffsets dab = Dab();
    const RigExecPosedResidual result = edit->Refine(dab);
    CHECK(result.ok);
    std::string after;
    rig.stage->GetRootLayer()->ExportToString(&after);
    CHECK(text == after);

    RigExecAddShapeDeltas(rig.stage, rig.sample,
                          {result.offsets.indices, result.offsets.offsets});
    const VtVec3fArray posed = Posed(rig.stage);
    float farthest = 0.0f;
    for (size_t k = 0; k < dab.indices.size(); ++k) {
        const size_t i = size_t(dab.indices[k]);
        farthest = std::max(
            farthest, (posed.cdata()[i] - before.cdata()[i] - dab.offsets[k])
                          .GetLength());
    }
    std::printf(
        "%-16s effect %.3f  solve %.2e  refined %.2e rms %.2e  "
        "spill %.2e  committed %.2e  evaluations %d  bytes/point %.0f\n",
        name, measure.effect, result.firstMaxError, result.maxError,
        result.rmsError, result.spill, farthest, result.evaluations,
        double(measure.bytes) / double(before.size()));
    CHECK(farthest <= allowed);
    CHECK(std::abs(farthest - result.maxError) < 1e-5f);

    // The next stroke keeps the measurement.
    CHECK(edit->Update());
    CHECK(std::equal(posed.cbegin(), posed.cend(),
                     edit->GetPosedPoints().begin()));
    const RigExecPosedResidual again = edit->Refine(dab);
    CHECK(again.ok && again.maxError <= allowed * 1.5f);
    return farthest;
}

void
TestResiduals()
{
    ShapeStageOptions options;
    Sculpt("linear skin", MakeRig(options, 1.0f), 1e-5f);
    // Offsets come out larger where the shape is only partly on.
    Sculpt("weight 0.35", MakeRig(options, 0.35f), 1e-5f);
    Rig frames = MakeRig(options, 0.7f);
    frames.stage
        ->GetAttributeAtPath(
            frames.mover.AppendProperty(TfToken("rigExec:deltaSpace")))
        .Set(TfToken("surfaceFrame"));
    Sculpt("surfaceFrame", frames, 1e-4f);
    Rig between = MakeRig(options, 0.75f);
    RigExecAddInBetween(between.stage, between.shape, 0.5f);
    Sculpt("in-between", between, 1e-5f);
    options.dualQuaternion = true;
    Sculpt("dual quaternion", MakeRig(options, 1.0f), 1e-4f);
    options.dualQuaternion = false;
    options.mush = true;
    // The mush spreads offsets: Refine closes most of the gap and says what
    // is left.
    Sculpt("delta mush", MakeRig(options, 1.0f), 0.05f);
}

void
TestDense()
{
    Rig rig = MakeRig({}, 0.5f);
    VtVec3fArray points;
    rig.stage->GetAttributeAtPath(kShapeMeshPoints).Get(&points);
    const SdfPath target("/Char/Targets/T.points");
    rig.stage->DefinePrim(target.GetPrimPath(), TfToken("Points"))
        .GetAttribute(TfToken("points"))
        .Set(points);
    const UsdPrim sample = rig.stage->GetPrimAtPath(rig.sample);
    sample.GetRelationship(TfToken("rigExec:blendShape")).SetTargets({});
    sample.GetRelationship(TfToken("rigExec:targetPoints"))
        .SetTargets({target});
    Sculpt("dense target", rig, 1e-5f);
}

void
TestRefusals()
{
    std::string reason;
    const Rig rig = MakeRig({}, 0.0f);
    const SdfPath weight = rig.shape.AppendProperty(TfToken("inputs:weight"));
    auto edit =
        RigExecPosedShape::Open(rig.stage, kShapeRig, rig.sample, &reason);
    CHECK(edit);
    RigExecPosedMeasure measure = edit->Measure({});
    CHECK(!measure.ok);
    CHECK(measure.reason.find("raise the shape's weight") != std::string::npos);
    GfVec3f offset;
    CHECK(!edit->Solve(160, GfVec3f(1), &offset));
    CHECK(!edit->Refine(Dab()).ok);

    // Held on without authoring, as a tool does while sculpting.
    RigExecSculptPose held;
    held.overrides.push_back({weight, VtValue(1.0f)});
    measure = edit->Measure(held);
    CHECK(measure.ok && std::abs(measure.effect - 1.0f) < 0.01f);
    CHECK(edit->Refine(Dab()).maxError < 1e-5f);

    // Only some points measured.
    RigExecPosedMeasureOptions some;
    some.points = Dab().indices;
    measure = edit->Measure(held, some);
    CHECK(measure.ok && measure.pointCount == some.points.size());
    CHECK(edit->Solve(some.points[0], GfVec3f(1), &offset));
    CHECK(!edit->Solve(0, GfVec3f(1), &offset));
    CHECK(edit->Refine(Dab()).maxError < 1e-5f);

    // An envelope of 0 hides the shape at every weight.
    rig.stage
        ->GetAttributeAtPath(
            rig.mover.AppendProperty(TfToken("inputs:defaultWeight")))
        .Set(0.0f);
    measure = edit->Measure(held);
    CHECK(!measure.ok);
    CHECK(measure.reason.find("even at full weight") != std::string::npos);

    CHECK(!RigExecPosedShape::Open(rig.stage, kShapeRig, rig.mover, &reason));
    CHECK(reason.find("is not a RigExecBlendSample") != std::string::npos);
}

// A joint scaled flat along one axis: no offset moves its points that way.
void
TestSingular()
{
    const Rig rig = MakeRig({}, 1.0f);
    rig.stage
        ->GetAttributeAtPath(kShapeElbow.AppendChild(TfToken("Wrist"))
                                 .AppendProperty(TfToken("avars:sy")))
        .Set(0.0001);
    std::string reason;
    const auto edit =
        RigExecPosedShape::Open(rig.stage, kShapeRig, rig.sample, &reason);
    CHECK(edit);
    const RigExecPosedMeasure measure = edit->Measure({});
    CHECK(measure.ok);
    // The far end is on the Wrist alone.
    CHECK(std::binary_search(measure.singular.begin(), measure.singular.end(),
                             32));
    CHECK(!std::binary_search(measure.singular.begin(), measure.singular.end(),
                              0));
    const RigExecPosedResidual result =
        edit->Refine({{0, 32}, {GfVec3f(0, 0.1f, 0), GfVec3f(0, 0.1f, 0)}});
    CHECK(result.ok && result.skipped == 1 && result.maxError < 1e-5f);
    CHECK((result.offsets.indices == std::vector<int>{0}));
}

// A painted weight on the blend shape mover.
void
Mask(const Rig &rig, const std::vector<float> &values)
{
    RigExecWeightHandle mask =
        RigExecRigBuilder::Create(rig.stage, kShapeRig)
            .AddStaticWeight("Mask", kShapeMeshPoints, values);
    rig.stage->GetPrimAtPath(rig.mover)
        .GetRelationship(TfToken("rigExec:weightObject"))
        .SetTargets({mask.GetPath()});
}

// A weight that hides the shape on most of the mesh is no reason to refuse
// the rest, and says nothing of how much of the shape is on.
void
TestMasked()
{
    const Rig rig = MakeRig({}, 1.0f);
    std::vector<float> values(33 * 9, 0.0f);
    std::fill(values.begin(), values.begin() + 100, 1.0f);
    Mask(rig, values);
    std::string reason;
    const auto edit =
        RigExecPosedShape::Open(rig.stage, kShapeRig, rig.sample, &reason);
    CHECK(edit);
    RigExecPosedMeasure measure = edit->Measure({});
    CHECK(measure.ok && std::abs(measure.effect - 1.0f) < 0.01f);
    CHECK(measure.singular.size() == values.size() - 100 &&
          measure.singular.front() == 100);
    const RigExecPosedResidual result =
        edit->Refine({{200, 40}, {GfVec3f(0, 0.1f, 0), GfVec3f(0, 0.1f, 0)}});
    CHECK(result.ok && result.maxError < 1e-5f);
    CHECK((result.unreached == std::vector<int>{200}));

    // A shape that is off is still refused, and a faint mask is not.
    const SdfPath weight = rig.shape.AppendProperty(TfToken("inputs:weight"));
    RigExecSculptPose off;
    off.overrides = {{weight, VtValue(0.0f)}};
    CHECK(!edit->Measure(off).ok);
    std::fill(values.begin(), values.begin() + 100, 0.03f);
    rig.stage
        ->GetAttributeAtPath(SdfPath("/Char/Rig/Weights/Mask.rigExec:"
                                     "values"))
        .Set(VtFloatArray(values.begin(), values.end()));
    measure = edit->Measure({});
    CHECK(measure.ok && std::abs(measure.effect - 1.0f) < 0.01f);
}

// A point that hardly answers in one direction: its offset stays in
// proportion, and it is named as one that could not follow.
void
TestLimited()
{
    const Rig rig = MakeRig({}, 1.0f);
    rig.stage
        ->GetAttributeAtPath(kShapeElbow.AppendChild(TfToken("Wrist"))
                                 .AppendProperty(TfToken("avars:sy")))
        .Set(0.002);
    std::string reason;
    const auto edit =
        RigExecPosedShape::Open(rig.stage, kShapeRig, rig.sample, &reason);
    CHECK(edit);
    const RigExecPosedMeasure measure = edit->Measure({});
    CHECK(
        measure.ok &&
        std::binary_search(measure.limited.begin(), measure.limited.end(),
                           32) &&
        !std::binary_search(measure.limited.begin(), measure.limited.end(), 0));
    // Every direction, so one of them is the flat one.
    float stretch = 0.0f, answered = 0.0f;
    for (int axis = 0; axis < 3; ++axis) {
        GfVec3f move(0.0f), offset;
        move[axis] = 0.1f;
        CHECK(edit->Solve(32, move, &offset));
        stretch = std::max(stretch, offset.GetLength() / 0.1f);
        const RigExecPosedResidual result =
            edit->Refine({{0, 32}, {move, move}});
        CHECK(result.ok && result.maxError < 1e-5f);
        for (const GfVec3f &o : result.offsets.offsets) {
            answered = std::max(answered, o.GetLength() / 0.1f);
        }
        // The flat axis is turned toward all three.
        CHECK(result.unreached == std::vector<int>{32});
    }
    CHECK(stretch > 1.0f && stretch <= 20.0f && answered <= 20.0f);
}

// An edit elsewhere that changes how the points answer spoils the
// measurement; one that does not leaves it.
void
TestStale()
{
    const Rig rig = MakeRig({}, 1.0f);
    std::string reason;
    const auto edit =
        RigExecPosedShape::Open(rig.stage, kShapeRig, rig.sample, &reason);
    CHECK(edit && edit->Measure({}).ok);
    const SdfPath other = rig.mover.AppendPath(SdfPath("Other"));
    // The same mesh another way.
    rig.stage->DefinePrim(SdfPath("/Char/Note"));
    CHECK(edit->Refine(Dab()).maxError < 1e-5f);
    CHECK(edit->Update());

    const UsdAttribute skin = rig.stage->GetAttributeAtPath(
        SdfPath("/Char/Rig/Movers/Body/Skin.rigExec:jointWeights"));
    VtFloatArray weights;
    skin.Get(&weights);
    const VtFloatArray held = weights;
    for (size_t i = 0; i < weights.size(); i += 3) {
        std::swap(weights[i], weights[i + 2]);
    }
    skin.Set(weights);
    RigExecPosedResidual result = edit->Refine(Dab());
    CHECK(!result.ok &&
          result.reason.find("measure it again") != std::string::npos);
    CHECK(!edit->Refine(Dab()).ok && !edit->Update());
    CHECK(edit->Measure({}).ok && edit->Refine(Dab()).maxError < 1e-5f);
    skin.Set(held);
    CHECK(!edit->Update());
    CHECK(edit->Measure({}).ok);

    // The mesh stands where it stood, but the offsets count for half.
    CHECK(RigExecReadShapeDeltas(rig.stage, rig.sample).indices.empty());
    rig.stage
        ->GetAttributeAtPath(rig.shape.AppendProperty(TfToken("inputs:weight")))
        .Set(0.5f);
    CHECK(!edit->Refine(Dab()).ok);
    CHECK(edit->Measure({}).ok);

    // Another shape moved under the sculpt: the mesh it was drawn on is gone.
    RigExecAddShapeDeltas(rig.stage, other.AppendChild(TfToken("Full")),
                          {{160}, {GfVec3f(0, 0.5f, 0)}});
    CHECK(!edit->Refine(Dab()).ok);
    CHECK(edit->Measure({}).ok && edit->Refine(Dab()).ok);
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
    TestResiduals();
    TestDense();
    TestRefusals();
    TestSingular();
    TestMasked();
    TestLimited();
    TestStale();
    std::printf("testRigExecPosedShape: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
