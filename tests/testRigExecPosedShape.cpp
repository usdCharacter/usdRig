// Sculpting on the posed mesh: the offsets RigExecPosedShape finds put the
// deformed points where the sculpt asked, measured by an evaluator of the
// edited stage and not by the object's own report.
#include "rigExec/api/posedShape.h"

#include "rigExec/api/rigEvaluator.h"
#include "rigExecAuthoring/rigBuilder.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usd/editContext.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/relationship.h"

#include <algorithm>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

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

// A weight that maths revises, as a combination's is, is held at any value
// whatever the maths makes of it, and is what it was once let go.
void
TestHeldRevised()
{
    const TfToken weight("inputs:weight");
    enum { Product, Minimum, Halved };
    for (const int kind : {Product, Minimum, Halved}) {
        const Rig rig = MakeRig({}, 0.0f);
        const SdfPath shape = RigExecCreateShape(rig.stage, rig.mover, "Both");
        const SdfPath sample = shape.AppendChild(TfToken("Full"));
        const SdfPath property = shape.AppendProperty(weight);
        RigExecAddShapeDeltas(rig.stage, sample,
                              {{160}, {GfVec3f(0, 0.4f, 0)}});
        if (kind == Halved) {
            rig.stage->GetAttributeAtPath(property).Set(0.5f);
            RigExecRigBuilder::Create(rig.stage, kShapeRig)
                .NewMoverChain("Halved", property)
                .AddFloatMathMover("Half", TfToken("multiply"), 0.5f);
        } else {
            const SdfPath other =
                RigExecCreateShape(rig.stage, rig.mover, "Off");
            RigExecCombineShapes(rig.stage, shape, {rig.shape, other},
                                 kind == Product
                                     ? RigExecShapeCombine::Product
                                     : RigExecShapeCombine::Minimum);
        }
        std::string reason;
        const auto edit =
            RigExecPosedShape::Open(rig.stage, kShapeRig, sample, &reason);
        CHECK(edit);
        RigExecRigEvaluator evaluator(rig.stage, kShapeRig);
        // Asked before it has compiled, it finds the same.
        const auto uncompiled =
            evaluator.GetHoldOverrides(property, VtValue(1.0f));
        CHECK(evaluator.GetBakedProgramBuildCount() == 0);
        const auto points = [&] {
            return evaluator.Evaluate(UsdTimeCode::Default())
                .movedProperties[kShapeMeshPoints]
                .Get<VtVec3fArray>();
        };
        const auto same = [&](const VtVec3fArray &drawn) {
            const std::vector<GfVec3f> &posed = edit->GetPosedPoints();
            return drawn.size() == posed.size() &&
                   std::equal(drawn.cbegin(), drawn.cend(), posed.begin());
        };
        const VtVec3fArray loose = points();
        const auto compiled =
            evaluator.GetHoldOverrides(property, VtValue(1.0f));
        CHECK(compiled.size() == (kind == Halved    ? 2u
                                  : kind == Minimum ? 3u
                                                    : 5u));
        CHECK(std::is_permutation(compiled.begin(), compiled.end(),
                                  uncompiled.begin(), uncompiled.end()));
        for (const float at : {1.0f, 0.75f, 0.25f, 0.0f}) {
            // Beside it, the same weight with nothing to revise it.
            const UsdStageRefPtr plain = UsdStage::Open(rig.stage->Flatten());
            RigExecDriveShape(plain, shape, SdfPath());
            for (const UsdPrim &prim : plain->Traverse()) {
                if (prim.GetName() == "Half") {
                    prim.SetActive(false);
                }
            }
            plain->GetAttributeAtPath(property).Set(at);
            const VtVec3fArray wanted = Posed(plain);

            RigExecSculptPose held;
            held.overrides.push_back({property, VtValue(at)});
            const RigExecPosedMeasure measure = edit->Measure(held);
            CHECK(measure.ok == (at > 0.0f));
            if (measure.ok) {
                CHECK(std::abs(measure.effect - at) < 0.01f);
                CHECK(measure.shares.size() == 1 && measure.shares[0] == at);
                CHECK(same(wanted));
                CHECK(edit->Refine(Dab()).maxError < 1e-4f);
            } else {
                // Off, and not beyond reach.
                CHECK(measure.reason.find("raise the shape's weight") !=
                      std::string::npos);
            }
            // What draws the rig holds it alike, and lets it go.
            evaluator.SetInteractiveOverrides(
                evaluator.GetHoldOverrides(property, VtValue(at)));
            CHECK(points() == wanted);
            evaluator.ClearInteractiveOverrides();
            CHECK(points() == loose);
        }
        const RigExecPosedMeasure measure = edit->Measure({});
        CHECK(measure.ok == (kind == Halved));
        CHECK(!measure.ok || same(loose));
    }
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

bool
Same(const RigExecPointOffsets &a, const RigExecPointOffsets &b)
{
    return a.indices == b.indices && a.offsets == b.offsets;
}

// Measures, solves and refines on both, and compares every bit.
bool
SameAnswers(RigExecPosedShape &kept, RigExecPosedShape &fresh,
            const RigExecSculptPose &pose, const RigExecPointOffsets &dab)
{
    const RigExecPosedMeasure a = kept.Measure(pose), b = fresh.Measure(pose);
    if (a.ok != b.ok || a.reason != b.reason || a.effect != b.effect ||
        a.singular != b.singular || a.limited != b.limited ||
        a.pointCount != b.pointCount ||
        kept.GetPosedPoints() != fresh.GetPosedPoints() ||
        !Same(kept.Solve(dab), fresh.Solve(dab))) {
        float apart = 0.0f;
        const size_t n = std::min(kept.GetPosedPoints().size(),
                                  fresh.GetPosedPoints().size());
        for (size_t i = 0; i < n; ++i) {
            apart = std::max(
                apart, (kept.GetPosedPoints()[i] - fresh.GetPosedPoints()[i])
                           .GetLength());
        }
        std::printf("measure: ok %d %d '%s' '%s' effect %.9g %.9g points %zu "
                    "%zu apart %g\n",
                    a.ok, b.ok, a.reason.c_str(), b.reason.c_str(), a.effect,
                    b.effect, kept.GetPosedPoints().size(),
                    fresh.GetPosedPoints().size(), apart);
        return false;
    }
    const RigExecPosedResidual x = kept.Refine(dab), y = fresh.Refine(dab);
    return x.ok == y.ok && x.reason == y.reason && Same(x.offsets, y.offsets) &&
           x.unreached == y.unreached && x.maxError == y.maxError &&
           x.rmsError == y.rmsError && x.firstMaxError == y.firstMaxError &&
           x.spill == y.spill && x.evaluations == y.evaluations;
}

// One session taken over many samples, poses and edits answers as sessions
// opened for each.
void
TestSession(unsigned seed)
{
    std::mt19937 random(seed);
    const auto pick = [&](size_t n) { return size_t(random()) % n; };
    ShapeStageOptions options;
    options.mush = seed % 2 == 1;
    if (seed > 2) {
        // Large enough for the program to take painted arrays as values.
        options.columns = 129;
        options.rows = 33;
    }
    const Rig rig = MakeRig(options, 0.7f);
    const UsdStageRefPtr stage = rig.stage;
    const SdfLayerRefPtr root = stage->GetRootLayer();
    // Edits land in the root, the session, or a layer that comes and goes. That
    // one is the stronger: a stage does not take the order of siblings from a
    // weaker layer's new overs until it is opened again, and movers run in it.
    const SdfLayerRefPtr over = SdfLayer::CreateAnonymous("over.usda");
    stage->GetSessionLayer()->InsertSubLayerPath(over->GetIdentifier());
    std::string reason;
    const auto session = RigExecSculptSession::Open(stage, kShapeRig, &reason);
    CHECK(session);
    // One that stays while others are opened, measured and dropped.
    const auto standing = RigExecPosedShape::Open(session, rig.sample, &reason);
    CHECK(standing);
    std::vector<SdfLayerRefPtr> undo;
    std::vector<std::string> log;
    int compared = 0, refused = 0;
    for (int step = 0; step < 25; ++step) {
        const std::vector<RigExecShapeInfo> shapes =
            RigExecListShapes(stage, rig.mover);
        const RigExecShapeInfo &shape = shapes[pick(shapes.size())];
        const SdfPath sample = shape.samples[pick(shape.samples.size())].path;
        size_t op = pick(13);
        if (op == 2 && stage->IsLayerMuted(over->GetIdentifier())) {
            op = 9;
        }
        const SdfLayerRefPtr before = SdfLayer::CreateAnonymous(".usda");
        before->TransferContent(root);
        const UsdEditContext target(stage, op == 1   ? stage->GetSessionLayer()
                                           : op == 2 ? SdfLayerHandle(over)
                                                     : SdfLayerHandle(root));
        const std::string name = "S" + std::to_string(step);
        std::string did = std::to_string(op);
        try {
            switch (op) {
            case 0:
            case 1:
            case 2:
                stage
                    ->GetAttributeAtPath(
                        shape.path.AppendProperty(TfToken("inputs:weight")))
                    .Set(0.2f + 0.1f * float(pick(9)));
                break;
            case 3:
                RigExecAddShapeDeltas(stage, sample,
                                      {{int(pick(290)), 295},
                                       {GfVec3f(0, 0.1f, 0), GfVec3f(0.1f)}});
                break;
            case 4: {
                const UsdAttribute skin = stage->GetAttributeAtPath(
                    SdfPath("/Char/Rig/Movers/Body/Skin.rigExec:jointWeights"));
                VtFloatArray weights;
                skin.Get(&weights);
                const size_t at = 3 * pick(weights.size() / 3);
                std::swap(weights[at], weights[at + 2]);
                skin.Set(weights);
                break;
            }
            case 5:
                if (shapes.size() < 6) {
                    RigExecDuplicateShape(stage, shape.path, name);
                }
                break;
            case 6:
                RigExecAddInBetween(stage, shape.path,
                                    0.25f + 0.25f * float(pick(3)));
                break;
            case 7:
                if (shapes.size() > 2 && shape.path != rig.shape) {
                    RigExecRemoveShape(stage, shape.path);
                }
                break;
            case 8:
                if (shape.path != rig.shape) {
                    RigExecRenameShape(stage, shape.path, name);
                }
                break;
            case 9:
                if (stage->IsLayerMuted(over->GetIdentifier())) {
                    stage->UnmuteLayer(over->GetIdentifier());
                } else {
                    stage->MuteLayer(over->GetIdentifier());
                }
                break;
            case 10:
                PoseShapeStage(stage, double(pick(90)), double(pick(60)));
                break;
            default:
                if (!undo.empty()) {
                    root->TransferContent(undo.back());
                    undo.pop_back();
                }
                did += "undo";
            }
        } catch (const std::exception &error) {
            did += " refused";
        }
        log.push_back(did);
        if (op < 11) {
            undo.push_back(before);
        }

        const std::vector<RigExecShapeInfo> now =
            RigExecListShapes(stage, rig.mover);
        const RigExecShapeInfo &next = now[pick(now.size())];
        const SdfPath chosen = next.samples[pick(next.samples.size())].path;
        RigExecSculptPose pose;
        if (pick(2)) {
            pose.overrides.push_back(
                {next.path.AppendProperty(TfToken("inputs:weight")),
                 VtValue(1.0f)});
        }
        if (pick(2)) {
            pose.overrides.push_back(
                {kShapeElbow.AppendProperty(TfToken("avars:rz")),
                 VtValue(double(pick(80)))});
        }
        std::string text, after;
        root->ExportToString(&text);
        std::string whyKept, whyFresh;
        const auto kept = RigExecPosedShape::Open(session, chosen, &whyKept);
        const auto fresh =
            RigExecPosedShape::Open(stage, kShapeRig, chosen, &whyFresh);
        bool same = bool(kept) == bool(fresh) && whyKept == whyFresh;
        if (same && kept) {
            same = SameAnswers(*kept, *fresh, pose, Dab());
            ++compared;
        } else {
            ++refused;
        }
        const auto other =
            RigExecPosedShape::Open(stage, kShapeRig, rig.sample, &whyFresh);
        same = same && other && SameAnswers(*standing, *other, pose, Dab());
        root->ExportToString(&after);
        CHECK(text == after);
        if (!same) {
            ++failures;
            std::printf("FAIL session seed %u step %d on %s:", seed, step,
                        chosen.GetText());
            for (const std::string &entry : log) {
                std::printf(" %s", entry.c_str());
            }
            std::printf("\n");
            return;
        }
    }
    std::printf("session seed %u: %d samples the same, %d refused, %zu "
                "builds\n",
                seed, compared, refused, session->GetBuildCount());
    CHECK(compared > 20);
}

// Neither another sample nor a value edit compiles the rig again. A session
// opened and prepared on one thread is used on another.
void
TestSessionReuse()
{
    ShapeStageOptions options;
    options.columns = 129;
    options.rows = 33;
    const Rig rig = MakeRig(options, 0.7f);
    const SdfPath other =
        rig.mover.AppendPath(SdfPath("Other")).AppendChild(TfToken("Full"));
    const SdfPath weight = rig.shape.AppendProperty(TfToken("inputs:weight"));
    std::shared_ptr<RigExecSculptSession> session;
    std::string reason;
    std::thread([&] {
        session = RigExecSculptSession::Open(rig.stage, kShapeRig, &reason);
    }).join();
    CHECK(session && session->GetBuildCount() == 1);
    const auto a = RigExecPosedShape::Open(session, rig.sample, &reason);
    const auto b = RigExecPosedShape::Open(session, other, &reason);
    CHECK(a && b && a->Measure({}).ok && b->Measure({}).ok);
    // Each keeps its own measurement and pose.
    RigExecSculptPose bent;
    bent.overrides = {
        {kShapeElbow.AppendProperty(TfToken("avars:rz")), VtValue(10.0)}};
    CHECK(b->Measure(bent).ok);
    CHECK(a->Refine(Dab()).maxError < 1e-5f);
    CHECK(b->Refine(Dab()).maxError < 1e-5f);
    CHECK(a->Update() && b->Update());

    RigExecAddShapeDeltas(rig.stage, rig.sample, {{5}, {GfVec3f(0.1f)}});
    CHECK(a->Update());
    rig.stage->GetAttributeAtPath(weight).Set(0.5f);
    CHECK(!a->Update());
    CHECK(a->Measure({}).ok);
    CHECK(session->GetBuildCount() == 1);

    // A new sample does, ahead of time when asked.
    const SdfPath between = RigExecAddInBetween(rig.stage, rig.shape, 0.5f);
    std::thread([&] { CHECK(session->Prepare(&reason)); }).join();
    const size_t builds = session->GetBuildCount();
    const auto c = RigExecPosedShape::Open(session, between, &reason);
    CHECK(c && c->Measure({}).ok && c->Refine(Dab()).maxError < 1e-5f);
    CHECK(session->GetBuildCount() == builds);

    // One whose sample is gone says so, and the session goes on.
    RigExecRemoveShape(rig.stage, rig.shape);
    const RigExecPosedMeasure gone = a->Measure({});
    CHECK(!gone.ok &&
          gone.reason.find("is not a RigExecBlendSample") != std::string::npos);
    CHECK(b->Measure({}).ok);
    CHECK(!RigExecSculptSession::Open(rig.stage, rig.mover, &reason));
    CHECK(reason.find("is not a RigExecRoot") != std::string::npos);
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
    TestHeldRevised();
    TestSingular();
    TestMasked();
    TestLimited();
    TestStale();
    TestSessionReuse();
    for (unsigned seed = 1; seed <= 4; ++seed) {
        TestSession(seed);
    }
    std::printf("testRigExecPosedShape: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
