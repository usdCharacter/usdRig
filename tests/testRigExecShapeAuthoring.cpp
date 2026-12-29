// Blend shape edits: what each one authors, that it authors nothing but the
// edit target, that a refused edit leaves the stage as it was, and that the
// evaluator poses the result.
#include "rigExecAuthoring/shapeAuthoring.h"

#include "rigExec/api/rigEvaluator.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/notice.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/weakBase.h"
#include "pxr/usd/usd/editContext.h"
#include "pxr/usd/usd/notice.h"
#include "pxr/usd/usd/relationship.h"

#include <cstdio>
#include <exception>
#include <functional>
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

const TfToken kWeight("inputs:weight");

std::string
Text(const SdfLayerHandle &layer)
{
    std::string text;
    layer->ExportToString(&text);
    return text;
}

// The changes of one stage, and those of all the others, while it lives.
class Heard : public TfWeakBase {
public:
    explicit Heard(const UsdStageRefPtr &stage)
        : _stage(stage),
          _key(TfNotice::Register(TfCreateWeakPtr(this), &Heard::_Hear))
    {
    }
    ~Heard()
    {
        TfNotice::Revoke(_key);
    }
    int here = 0, elsewhere = 0;

private:
    void _Hear(const UsdNotice::ObjectsChanged &notice)
    {
        ++(notice.GetStage() == UsdStageWeakPtr(_stage) ? here : elsewhere);
    }
    UsdStageRefPtr _stage;
    TfNotice::Key _key;
};

// \p edit throws with \p words in its reason and leaves every layer alone.
void
CheckRefused(const UsdStageRefPtr &stage, const std::string &words,
             const std::function<void()> &edit)
{
    const std::string root = Text(stage->GetRootLayer());
    const std::string session = Text(stage->GetSessionLayer());
    std::string reason;
    try {
        edit();
    } catch (const std::invalid_argument &e) {
        reason = e.what();
    }
    if (reason.find(words) == std::string::npos) {
        ++failures;
        std::printf("FAIL refusal: wanted '%s', got '%s'\n", words.c_str(),
                    reason.c_str());
    }
    CHECK(Text(stage->GetRootLayer()) == root);
    CHECK(Text(stage->GetSessionLayer()) == session);
}

VtVec3fArray
Points(RigExecRigEvaluator &evaluator)
{
    const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode::Default());
    CHECK(pose.valid);
    for (const std::string &line : pose.diagnostics) {
        if (line.find("Failed") != std::string::npos) {
            ++failures;
            std::printf("FAIL pose: %s\n", line.c_str());
        }
    }
    const auto it = pose.movedProperties.find(kShapeMeshPoints);
    if (it == pose.movedProperties.end()) {
        ++failures;
        std::printf("FAIL the pose holds no mesh points\n");
        return {};
    }
    return it->second.Get<VtVec3fArray>();
}

VtVec3fArray
Posed(const UsdStageRefPtr &stage)
{
    RigExecRigEvaluator evaluator(stage, kShapeRig);
    std::vector<std::string> errors;
    if (!evaluator.Compile(&errors)) {
        ++failures;
        std::printf("FAIL compile: %s\n",
                    errors.empty() ? "" : errors[0].c_str());
        return {};
    }
    return Points(evaluator);
}

VtVec3fArray
Rest(const UsdStageRefPtr &stage)
{
    VtVec3fArray points;
    stage->GetAttributeAtPath(kShapeMeshPoints).Get(&points);
    return points;
}

float
Farthest(const VtVec3fArray &a, const VtVec3fArray &b)
{
    if (a.empty() || a.size() != b.size()) {
        return 1e9f;
    }
    float farthest = 0.0f;
    for (size_t i = 0; i < a.size(); ++i) {
        farthest =
            std::max(farthest, (a.cdata()[i] - b.cdata()[i]).GetLength());
    }
    return farthest;
}

void
SetWeight(const UsdStageRefPtr &stage, const SdfPath &shape, float weight)
{
    stage->GetAttributeAtPath(shape.AppendProperty(kWeight)).Set(weight);
}

SdfPath
Full(const SdfPath &shape)
{
    return shape.AppendChild(TfToken("Full"));
}

void
TestMover()
{
    const UsdStageRefPtr stage = ShapeStage();
    PoseShapeStage(stage, 60.0, 0.0);
    CHECK(RigExecFindBlendShapeMover(stage, kShapeRig, kShapeMesh).IsEmpty());
    const VtVec3fArray before = Posed(stage);
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    CHECK(mover == SdfPath("/Char/Rig/Movers/Body/Shapes"));
    CHECK(RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh) == mover);
    CHECK(Farthest(Posed(stage), before) == 0.0f);

    // An offset is on the undeformed mesh: the skin turns it with the elbow.
    const SdfPath shape = RigExecCreateShape(stage, mover, "Bump");
    CHECK(shape == mover.AppendChild(TfToken("Bump")));
    const int point = 32; // The far end, fully on the Wrist.
    CHECK(RigExecAddShapeDeltas(stage, Full(shape),
                                {{point}, {GfVec3f(0, 1, 0)}}) == 1);
    CHECK(Farthest(Posed(stage), before) == 0.0f); // Weight 0.
    SetWeight(stage, shape, 1.0f);
    const GfVec3f moved = Posed(stage).cdata()[point] - before.cdata()[point];
    CHECK((moved - GfVec3f(-std::sqrt(3.0f) / 2, 0.5f, 0)).GetLength() < 1e-5f);

    // A mesh without movers gets a chain of its own.
    ShapeStageOptions bare;
    bare.skin = false;
    const UsdStageRefPtr plain = ShapeStage(bare);
    const SdfPath alone =
        RigExecEnsureBlendShapeMover(plain, kShapeRig, kShapeMesh);
    CHECK(alone == SdfPath("/Char/Rig/Movers/Shapes/Shapes"));
    CheckRefused(plain, "has no points", [&] {
        RigExecEnsureBlendShapeMover(plain, kShapeRig, SdfPath("/Char/Geom"));
    });

    // From a weaker layer the mover runs first as the skin's child.
    const UsdStageRefPtr layered = ShapeStage();
    const SdfLayerRefPtr weak = SdfLayer::CreateAnonymous();
    layered->GetRootLayer()->SetSubLayerPaths({weak->GetIdentifier()});
    const std::string strong = Text(layered->GetRootLayer());
    {
        const UsdEditContext context(layered, weak);
        const SdfPath made =
            RigExecEnsureBlendShapeMover(layered, kShapeRig, kShapeMesh);
        CHECK(made == SdfPath("/Char/Rig/Movers/Body/Skin/Shapes"));
        const SdfPath made2 = RigExecCreateShape(layered, made, "Weak");
        RigExecAddShapeDeltas(layered, Full(made2), {{3}, {GfVec3f(1, 0, 0)}});
        CHECK(RigExecListShapes(layered, made).size() == 1);
    }
    CHECK(Text(layered->GetRootLayer()) == strong);
}

void
TestDeltas()
{
    const UsdStageRefPtr stage = ShapeStage();
    const size_t count = Rest(stage).size();
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    const SdfPath sample = Full(RigExecCreateShape(stage, mover, "A"));
    const auto read = [&] { return RigExecReadShapeDeltas(stage, sample); };

    CHECK(RigExecAddShapeDeltas(
              stage, sample,
              {{9, 2, 5},
               {GfVec3f(0, 9, 0), GfVec3f(2, 0, 0), GfVec3f(0, 0, 5)}}) == 3);
    CHECK((read().indices == std::vector<int>{2, 5, 9}));
    CHECK(RigExecAddShapeDeltas(
              stage, sample, {{5, 7}, {GfVec3f(1, 0, 0), GfVec3f(0, 7, 0)}}) ==
          4);
    CHECK(read().offsets[1] == GfVec3f(1, 0, 5));
    // An edit that cancels an offset drops the point.
    CHECK(RigExecAddShapeDeltas(stage, sample, {{7}, {GfVec3f(0, -7, 0)}}) ==
          3);
    CHECK(RigExecReplaceShapeDeltas(stage, sample, {{9}, {GfVec3f(1, 1, 1)}}) ==
          3);
    CHECK(read().offsets[2] == GfVec3f(1, 1, 1));
    CHECK(RigExecScaleShapeDeltas(stage, sample, 2.0f, {9}) == 3);
    CHECK(read().offsets[2] == GfVec3f(2, 2, 2));
    CHECK(read().offsets[0] == GfVec3f(2, 0, 0));
    CHECK(RigExecEraseShapeDeltas(stage, sample, {9, 2}, {0.5f, 1.0f}) == 2);
    CHECK(read().offsets[1] == GfVec3f(1, 1, 1));
    CHECK(RigExecPruneShapeDeltas(stage, sample, 2.0f) == 1);
    CHECK((read().indices == std::vector<int>{5}));
    CHECK(RigExecReplaceShapeDeltas(stage, sample, {{4}, {GfVec3f(1, 0, 0)}},
                                    true) == 1);
    CHECK((read().indices == std::vector<int>{4}));

    // Normals on the same points follow the points they belong to.
    const UsdPrim blendShape =
        stage->GetPrimAtPath(sample.AppendChild(TfToken("Shape")));
    blendShape.GetAttribute(TfToken("normalOffsets"))
        .Set(VtVec3fArray{GfVec3f(0, 0, 1)});
    RigExecAddShapeDeltas(stage, sample, {{1}, {GfVec3f(1, 0, 0)}});
    VtVec3fArray normals;
    blendShape.GetAttribute(TfToken("normalOffsets")).Get(&normals);
    CHECK((normals == VtVec3fArray{GfVec3f(0), GfVec3f(0, 0, 1)}));

    CheckRefused(stage, "given twice", [&] {
        RigExecAddShapeDeltas(stage, sample,
                              {{1, 1}, {GfVec3f(1), GfVec3f(1)}});
    });
    CheckRefused(stage, "is not on the mesh", [&] {
        RigExecAddShapeDeltas(stage, sample, {{int(count)}, {GfVec3f(1)}});
    });
    CheckRefused(stage, "not finite", [&] {
        RigExecAddShapeDeltas(stage, sample, {{1}, {GfVec3f(NAN, 0, 0)}});
    });
    CheckRefused(stage, "2 points but 1 offsets", [&] {
        RigExecAddShapeDeltas(stage, sample, {{1, 2}, {GfVec3f(1)}});
    });
    CheckRefused(stage, "is not a RigExecBlendSample", [&] {
        RigExecAddShapeDeltas(stage, mover, {{1}, {GfVec3f(1)}});
    });

    // A stronger layer's offsets would hide the edit.
    const RigExecShapeDeltas held = read();
    {
        // The first offsets of a layer over the one that has them: what
        // stands is plain, and tried on no other stage.
        const UsdEditContext context(stage, stage->GetSessionLayer());
        const Heard heard(stage);
        const std::string root = Text(stage->GetRootLayer());
        CHECK(RigExecScaleShapeDeltas(stage, SdfPathVector{sample}, 3.0f)
                  .front()
                  .IsDone());
        CHECK(heard.here == 1 && heard.elsewhere == 0);
        CHECK(Text(stage->GetRootLayer()) == root);
        CHECK(read().offsets[0] == held.offsets[0] * 3.0f);
    }
    CheckRefused(stage, "a stronger layer", [&] {
        RigExecAddShapeDeltas(stage, sample, {{1}, {GfVec3f(1)}});
    });
    {
        // Under it they would not show, which each of several is told.
        const std::string root = Text(stage->GetRootLayer());
        const auto told =
            RigExecScaleShapeDeltas(stage, SdfPathVector{sample}, 2.0f);
        CHECK(told.front().reason.find("a stronger layer") !=
              std::string::npos);
        CHECK(Text(stage->GetRootLayer()) == root);
    }
    stage->GetSessionLayer()->Clear();
    CHECK(read().offsets == held.offsets);
    blendShape.GetAttribute(TfToken("offsets"))
        .Set(VtVec3fArray{GfVec3f(1), GfVec3f(2)}, UsdTimeCode(1.0));
    CheckRefused(stage, "is animated", [&] {
        RigExecAddShapeDeltas(stage, sample, {{1}, {GfVec3f(1)}});
    });
}

void
TestMirrorAndCopy()
{
    const UsdStageRefPtr stage = ShapeStage();
    const int columns = 33, rows = 9;
    std::vector<int> map;
    std::vector<int> left;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < columns; ++c) {
            map.push_back(r * columns + columns - 1 - c);
            if (c <= columns / 2) {
                left.push_back(r * columns + c);
            }
        }
    }
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    const SdfPath a = Full(RigExecCreateShape(stage, mover, "A"));
    const SdfPath b = Full(RigExecCreateShape(stage, mover, "B"));
    RigExecAddShapeDeltas(
        stage, a,
        {{0, 16, 31}, {GfVec3f(1, 2, 3), GfVec3f(4, 5, 6), GfVec3f(7, 8, 9)}});
    CHECK(RigExecCopyShapeDeltas(stage, a, b) == 3);

    RigExecMirrorShapeDeltas(stage, a, map, 0, RigExecShapeMirror::Mirror,
                             left);
    RigExecShapeDeltas got = RigExecReadShapeDeltas(stage, a);
    CHECK((got.indices == std::vector<int>{0, 16, 32}));
    CHECK(got.offsets[1] == GfVec3f(0, 5, 6));
    CHECK(got.offsets[2] == GfVec3f(-1, 2, 3));

    const RigExecShapeDeltas original = RigExecReadShapeDeltas(stage, b);
    RigExecMirrorShapeDeltas(stage, b, map, 0, RigExecShapeMirror::Flip);
    got = RigExecReadShapeDeltas(stage, b);
    CHECK((got.indices == std::vector<int>{1, 16, 32}));
    CHECK(got.offsets[0] == GfVec3f(-7, 8, 9));
    RigExecMirrorShapeDeltas(stage, b, map, 0, RigExecShapeMirror::Flip);
    got = RigExecReadShapeDeltas(stage, b);
    CHECK(got.indices == original.indices && got.offsets == original.offsets);

    // Copy on some points replaces those and leaves the rest.
    RigExecCopyShapeDeltas(stage, a, b, false, {0, 31});
    got = RigExecReadShapeDeltas(stage, b);
    CHECK((got.indices == std::vector<int>{0, 16}));
    CHECK(got.offsets[1] == GfVec3f(4, 5, 6));
    RigExecCopyShapeDeltas(stage, a, b, true, {0});
    CHECK(RigExecReadShapeDeltas(stage, b).offsets[0] == GfVec3f(2, 4, 6));

    // Onto the other side's shape, leaving this one, and saying what had no
    // opposite to go to.
    std::vector<int> holed = map;
    holed[16] = -1;
    std::vector<int> unmatched;
    const RigExecShapeDeltas kept = RigExecReadShapeDeltas(stage, a);
    RigExecMirrorShapeDeltas(stage, a, holed, 0, RigExecShapeMirror::Flip, {},
                             b, &unmatched);
    CHECK((unmatched == std::vector<int>{16}));
    CHECK(RigExecReadShapeDeltas(stage, a).offsets == kept.offsets);
    got = RigExecReadShapeDeltas(stage, b);
    CHECK((got.indices == std::vector<int>{0, 16, 32}));
    CHECK(got.offsets[0] == GfVec3f(1, 2, 3) &&
          got.offsets[2] == GfVec3f(-1, 2, 3));

    // A center line point goes to the partner reflected, not flattened.
    RigExecReplaceShapeDeltas(stage, a, {{16}, {GfVec3f(4, 5, 6)}}, true);
    RigExecMirrorShapeDeltas(stage, a, map, 0, RigExecShapeMirror::Mirror, left,
                             b);
    got = RigExecReadShapeDeltas(stage, b);
    CHECK(got.offsets[size_t(
              std::find(got.indices.begin(), got.indices.end(), 16) -
              got.indices.begin())] == GfVec3f(-4, 5, 6));

    std::vector<int> wrong = map;
    wrong[0] = 5;
    CheckRefused(stage, "both ways", [&] {
        RigExecMirrorShapeDeltas(stage, a, wrong, 0, RigExecShapeMirror::Flip);
    });
    CheckRefused(stage, "both sources", [&] {
        RigExecMirrorShapeDeltas(stage, a, map, 0, RigExecShapeMirror::Mirror,
                                 {0, 32});
    });
}

void
TestInBetweens()
{
    const UsdStageRefPtr stage = ShapeStage();
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    const SdfPath shape = RigExecCreateShape(stage, mover, "A");
    RigExecAddShapeDeltas(stage, Full(shape),
                          {{3, 8}, {GfVec3f(0, 1, 0), GfVec3f(0, 0, 0.3f)}});
    const auto sweep = [&] {
        std::vector<VtVec3fArray> poses;
        for (float w : {0.2f, 0.5f, 0.7f, 1.0f, 1.4f}) {
            SetWeight(stage, shape, w);
            poses.push_back(Posed(stage));
        }
        return poses;
    };
    const auto same = [&](const std::vector<VtVec3fArray> &before) {
        const std::vector<VtVec3fArray> after = sweep();
        for (size_t k = 0; k < after.size(); ++k) {
            CHECK(Farthest(after[k], before[k]) < 1e-6f);
        }
    };
    const std::vector<VtVec3fArray> before = sweep();
    const SdfPath half = RigExecAddInBetween(stage, shape, 0.5f);
    CHECK(half.GetName() == "At050");
    same(before);
    const SdfPath over = RigExecAddInBetween(stage, shape, 1.5f, "Over");
    same(before);
    const std::vector<RigExecShapeInfo> shapes =
        RigExecListShapes(stage, mover);
    CHECK(shapes.size() == 1 && shapes[0].samples.size() == 3);
    CHECK(shapes[0].samples[0].path == half);
    CHECK(shapes[0].samples[2].path == over);

    RigExecAddShapeDeltas(stage, half, {{3}, {GfVec3f(0, 0, 2)}});
    SetWeight(stage, shape, 0.5f);
    CHECK(std::abs(Posed(stage).cdata()[3][2] - Rest(stage).cdata()[3][2] -
                   2.0f) < 1e-6f);
    RigExecRemoveInBetween(stage, half);
    RigExecRemoveInBetween(stage, over);
    same(before);
    CheckRefused(stage, "only sample",
                 [&] { RigExecRemoveInBetween(stage, Full(shape)); });
    CheckRefused(stage, "above 0",
                 [&] { RigExecAddInBetween(stage, shape, 0.0f); });
    CheckRefused(stage, "already stands",
                 [&] { RigExecAddInBetween(stage, shape, 1.0f); });
}

void
TestDense()
{
    const UsdStageRefPtr stage = ShapeStage();
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    const SdfPath shape = RigExecCreateShape(stage, mover, "A");
    const SdfPath target("/Char/Targets/A.points");
    VtVec3fArray points = Rest(stage);
    points[4] += GfVec3f(0, 1, 0);
    points[6] += GfVec3f(0, 0.001f, 0);
    stage->DefinePrim(target.GetPrimPath(), TfToken("Points"))
        .GetAttribute(TfToken("points"))
        .Set(points);
    RigExecBlendSampleHandle dense =
        RigExecBlendInputHandle(stage, shape).AddSample("Dense", 0.5f);
    dense.SetTargetPoints(target);
    CHECK((RigExecReadShapeDeltas(stage, dense.GetPath()).indices ==
           std::vector<int>{4, 6}));
    CHECK(RigExecAddShapeDeltas(
              stage, dense.GetPath(),
              {{4, 9}, {GfVec3f(1, 0, 0), GfVec3f(0, 0, 1)}}) == 3);
    VtVec3fArray edited;
    stage->GetAttributeAtPath(target).Get(&edited);
    CHECK(
        (edited.cdata()[4] - points.cdata()[4] - GfVec3f(1, 0, 0)).GetLength() <
        1e-6f);
    CHECK(edited.cdata()[5] == points.cdata()[5]);
    CHECK(edited.cdata()[6] == points.cdata()[6]);

    CHECK(RigExecMakeShapeSparse(stage, dense.GetPath(), 0.01f) == 2);
    const std::vector<RigExecShapeInfo> shapes =
        RigExecListShapes(stage, mover);
    CHECK(!shapes[0].samples[0].dense);
    SetWeight(stage, shape, 0.5f);
    CHECK(std::abs(Posed(stage).cdata()[9][2] - Rest(stage).cdata()[9][2] -
                   1.0f) < 1e-6f);
    CheckRefused(stage, "already has a UsdSkelBlendShape",
                 [&] { RigExecMakeShapeSparse(stage, dense.GetPath()); });
}

void
TestShapes()
{
    const UsdStageRefPtr stage = ShapeStage();
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    const SdfPath a = RigExecCreateShape(stage, mover, "A");
    const SdfPath b = RigExecCreateShape(stage, mover, "B");
    RigExecAddShapeDeltas(stage, Full(a), {{3}, {GfVec3f(0, 1, 0)}});
    CheckRefused(stage, "already has a shape",
                 [&] { RigExecCreateShape(stage, mover, "A"); });
    CheckRefused(stage, "not a valid prim name",
                 [&] { RigExecCreateShape(stage, mover, "1 bad"); });

    // B reads A's weight: a rename follows, a removal is refused.
    RigExecDriveShape(stage, b, a.AppendProperty(kWeight));
    CheckRefused(stage, "is read by", [&] { RigExecRemoveShape(stage, a); });
    CheckRefused(stage, "takes its value from", [&] {
        RigExecDriveShape(stage, a, b.AppendProperty(kWeight));
    });
    CheckRefused(stage, "already exists",
                 [&] { RigExecRenameShape(stage, a, "B"); });
    SetWeight(stage, a, 0.5f);
    const VtVec3fArray before = Posed(stage);
    const SdfPath renamed = RigExecRenameShape(stage, a, "Smile");
    CHECK(renamed == mover.AppendChild(TfToken("Smile")));
    CHECK(!stage->GetPrimAtPath(a));
    CHECK(Farthest(Posed(stage), before) == 0.0f);
    std::vector<RigExecShapeInfo> shapes = RigExecListShapes(stage, mover);
    CHECK(shapes.size() == 2 && shapes[0].path == renamed);
    CHECK(shapes[1].weightSource == renamed.AppendProperty(kWeight));

    const SdfPath copy = RigExecDuplicateShape(stage, renamed, "Smile2");
    CHECK(RigExecReadShapeDeltas(stage, Full(copy)).offsets ==
          RigExecReadShapeDeltas(stage, Full(renamed)).offsets);
    CHECK(Farthest(Posed(stage), before) == 0.0f);

    // Another layer's shape is deactivated, and cannot be renamed.
    {
        const UsdEditContext context(stage, stage->GetSessionLayer());
        CheckRefused(stage, "another layer defines it",
                     [&] { RigExecRenameShape(stage, copy, "C"); });
        const std::string root = Text(stage->GetRootLayer());
        RigExecRemoveShape(stage, copy);
        CHECK(Text(stage->GetRootLayer()) == root);
        CHECK(RigExecListShapes(stage, mover).size() == 2);
    }
    // Under it, the root layer's own edit to the list would not show.
    CheckRefused(stage, "a stronger layer",
                 [&] { RigExecCreateShape(stage, mover, "D"); });
    stage->GetSessionLayer()->Clear();

    RigExecDriveShape(stage, b, SdfPath());
    CHECK(RigExecListShapes(stage, mover)[1].weightSource.IsEmpty());
    RigExecRemoveShape(stage, renamed);
    CHECK(!stage->GetPrimAtPath(renamed));
    CHECK(RigExecListShapes(stage, mover).size() == 2);
}

// How far point \p point moves, which is its shape's weight.
float
WeightOf(const UsdStageRefPtr &stage, int point)
{
    return (Posed(stage).cdata()[point] - Rest(stage).cdata()[point])[1];
}

void
TestCombinations()
{
    const UsdStageRefPtr stage = ShapeStage();
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    std::vector<SdfPath> shapes;
    for (const char *name : {"A", "B", "C", "AB", "ABC"}) {
        shapes.push_back(RigExecCreateShape(stage, mover, name));
        RigExecAddShapeDeltas(stage, Full(shapes.back()),
                              {{int(shapes.size())}, {GfVec3f(0, 1, 0)}});
    }
    // A follows a pose of the elbow and B one of the wrist, two interpolators:
    // both weights are computed by the rig and neither is authored.
    RigExecRigBuilder builder = RigExecRigBuilder::Create(stage, kShapeRig);
    const auto drive = [&](const char *name, const SdfPath &joint,
                           const GfVec3f &axis, const SdfPath &shape) {
        RigExecPoseInterpolatorHandle poses =
            builder.AddPoseInterpolator(name, joint);
        poses.SetTwistAxis(TfToken("Y"));
        for (float angle : {0.0f, 90.0f}) {
            RigExecPoseHandle pose =
                poses.AddPose(angle > 0.0f ? "Bent" : "Rest");
            const float half = angle * 3.14159265f / 360.0f;
            pose.SetRotation(GfQuatf(std::cos(half), axis * std::sin(half)));
            pose.SetRadii(0.7f);
            if (angle > 0.0f) {
                RigExecDriveShape(stage, shape, pose.GetWeightOutput());
            }
        }
    };
    drive("Elbow", kShapeElbow, GfVec3f(0, 0, 1), shapes[0]);
    drive("Wrist", kShapeElbow.AppendChild(TfToken("Wrist")), GfVec3f(1, 0, 0),
          shapes[1]);

    const auto sweep = [&](const std::function<float(float, float)> &expect) {
        float least = 1.0f, most = 0.0f;
        for (double bend : {0.0, 40.0, 60.0, 90.0}) {
            for (double twist : {0.0, 45.0, 90.0}) {
                PoseShapeStage(stage, bend, twist);
                // The points are on the root joint, which holds still.
                const float a = WeightOf(stage, 1);
                const float b = WeightOf(stage, 2);
                const float ab = WeightOf(stage, 4);
                least = std::min(least, std::min(a, b));
                most = std::max(most, ab);
                if (std::abs(ab - expect(a, b)) > 1e-5f) {
                    ++failures;
                    std::printf("FAIL combination of %g and %g is %g\n", a, b,
                                ab);
                }
            }
        }
        // The poses must have swept both for the check to mean anything.
        CHECK(least < 0.05f && most > 0.95f);
    };
    RigExecCombineShapes(stage, shapes[3], {shapes[0], shapes[1]},
                         RigExecShapeCombine::Product);
    CHECK((RigExecListShapes(stage, mover)[3].combinedShapes.size() == 2));
    sweep([](float a, float b) { return a * b; });
    RigExecCombineShapes(stage, shapes[3], {shapes[0], shapes[1]},
                         RigExecShapeCombine::Minimum);
    CHECK((RigExecListShapes(stage, mover)[3].combinedShapes.size() == 2));
    sweep([](float a, float b) { return std::min(a, b); });

    // Weights that overshoot below 0 are off, not a positive product.
    RigExecDriveShape(stage, shapes[0], SdfPath());
    RigExecDriveShape(stage, shapes[1], SdfPath());
    for (const auto mode :
         {RigExecShapeCombine::Product, RigExecShapeCombine::Minimum}) {
        RigExecCombineShapes(stage, shapes[3], {shapes[0], shapes[1]}, mode);
        for (float a : {-0.5f, 0.75f}) {
            for (float b : {-0.25f, 0.5f}) {
                SetWeight(stage, shapes[0], a);
                SetWeight(stage, shapes[1], b);
                const float x = std::max(a, 0.0f), y = std::max(b, 0.0f);
                CHECK(std::abs(WeightOf(stage, 4) -
                               (mode == RigExecShapeCombine::Product
                                    ? x * y
                                    : std::min(x, y))) < 1e-6f);
            }
        }
    }
    CHECK((RigExecListShapes(stage, mover)[3].combinedShapes.size() == 2));
    // Freeing it turns it off, which a stronger layer can hide.
    {
        const UsdAttribute weight = stage->GetAttributeAtPath(
            shapes[3].AppendProperty(TfToken("inputs:weight")));
        {
            const UsdEditContext session(stage, stage->GetSessionLayer());
            weight.Set(0.5f);
        }
        CheckRefused(stage, "a stronger layer",
                     [&] { RigExecDriveShape(stage, shapes[3], SdfPath()); });
        const UsdEditContext session(stage, stage->GetSessionLayer());
        weight.Clear();
    }
    // One key animates the weight for good.
    const SdfPath held = RigExecCreateShape(stage, mover, "Keyed");
    stage->GetAttributeAtPath(held.AppendProperty(TfToken("inputs:weight")))
        .Set(0.5f, UsdTimeCode(1.0));
    CheckRefused(stage, "is animated", [&] {
        RigExecCombineShapes(stage, held, {shapes[0], shapes[1]},
                             RigExecShapeCombine::Product);
    });
    RigExecRemoveShape(stage, held);
    SetWeight(stage, shapes[0], 1.0f);
    SetWeight(stage, shapes[1], 0.9f);

    // A combination of a combination.
    RigExecCombineShapes(stage, shapes[4], {shapes[3], shapes[2]},
                         RigExecShapeCombine::Product);
    SetWeight(stage, shapes[2], 0.5f);
    CHECK(std::abs(WeightOf(stage, 5) - 0.5f * WeightOf(stage, 4)) < 1e-5f);
    CHECK(WeightOf(stage, 5) > 0.4f);

    CheckRefused(stage, "two or more", [&] {
        RigExecCombineShapes(stage, shapes[2], {shapes[0]},
                             RigExecShapeCombine::Product);
    });
    CheckRefused(stage, "already takes its weight", [&] {
        RigExecCombineShapes(stage, shapes[1], {shapes[4], shapes[2]},
                             RigExecShapeCombine::Product);
    });
    CheckRefused(stage, "is read by",
                 [&] { RigExecRemoveShape(stage, shapes[3]); });

    RigExecDriveShape(stage, shapes[4], SdfPath());
    CHECK(RigExecListShapes(stage, mover)[4].combinedShapes.empty());
    CHECK(WeightOf(stage, 5) == 0.0f);
    RigExecRemoveShape(stage, shapes[3]);
    const UsdPrim movers = stage->GetPrimAtPath(SdfPath("/Char/Rig/Movers"));
    CHECK(movers.GetAllChildrenNames().size() == 1);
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
    const std::pair<const char *, void (*)()> tests[] = {
        {"mover", TestMover},
        {"deltas", TestDeltas},
        {"mirror", TestMirrorAndCopy},
        {"inBetweens", TestInBetweens},
        {"dense", TestDense},
        {"shapes", TestShapes},
        {"combinations", TestCombinations}};
    for (const auto &test : tests) {
        try {
            test.second();
        } catch (const std::exception &e) {
            ++failures;
            std::printf("FAIL %s threw: %s\n", test.first, e.what());
        }
    }
    std::printf("testRigExecShapeAuthoring: %s\n", failures ? "FAILED" : "OK");
    return failures ? 1 : 0;
}
